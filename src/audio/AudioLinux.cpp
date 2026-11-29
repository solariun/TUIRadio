// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioLinux.cpp
//  Layer:  Sound output (Linux)
//
//  What this file does
//  -------------------
//  audio::AudioOutput on Linux, with no library at all, so a fully static
//  binary still makes sound:
//
//  1. ALSA kernel interface: opens /dev/snd/pcmC<card>D<dev>p and sets it up
//     with the same ioctls alsa-lib (and tinyalsa) use: HW_PARAMS (S16_LE,
//     2 channels, the rate, 4 periods of 1024 frames), SW_PARAMS, PREPARE,
//     then WRITEI_FRAMES from a thread.  An underrun (-EPIPE) re-prepares.
//     Rates tried: the one asked, then 48000, then 44100 (rate() tells).
//  2. When the device is busy (a sound server - PipeWire, PulseAudio - owns
//     it, the usual desktop case) or missing: pipes raw S16_LE stereo to
//     the first of pw-cat, pacat, aplay found in PATH (a child process: the
//     binary stays static).
//  device: "" (auto: ALSA card 0 device 0, then pipe), "hw:C,D" (only that
//  ALSA device), "pipe:<command>" (only that command; it must read raw
//  S16_LE stereo at the rate from standard input).
//
//  Contributing
//  ------------
//  The struct layouts come from <sound/asound.h> (the kernel's own header,
//  in linux-libc-dev / linux-headers); never redefine them here.
//  The player is started with fork + exec, never popen: the automatic
//  choices run the program found in PATH directly (an absolute path, no
//  shell, fixed arguments); only the user's own --audio pipe:CMD goes
//  through /bin/sh -c.  The child gets the pipe as stdin, /dev/null as
//  stdout/stderr and no other descriptor (sockets, the USB device, files
//  are closed before exec).  Writes to it never block for long (poll with a
//  timeout, so close() can't hang on a stuck player), SIGPIPE is ignored
//  once a player is used (a player quitting must not kill the program: the
//  write gets EPIPE instead), and close() waits for the child a moment,
//  then terminates it.
// ============================================================================
#ifdef __linux__

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sound/asound.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <thread>
#include <vector>

#include "AudioOutput.h"

namespace audio {

namespace {

const int kPeriodFrames = 1024;
const int kPeriods = 4;

// ---- hw_params helpers (masks and intervals, as alsa-lib fills them)
snd_mask* paramMask(snd_pcm_hw_params* p, int n) { return &p->masks[n - SNDRV_PCM_HW_PARAM_FIRST_MASK]; }
snd_interval* paramInterval(snd_pcm_hw_params* p, int n) {
    return &p->intervals[n - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
}

void paramInit(snd_pcm_hw_params* p) {
    std::memset(p, 0, sizeof(*p));
    for (int n = SNDRV_PCM_HW_PARAM_FIRST_MASK; n <= SNDRV_PCM_HW_PARAM_LAST_MASK; ++n) {
        snd_mask* m = paramMask(p, n);
        m->bits[0] = ~0u;
        m->bits[1] = ~0u;
    }
    for (int n = SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; n <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL; ++n) {
        snd_interval* i = paramInterval(p, n);
        i->min = 0;
        i->max = ~0u;
    }
    p->rmask = ~0u;
    p->cmask = 0;
    p->info = ~0u;
}

void paramSetMask(snd_pcm_hw_params* p, int n, unsigned bit) {
    snd_mask* m = paramMask(p, n);
    std::memset(m->bits, 0, sizeof(m->bits));
    m->bits[bit >> 5] |= 1u << (bit & 31);
}

void paramSetInt(snd_pcm_hw_params* p, int n, unsigned value) {
    snd_interval* i = paramInterval(p, n);
    i->min = value;
    i->max = value;
    i->integer = 1;
}

void paramSetMin(snd_pcm_hw_params* p, int n, unsigned value) {
    snd_interval* i = paramInterval(p, n);
    i->min = value;
}

unsigned paramGetInt(snd_pcm_hw_params* p, int n) { return paramInterval(p, n)->max; }

class LinuxOutput : public AudioOutput {
public:
    explicit LinuxOutput(const std::string& device)
        : device_(device), ring_(48000), fd_(-1), pipeFd_(-1), child_(-1), rate_(48000), underruns_(0), running_(false),
          primed_(false) {}
    ~LinuxOutput() { close(); }

    // "C" or "C,D", each 0..31 (strtol: no overflow, nothing after it).
    static bool parseAlsa(const char* s, int& card, int& dev) {
        char* end = 0;
        errno = 0;
        long c = std::strtol(s, &end, 10);
        if (end == s || errno || c < 0 || c > 31) return false;
        long d = 0;
        if (*end == ',') {
            const char* t = end + 1;
            errno = 0;
            d = std::strtol(t, &end, 10);
            if (end == t || errno || d < 0 || d > 31) return false;
        }
        if (*end) return false;
        card = static_cast<int>(c);
        dev = static_cast<int>(d);
        return true;
    }

    bool open(int rate, std::string& error) {
        close();
        if (rate <= 0) rate = 48000;
        std::string alsaError, pipeError;
        bool tryAlsa = device_.empty() || device_.compare(0, 3, "hw:") == 0;
        bool tryPipe = device_.empty() || device_.compare(0, 5, "pipe:") == 0;
        if (tryAlsa) {
            int card = 0, dev = 0;
            if (!device_.empty() && !parseAlsa(device_.c_str() + 3, card, dev)) {
                error = "bad ALSA device \"" + device_ + "\" (use hw:CARD,DEVICE, e.g. hw:0,0)";
                return false;
            }
            if (openAlsa(card, dev, rate, alsaError)) return startThread();
        }
        if (tryPipe) {
            if (openPipe(device_.empty() ? std::string() : device_.substr(5), rate, pipeError)) return startThread();
        }
        error = tryAlsa ? alsaError : std::string();
        if (!pipeError.empty()) error += (error.empty() ? "" : "; ") + pipeError;
        return false;
    }

    void close() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) {
            ioctl(fd_, SNDRV_PCM_IOCTL_DROP);
            ::close(fd_);
            fd_ = -1;
        }
        if (pipeFd_ >= 0) {
            ::close(pipeFd_);  // the player sees the end of its input and quits
            pipeFd_ = -1;
        }
        if (child_ > 0) {
            reap(child_);
            child_ = -1;
        }
        ring_.clear();
    }

    int rate() const { return rate_; }
    std::string name() const { return name_; }
    void write(const float* stereo, std::size_t frames) { ring_.push(stereo, frames); }
    double queuedSeconds() const { return static_cast<double>(ring_.size() + kPeriodFrames * kPeriods / 2) / rate_; }
    unsigned underruns() const { return underruns_; }
    void flush() {
        ring_.clear();
        primed_ = false;
    }

private:
    bool openAlsa(int card, int dev, int rate, std::string& error) {
        char path[64];
        std::snprintf(path, sizeof(path), "/dev/snd/pcmC%dD%dp", card, dev);
        if (card < 0 || card > 255 || dev < 0 || dev > 255) {
            error = "bad ALSA device numbers";
            return false;
        }
        fd_ = ::open(path, O_RDWR | O_CLOEXEC);
        if (fd_ < 0) {
            error = std::string(path) + ": " + std::strerror(errno);
            return false;
        }
        const int rates[3] = {rate, 48000, 44100};
        bool ok = false;
        for (int k = 0; k < 3 && !ok; ++k) {
            if (k > 0 && rates[k] == rates[0]) continue;
            snd_pcm_hw_params hw;
            paramInit(&hw);
            paramSetMask(&hw, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
            paramSetMask(&hw, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
            paramSetMask(&hw, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
            paramSetMin(&hw, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, kPeriodFrames);
            paramSetInt(&hw, SNDRV_PCM_HW_PARAM_SAMPLE_BITS, 16);
            paramSetInt(&hw, SNDRV_PCM_HW_PARAM_FRAME_BITS, 32);
            paramSetInt(&hw, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
            paramSetInt(&hw, SNDRV_PCM_HW_PARAM_PERIODS, kPeriods);
            paramSetInt(&hw, SNDRV_PCM_HW_PARAM_RATE, static_cast<unsigned>(rates[k]));
            if (ioctl(fd_, SNDRV_PCM_IOCTL_HW_PARAMS, &hw) == 0) {
                ok = true;
                rate_ = rates[k];
                // (what the driver chose, kept to sane sizes for our buffers)
                unsigned pf = paramGetInt(&hw, SNDRV_PCM_HW_PARAM_PERIOD_SIZE), pn = paramGetInt(&hw, SNDRV_PCM_HW_PARAM_PERIODS);
                periodFrames_ = pf >= 64 && pf <= 65536 ? static_cast<int>(pf) : kPeriodFrames;
                periods_ = pn >= 2 && pn <= 64 ? static_cast<int>(pn) : kPeriods;
            }
        }
        if (!ok) {
            error = std::string(path) + ": no usable format (S16_LE stereo at 48/44.1 kHz): " + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        snd_pcm_sw_params sw;
        std::memset(&sw, 0, sizeof(sw));
        snd_pcm_uframes_t buffer = static_cast<snd_pcm_uframes_t>(periodFrames_) * periods_;
        sw.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
        sw.period_step = 1;
        sw.avail_min = static_cast<snd_pcm_uframes_t>(periodFrames_);
        sw.start_threshold = buffer / 2;  // start once half the buffer is full
        sw.stop_threshold = buffer;
        sw.xfer_align = static_cast<snd_pcm_uframes_t>(periodFrames_ / 2);
        // The boundary must be a power-of-two multiple of the buffer that
        // fits the type (alsa-lib's rule).
        snd_pcm_uframes_t boundary = buffer;
        const snd_pcm_uframes_t limit = static_cast<snd_pcm_uframes_t>(std::numeric_limits<long>::max()) - buffer;
        while (boundary * 2 <= limit) boundary *= 2;
        sw.boundary = boundary;
        if (ioctl(fd_, SNDRV_PCM_IOCTL_SW_PARAMS, &sw) != 0 || ioctl(fd_, SNDRV_PCM_IOCTL_PREPARE) != 0) {
            error = std::string(path) + ": setup failed: " + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        char label[96];
        std::snprintf(label, sizeof(label), "ALSA hw:%d,%d %d Hz", card, dev, rate_);
        name_ = label;
        return true;
    }

    // The full path of program in PATH ("" if none).  Only absolute
    // directories are searched (an empty or relative PATH entry would run a
    // program from wherever tuiradio was started).
    static std::string inPath(const std::string& program) {
        const char* path = std::getenv("PATH");
        std::string p = path && *path ? path : "/usr/bin:/bin";
        size_t start = 0;
        while (start <= p.size()) {
            size_t end = p.find(':', start);
            std::string dir = p.substr(start, end == std::string::npos ? std::string::npos : end - start);
            if (!dir.empty() && dir[0] == '/') {
                std::string full = dir + "/" + program;
                if (access(full.c_str(), X_OK) == 0) return full;
            }
            if (end == std::string::npos) break;
            start = end + 1;
        }
        return std::string();
    }

    // Starts argv[0] (an absolute path) with a pipe as its stdin; the write
    // end in pipeFd_ (non-blocking, close-on-exec).  Everything the child
    // needs is prepared before fork: after it, only async-signal-safe calls.
    bool spawn(const std::vector<std::string>& args, std::string& error) {
        std::vector<char*> argv;
        for (size_t i = 0; i < args.size(); ++i) argv.push_back(const_cast<char*>(args[i].c_str()));
        argv.push_back(0);
        int fds[2];
        if (::pipe(fds) != 0) {
            error = std::string("cannot make a pipe: ") + std::strerror(errno);
            return false;
        }
        int devNull = ::open("/dev/null", O_RDWR | O_CLOEXEC);
        struct rlimit rl;
        int maxFd = getrlimit(RLIMIT_NOFILE, &rl) == 0 && rl.rlim_cur != RLIM_INFINITY && rl.rlim_cur < 1048576
                        ? static_cast<int>(rl.rlim_cur)
                        : 1048576;  // (every descriptor the program may have)
        pid_t pid = ::fork();
        if (pid < 0) {
            error = std::string("cannot start a player: ") + std::strerror(errno);
            ::close(fds[0]);
            ::close(fds[1]);
            if (devNull >= 0) ::close(devNull);
            return false;
        }
        if (pid == 0) {
            // The child: stdin = the pipe, stdout/stderr = /dev/null, nothing else.
            ::dup2(fds[0], 0);
            if (devNull >= 0) {
                ::dup2(devNull, 1);
                ::dup2(devNull, 2);
            }
            for (int fd = 3; fd < maxFd; ++fd) ::close(fd);
            struct sigaction sa;
            std::memset(&sa, 0, sizeof sa);
            sa.sa_handler = SIG_DFL;
            ::sigaction(SIGPIPE, &sa, 0);  // (the player gets the usual SIGPIPE)
            ::execv(argv[0], &argv[0]);
            ::_exit(127);
        }
        ::close(fds[0]);
        if (devNull >= 0) ::close(devNull);
        ::fcntl(fds[1], F_SETFD, FD_CLOEXEC);
        ::fcntl(fds[1], F_SETFL, ::fcntl(fds[1], F_GETFL, 0) | O_NONBLOCK);
        pipeFd_ = fds[1];
        child_ = pid;
        return true;
    }

    // Waits up to 1 s for the player to quit, then terminates it.
    static void reap(pid_t pid) {
        for (int i = 0; i < 50; ++i) {
            pid_t r = ::waitpid(pid, 0, WNOHANG);
            if (r == pid || (r < 0 && errno != EINTR)) return;
            usleep(20000);
        }
        ::kill(pid, SIGTERM);
        for (int i = 0; i < 25; ++i) {
            if (::waitpid(pid, 0, WNOHANG) == pid) return;
            usleep(20000);
        }
        ::kill(pid, SIGKILL);
        ::waitpid(pid, 0, 0);
    }

    bool openPipe(const std::string& command, int rate, std::string& error) {
        std::string r = std::to_string(rate);
        std::vector<std::string> args;
        if (command.empty()) {
            // The automatic choices: a program from PATH, fixed arguments, no shell.
            std::string prog;
            if (!(prog = inPath("pw-cat")).empty()) {
                const char* a[] = {"--playback", "--format", "s16", "--rate", 0, "--channels", "2", "-"};
                args.push_back(prog);
                for (size_t i = 0; i < sizeof a / sizeof a[0]; ++i) args.push_back(a[i] ? a[i] : r.c_str());
            } else if (!(prog = inPath("pacat")).empty()) {
                args.push_back(prog);
                args.push_back("--playback");
                args.push_back("--format=s16le");
                args.push_back("--rate=" + r);
                args.push_back("--channels=2");
                args.push_back("--latency-msec=60");
            } else if (!(prog = inPath("aplay")).empty()) {
                const char* a[] = {"-q", "-t", "raw", "-f", "S16_LE", "-c", "2", "-r", 0, "-"};
                args.push_back(prog);
                for (size_t i = 0; i < sizeof a / sizeof a[0]; ++i) args.push_back(a[i] ? a[i] : r.c_str());
            } else {
                error = "no sound device free and none of pw-cat, pacat, aplay found (use --no-audio, or --audio pipe:<cmd>)";
                return false;
            }
        } else {
            // --audio pipe:CMD: the user's own command line, through the shell.
            args.push_back("/bin/sh");
            args.push_back("-c");
            args.push_back(command);
        }
        signal(SIGPIPE, SIG_IGN);  // the player quitting must not kill us (EPIPE instead)
        if (!spawn(args, error)) return false;
        rate_ = rate;
        periodFrames_ = kPeriodFrames;
        periods_ = kPeriods;
        std::string shown = command.empty() ? args[0].substr(args[0].rfind('/') + 1) : command.substr(0, command.find(' '));
        name_ = "pipe: " + shown;
        return true;
    }

    // Writes all of it to the player, waiting at most ~0.5 s (a stuck
    // player costs sound, never a hung thread).  false: the player is gone.
    bool writePipe(const void* data, size_t bytes) {
        const char* p = static_cast<const char*>(data);
        for (int waits = 0; bytes > 0 && running_;) {
            ssize_t w = ::write(pipeFd_, p, bytes);
            if (w > 0) {
                p += w;
                bytes -= static_cast<size_t>(w);
                continue;
            }
            if (w < 0 && errno == EINTR) continue;
            if (w < 0 && errno == EAGAIN) {
                if (++waits > 5) return true;  // (stuck: this period is dropped)
                pollfd pf;
                pf.fd = pipeFd_;
                pf.events = POLLOUT;
                pf.revents = 0;
                ::poll(&pf, 1, 100);
                continue;
            }
            return false;  // EPIPE: the player quit
        }
        return true;
    }

    bool startThread() {
        running_ = true;
        thread_ = std::thread(&LinuxOutput::loop, this);
        return true;
    }

    // Moves sound from the ring to the device, a period at a time.
    void loop() {
        std::vector<float> f(static_cast<size_t>(periodFrames_) * 2);
        std::vector<short> s(static_cast<size_t>(periodFrames_) * 2);
        while (running_) {
            // Play only once two periods are queued (start, flush, ran dry).
            size_t got = 0;
            if (!primed_ && ring_.size() >= static_cast<size_t>(periodFrames_) * 2) primed_ = true;
            if (primed_) {
                got = ring_.pop(&f[0], static_cast<size_t>(periodFrames_));
                if (got < static_cast<size_t>(periodFrames_)) {
                    ++underruns_;
                    primed_ = false;
                }
            }
            if (got < static_cast<size_t>(periodFrames_)) std::memset(&f[got * 2], 0, (periodFrames_ - got) * 2 * sizeof(float));
            for (size_t i = 0; i < f.size(); ++i) {
                float v = f[i] * 32767.0f;
                s[i] = static_cast<short>(!(v == v) ? 0 : v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : v));  // (NaN: 0)
            }
            if (fd_ >= 0) {
                snd_xferi x;
                x.result = 0;
                x.buf = &s[0];
                x.frames = static_cast<snd_pcm_uframes_t>(periodFrames_);
                // Blocks until the device has room (a period plays meanwhile).
                if (ioctl(fd_, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &x) != 0) {
                    if (errno == EPIPE) {  // underrun: start again
                        ++underruns_;
                        ioctl(fd_, SNDRV_PCM_IOCTL_PREPARE);
                    } else if (errno != EINTR && errno != EAGAIN) {
                        usleep(20000);
                    }
                }
            } else if (pipeFd_ >= 0) {
                if (!writePipe(&s[0], s.size() * sizeof(short))) usleep(20000);  // (gone: silence, no busy loop)
            }
        }
    }

    std::string device_, name_;
    FrameRing ring_;
    int fd_;
    int pipeFd_;   // the player's stdin (pipe fallback)
    pid_t child_;  // the player
    int rate_;
    int periodFrames_ = kPeriodFrames;
    int periods_ = kPeriods;
    std::atomic<unsigned> underruns_;
    std::atomic<bool> running_;
    std::atomic<bool> primed_;
    std::thread thread_;
};

}  // namespace

std::unique_ptr<AudioOutput> AudioOutput::create(const std::string& device) {
    return std::unique_ptr<AudioOutput>(new LinuxOutput(device));
}

}  // namespace audio

#endif
