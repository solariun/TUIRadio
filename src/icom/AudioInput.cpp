// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/AudioInput.cpp
//  Layer:  Library libtuiradio-icom
//
//  What this file does
//  -------------------
//  Sound capture (AudioInput.h): AudioQueue on macOS, arecord on Linux.
// ============================================================================
#include "AudioInput.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstring>
#include <thread>

#ifdef __APPLE__
#include <AudioToolbox/AudioToolbox.h>
#include <CoreAudio/CoreAudio.h>
#else
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <fstream>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace icom {

std::string guessRadioInput(const std::vector<AudioDevice>& inputs) {
    for (std::size_t i = 0; i < inputs.size(); ++i) {
        std::string n;
        for (std::size_t k = 0; k < inputs[i].name.size(); ++k) n += static_cast<char>(std::tolower(static_cast<unsigned char>(inputs[i].name[k])));
        if (n.find("usb audio codec") != std::string::npos || n.find("codec") != std::string::npos || n.find("ic-") != std::string::npos ||
            n.find("icom") != std::string::npos)
            return inputs[i].id;
    }
    return std::string();
}

#ifdef __APPLE__

namespace {

std::string cfString(CFStringRef s) {
    if (!s) return std::string();
    char buf[512];
    if (!CFStringGetCString(s, buf, sizeof buf, kCFStringEncodingUTF8)) return std::string();
    return buf;
}

AudioObjectPropertyAddress address(AudioObjectPropertySelector sel, AudioObjectPropertyScope scope) {
    AudioObjectPropertyAddress a;
    a.mSelector = sel;
    a.mScope = scope;
    a.mElement = 0;  // kAudioObjectPropertyElementMain
    return a;
}

}  // namespace

std::vector<AudioDevice> audioInputs() {
    std::vector<AudioDevice> out;
    AudioObjectPropertyAddress a = address(kAudioHardwarePropertyDevices, kAudioObjectPropertyScopeGlobal);
    UInt32 size = 0;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &a, 0, 0, &size) != noErr || size == 0) return out;
    std::vector<AudioDeviceID> ids(size / sizeof(AudioDeviceID));
    if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &a, 0, 0, &size, &ids[0]) != noErr) return out;
    for (std::size_t i = 0; i < ids.size(); ++i) {
        AudioObjectPropertyAddress c = address(kAudioDevicePropertyStreamConfiguration, kAudioDevicePropertyScopeInput);
        UInt32 cs = 0;
        if (AudioObjectGetPropertyDataSize(ids[i], &c, 0, 0, &cs) != noErr || cs < sizeof(AudioBufferList)) continue;
        std::vector<unsigned char> mem(cs);
        AudioBufferList* list = reinterpret_cast<AudioBufferList*>(&mem[0]);
        if (AudioObjectGetPropertyData(ids[i], &c, 0, 0, &cs, list) != noErr) continue;
        UInt32 channels = 0;
        for (UInt32 b = 0; b < list->mNumberBuffers; ++b) channels += list->mBuffers[b].mNumberChannels;
        if (channels == 0) continue;
        CFStringRef name = 0, uid = 0;
        UInt32 ns = sizeof name;
        AudioObjectPropertyAddress na = address(kAudioObjectPropertyName, kAudioObjectPropertyScopeGlobal);
        AudioObjectPropertyAddress ua = address(kAudioDevicePropertyDeviceUID, kAudioObjectPropertyScopeGlobal);
        AudioDevice d;
        if (AudioObjectGetPropertyData(ids[i], &na, 0, 0, &ns, &name) == noErr && name) {
            d.name = cfString(name);
            CFRelease(name);
        }
        ns = sizeof uid;
        if (AudioObjectGetPropertyData(ids[i], &ua, 0, 0, &ns, &uid) == noErr && uid) {
            d.id = cfString(uid);
            CFRelease(uid);
        }
        if (!d.id.empty()) out.push_back(d);
    }
    return out;
}

struct AudioInput::Impl {
    Impl() : queue(0), running(false), owner(0) {}
    AudioQueueRef queue;
    std::atomic<bool> running;
    AudioInput* owner;

    static void callback(void* user, AudioQueueRef q, AudioQueueBufferRef b, const AudioTimeStamp*, UInt32, const AudioStreamPacketDescription*) {
        Impl* self = static_cast<Impl*>(user);
        if (!self->running) return;
        const std::size_t n = b->mAudioDataByteSize / 2;
        if (n > 0 && self->owner->onAudio) self->owner->onAudio(static_cast<const short*>(b->mAudioData), n);
        AudioQueueEnqueueBuffer(q, b, 0, 0);
    }
};

AudioInput::AudioInput() : impl_(new Impl) { impl_->owner = this; }
AudioInput::~AudioInput() {
    close();
    delete impl_;
}
bool AudioInput::isOpen() const { return impl_->queue != 0; }

bool AudioInput::open(const std::string& id, int rate, std::string& error) {
    close();
    AudioStreamBasicDescription f;
    std::memset(&f, 0, sizeof f);
    f.mSampleRate = rate > 0 ? rate : 48000;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked;  // native (little) endian
    f.mChannelsPerFrame = 1;
    f.mBitsPerChannel = 16;
    f.mBytesPerFrame = 2;
    f.mFramesPerPacket = 1;
    f.mBytesPerPacket = 2;
    OSStatus st = AudioQueueNewInput(&f, &Impl::callback, impl_, 0, kCFRunLoopCommonModes, 0, &impl_->queue);
    if (st != noErr) {
        impl_->queue = 0;
        error = "cannot capture sound (AudioQueueNewInput " + std::to_string(static_cast<long>(st)) +
                "; allow the terminal to use the microphone: System Settings > Privacy & Security > Microphone)";
        return false;
    }
    if (!id.empty()) {
        CFStringRef uid = CFStringCreateWithCString(0, id.c_str(), kCFStringEncodingUTF8);
        st = AudioQueueSetProperty(impl_->queue, kAudioQueueProperty_CurrentDevice, &uid, sizeof uid);
        CFRelease(uid);
        if (st != noErr) {
            error = "the sound input is not there (unplugged?)";
            close();
            return false;
        }
    }
    const UInt32 bytes = static_cast<UInt32>(f.mSampleRate / 50) * 2;  // 20 ms
    for (int i = 0; i < 6; ++i) {
        AudioQueueBufferRef b = 0;
        if (AudioQueueAllocateBuffer(impl_->queue, bytes, &b) != noErr) {
            error = "AudioQueueAllocateBuffer failed";
            close();
            return false;
        }
        AudioQueueEnqueueBuffer(impl_->queue, b, 0, 0);
    }
    impl_->running = true;
    st = AudioQueueStart(impl_->queue, 0);
    if (st != noErr) {
        error = "cannot start the sound capture (" + std::to_string(static_cast<long>(st)) + ")";
        close();
        return false;
    }
    return true;
}

void AudioInput::close() {
    impl_->running = false;
    if (impl_->queue) {
        AudioQueueStop(impl_->queue, true);
        AudioQueueDispose(impl_->queue, true);
        impl_->queue = 0;
    }
}

#else  // Linux: arecord

std::vector<AudioDevice> audioInputs() {
    // /proc/asound/cards:  " 1 [CODEC          ]: USB-Audio - USB Audio CODEC"
    std::vector<AudioDevice> out;
    std::ifstream f("/proc/asound/cards");
    std::string line;
    while (std::getline(f, line)) {
        const std::size_t lb = line.find('['), rb = line.find(']');
        if (lb == std::string::npos || rb == std::string::npos || rb < lb) continue;
        std::string card = line.substr(lb + 1, rb - lb - 1);
        while (!card.empty() && card[card.size() - 1] == ' ') card.erase(card.size() - 1);
        bool ok = !card.empty();
        for (std::size_t i = 0; i < card.size(); ++i) ok = ok && (std::isalnum(static_cast<unsigned char>(card[i])) || card[i] == '_');
        if (!ok) continue;
        const std::size_t dash = line.find(" - ", rb);
        AudioDevice d;
        d.id = "plughw:CARD=" + card + ",DEV=0";
        d.name = dash != std::string::npos ? line.substr(dash + 3) : card;
        out.push_back(d);
    }
    return out;
}

struct AudioInput::Impl {
    Impl() : pid(-1), fd(-1), running(false), owner(0) {}
    pid_t pid;
    int fd;
    std::atomic<bool> running;
    std::thread thread;
    AudioInput* owner;

    void loop() {
        std::vector<unsigned char> buf(4096);
        std::vector<short> pcm;
        std::size_t have = 0;
        while (running) {
            pollfd p;
            p.fd = fd;
            p.events = POLLIN;
            p.revents = 0;
            if (::poll(&p, 1, 100) <= 0) continue;
            const ssize_t n = ::read(fd, &buf[have], buf.size() - have);
            if (n <= 0) break;  // arecord ended (device gone)
            have += static_cast<std::size_t>(n);
            const std::size_t samples = have / 2;
            pcm.resize(samples);
            for (std::size_t i = 0; i < samples; ++i) pcm[i] = static_cast<short>(buf[2 * i] | buf[2 * i + 1] << 8);
            if (samples && owner->onAudio) owner->onAudio(&pcm[0], samples);
            if (have % 2) buf[0] = buf[have - 1];
            have %= 2;
        }
    }
};

AudioInput::AudioInput() : impl_(new Impl) { impl_->owner = this; }
AudioInput::~AudioInput() {
    close();
    delete impl_;
}
bool AudioInput::isOpen() const { return impl_->pid > 0; }

bool AudioInput::open(const std::string& id, int rate, std::string& error) {
    close();
    for (std::size_t i = 0; i < id.size(); ++i)
        if (!(std::isalnum(static_cast<unsigned char>(id[i])) || std::strchr(":=,_-.", id[i]))) {
            error = "not a sound device name: " + id;
            return false;
        }
    int fds[2];
    if (pipe(fds) != 0) {
        error = "no pipe for arecord";
        return false;
    }
    // Everything prepared before fork (after it: only async-signal-safe calls).
    const std::string dev = id.empty() ? "default" : id, r = std::to_string(rate > 0 ? rate : 48000);
    const char* argv[] = {"arecord", "-q", "-D", dev.c_str(), "-f", "S16_LE", "-c", "1", "-r", r.c_str(), "-t", "raw", 0};
    const pid_t pid = fork();
    if (pid < 0) {
        ::close(fds[0]);
        ::close(fds[1]);
        error = "cannot start arecord";
        return false;
    }
    if (pid == 0) {
        dup2(fds[1], 1);
        const int null = ::open("/dev/null", O_RDWR);
        if (null >= 0) {
            dup2(null, 0);
            dup2(null, 2);
        }
        execvp("arecord", const_cast<char* const*>(argv));
        _exit(127);
    }
    ::close(fds[1]);
    fcntl(fds[0], F_SETFD, FD_CLOEXEC);
    impl_->pid = pid;
    impl_->fd = fds[0];
    // arecord missing or the device refused: it ends at once.
    pollfd p;
    p.fd = fds[0];
    p.events = POLLIN;
    p.revents = 0;
    ::poll(&p, 1, 300);
    int status = 0;
    if (waitpid(pid, &status, WNOHANG) == pid) {
        impl_->pid = -1;
        ::close(impl_->fd);
        impl_->fd = -1;
        error = WIFEXITED(status) && WEXITSTATUS(status) == 127 ? "arecord not found (install alsa-utils)"
                                                                 : "arecord could not open " + dev;
        return false;
    }
    impl_->running = true;
    impl_->thread = std::thread(&Impl::loop, impl_);
    return true;
}

void AudioInput::close() {
    impl_->running = false;
    if (impl_->pid > 0) kill(impl_->pid, SIGTERM);
    if (impl_->thread.joinable()) impl_->thread.join();
    if (impl_->fd >= 0) ::close(impl_->fd);
    impl_->fd = -1;
    if (impl_->pid > 0) waitpid(impl_->pid, 0, 0);
    impl_->pid = -1;
}

#endif

}  // namespace icom
