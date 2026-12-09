// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dvbt2Tv.cpp
//  Layer:  Library libtuiradio-decoders
//
//  DVB-T2 television: the IQ front end, the service chosen, its sound, and
//  what the receiver and the tables say.  See Dvbt2Tv.h; the receiver is in
//  src/dtv/Dvbt2Rx.
//
//  Front end.  The channel (the dial, or the TV channel it is near) is
//  mixed to 0 Hz; at 64/7 MS/s that is all, at other rates (up to 20 MS/s)
//  it is resampled to 64/7 MS/s.  The receiver tracks the rest (the
//  carrier and clock offsets, one crystal on a HackRF).
//
//  Sound.  The service chosen is the user's, else the first free-to-air one
//  with sound it can play (by logical channel number).  The sound goes out
//  as it is decoded; its PTS say which picture is due.
//
//  Picture.  HEVC (src/dtv/Hevc) or H.264 (src/dtv/H264), decoded on a
//  thread of its own (VideoWorker) since an HD picture takes milliseconds:
//  the PES go in, pictures come out as small RGB frames (640 wide at most,
//  for the terminal) with their PTS; takeVideoFrame gives the one due when
//  the sound being heard was sent.  When the computer cannot keep up the
//  pictures nothing refers to are skipped (half the frame rate, no
//  damage); far behind, the waiting PES are dropped and decoding starts
//  again at the next random access point.
//
//  Overload (pace()).  Each IQ block's timestamp says how long it waited in
//  the radio's queue (2 s of it; beyond, the radio drops blocks and every
//  drop breaks a T2 frame).  As that grows, in stages: the pictures nothing
//  refers to are skipped (also when processIq takes 90 % of real time);
//  the picture paused; the error correction cut short (12 iterations); and
//  at 1.2 s behind, blocks are thrown away (cheaply) until the queue is
//  short, then the receiver restarts at the next P1 with its offset, clock
//  and frame shape kept.  Back down one stage per 3 s caught up.  Said in
//  the log and the TV's rows ("Computer").  Too much gain (clipping) is
//  said there too ("Gain").
// ============================================================================
#include "Dvbt2Tv.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <limits>
#include <map>
#include <set>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

#include "codecs/Aac.h"
#include "codecs/Mp2.h"
#include "dsp/Filters.h"
#include "dtv/Dvbt2Fec.h"
#include "dtv/H264.h"
#include "dtv/Hevc.h"
#include "dtv/Latm.h"
#include "dtv/Ts.h"

namespace dec {

namespace {

typedef std::complex<float> Cf;
const double kPi = 3.14159265358979323846;
const double FS = 64e6 / 7;                  // 9.142857 MS/s (8 MHz channels)
const double kMinRate = FS - 1, kMaxRate = 20.1e6;
const double kNoSignalSeconds = 4;  // searching this long: "No DVB-T2 signal"
const double kPassHz = 3.81e6, kStopHz = FS - kPassHz, kAttenDb = 50;  // 7.61 MHz occupied
const double kMaxAudioSeconds = 8;
const long long kTick = 90000;     // PTS units per second
const int kMaxRgbWidth = 640;      // pictures are shrunk to this for the terminal
const std::size_t kBehindSkip = 40, kBehindOk = 8, kBehindDrop = 400;  // waiting PES (about 50 a second)
const double kBusyOn = 0.9, kBusyOff = 0.8;  // processIq's time / the signal's: shed pictures, and stop
// How late a block may come (seconds it waited in the radio's queue, which
// holds 2 s) before each stage of shedding; catching up means under kLagOk
// for kCalmSeconds of signal, then one stage down.
const double kLagStage[5] = {0, 0.25, 0.5, 0.8, 1.2};
const double kLagOk = 0.1, kLagDropUntil = 0.2, kCalmSeconds = 3;
const int kFecFew = 12;
const double kSettleSeconds = 3;
const float kClipLevel = 0.98f;               // of full scale (an 8-bit converter's 127 / 128 is 0.992)
const double kClipShare = 1e-4;

long long ptsDiff(long long a, long long b) {  // a - b, across the 33-bit wrap
    long long d = (a - b) & ((1LL << 33) - 1);
    if (d >= (1LL << 32)) d -= (1LL << 33);
    return d;
}
long long ptsWrap(long long v) { return v & ((1LL << 33) - 1); }

// An RGB picture shrunk (nearest sample) to at most kMaxRgbWidth wide.
void shrinkRgb(const std::vector<std::uint8_t>& in, int w, int h, std::vector<unsigned char>& out, int& ow, int& oh) {
    ow = std::min(w, kMaxRgbWidth);
    oh = std::max(1, static_cast<int>(static_cast<long long>(h) * ow / std::max(1, w)));
    out.resize(static_cast<std::size_t>(ow) * static_cast<std::size_t>(oh) * 3);
    for (int y = 0; y < oh; ++y) {
        const int sy = static_cast<int>(static_cast<long long>(y) * h / oh);
        for (int x = 0; x < ow; ++x) {
            const int sx = static_cast<int>(static_cast<long long>(x) * w / ow);
            const std::uint8_t* s = &in[(static_cast<std::size_t>(sy) * static_cast<std::size_t>(w) + static_cast<std::size_t>(sx)) * 3];
            unsigned char* d = &out[(static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) + static_cast<std::size_t>(x)) * 3];
            d[0] = s[0], d[1] = s[1], d[2] = s[2];
        }
    }
}

// The picture decoder on its own thread.
class VideoWorker {
public:
    struct Pic {
        int width = 0, height = 0;           // of rgb
        int codedWidth = 0, codedHeight = 0;  // the stream's
        std::vector<unsigned char> rgb;
        long long pts = -1;
    };
    ~VideoWorker() { stop(); }

    void start(std::uint8_t streamType) {
        stop();
        type_ = streamType;
        quit_ = false;
        th_ = std::thread([this]() { run(); });
    }
    void stop() {
        {
            std::lock_guard<std::mutex> l(mu_);
            quit_ = true;
        }
        cv_.notify_all();
        if (th_.joinable()) th_.join();
        std::lock_guard<std::mutex> l(mu_);
        in_.clear();
        out_.clear();
        type_ = 0;
    }
    bool running() const { return type_ != 0; }
    void feed(const std::uint8_t* p, std::size_t n, long long pts) {
        {
            std::lock_guard<std::mutex> l(mu_);
            if (paused_) return;
            if (in_.size() >= kBehindDrop) {  // far behind: start again at the next random access point
                in_.clear();
                resetWanted_ = true;
                ++drops_;
            }
            in_.push_back(Chunk());
            in_.back().bytes.assign(p, p + n);
            in_.back().pts = pts;
            if (in_.size() > kBehindSkip) skip_ = true;
        }
        cv_.notify_one();
    }
    // The demodulator is short of time: the pictures nothing refers to are
    // skipped whatever the queue (the picture's threads give it cores).
    void setShed(bool on) { shed_ = on; }
    // Paused: the PES are not even kept (the demodulator needs the cores);
    // after, decoding starts again at the next random access point.
    void setPaused(bool on) {
        std::lock_guard<std::mutex> l(mu_);
        if (paused_ && !on) {
            in_.clear();
            resetWanted_ = true;
        }
        paused_ = on;
    }
    // Pictures in display order; the caller pops what is due.
    std::mutex& lock() { return mu_; }
    std::deque<Pic>& pictures() { return out_; }  // (under lock())
    unsigned long long decoded() const { return decoded_; }
    unsigned long long concealed() const { return concealed_; }
    unsigned long long drops() const { return drops_; }
    bool skipping() const { return skip_ || shed_; }
    std::string refusal() const {
        std::lock_guard<std::mutex> l(mu_);
        return refusal_;
    }

private:
    struct Chunk {
        std::vector<std::uint8_t> bytes;
        long long pts = -1;
    };
    std::thread th_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::deque<Chunk> in_;
    std::deque<Pic> out_;
    std::uint8_t type_ = 0;
    bool quit_ = false, resetWanted_ = false, paused_ = false;
    std::atomic<bool> skip_{false}, shed_{false};
    std::atomic<unsigned long long> decoded_{0}, concealed_{0}, drops_{0};
    std::string refusal_;

    void run() {
        dtv::hevc::Decoder hevc;
        dtv::h264::Decoder avc;
        const unsigned hc = std::thread::hardware_concurrency();
        // The tiles of a picture in parallel: two threads at most, as more barely help (a
        // 1080p50 picture is ~13 ms on one core) and take the cores the demodulator needs.
        hevc.setThreads(hc >= 8 ? 2 : 1);
        std::vector<std::uint8_t> rgb;
        for (;;) {
            Chunk c;
            bool reset = false;
            {
                std::unique_lock<std::mutex> l(mu_);
                cv_.wait(l, [this]() { return quit_ || !in_.empty(); });
                if (quit_) return;
                c = std::move(in_.front());
                in_.pop_front();
                if (in_.size() < kBehindOk) skip_ = false;
                reset = resetWanted_;
                resetWanted_ = false;
            }
            if (type_ == dtv::StreamHevc) {
                if (reset) hevc.reset();
                hevc.setSkipNonReference(skip_ || shed_);
                hevc.decode(&c.bytes[0], c.bytes.size(), c.pts);
                dtv::hevc::Picture p;
                while (hevc.takePicture(p)) {
                    Pic o;
                    o.codedWidth = p.width, o.codedHeight = p.height, o.pts = p.pts;
                    int ow = std::min(p.width, kMaxRgbWidth);
                    int oh = std::max(1, static_cast<int>(static_cast<long long>(p.height) * ow / std::max(1, p.width)));
                    dtv::hevc::toRgb(p, rgb, ow, oh);
                    o.rgb.assign(rgb.begin(), rgb.end());
                    o.width = ow, o.height = oh;
                    concealed_ += static_cast<unsigned long long>(p.concealedCtbs);
                    push(std::move(o));
                }
                setRefusal(hevc.lastRefusal());
            } else {
                if (reset) avc.reset();
                avc.decode(&c.bytes[0], c.bytes.size(), c.pts);
                dtv::h264::Picture p;
                while (avc.takePicture(p)) {
                    Pic o;
                    o.codedWidth = p.width, o.codedHeight = p.height, o.pts = p.pts;
                    dtv::h264::toRgb(p, rgb);
                    shrinkRgb(rgb, p.width, p.height, o.rgb, o.width, o.height);
                    concealed_ += static_cast<unsigned long long>(p.concealedMbs);
                    push(std::move(o));
                }
                setRefusal(avc.lastRefusal());
            }
        }
    }
    void push(Pic&& o) {
        ++decoded_;
        std::lock_guard<std::mutex> l(mu_);
        out_.push_back(std::move(o));
        while (out_.size() > 50) out_.pop_front();
    }
    void setRefusal(const char* r) {
        std::lock_guard<std::mutex> l(mu_);
        refusal_ = r ? r : "";
    }
};

std::string hhmm(long long t) {
    const std::time_t tt = static_cast<std::time_t>(t);
    std::tm tm;
#if defined(_WIN32)
    gmtime_s(&tm, &tt);
#else
    gmtime_r(&tt, &tm);
#endif
    char b[8];
    std::snprintf(b, sizeof b, "%02d:%02d", tm.tm_hour, tm.tm_min);
    return b;
}

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

// Any rate to FS: the channel mixed to 0 Hz, then (unless at FS) resampled.
struct RateConverter {
    double rate = 0;
    double phase = 0;
    bool direct = false;
    dsp::detail::Resampler resample;
    std::vector<float> re, im, ore, oim;
    std::vector<Cf> out;

    void setup(double r) {
        rate = r;
        phase = 0;
        direct = std::fabs(r - FS) <= 1;
        if (!direct) resample.setup(r, FS, kPassHz, kStopHz, kAttenDb);
    }
    void process(const Cf* iq, std::size_t n, double shiftHz) {
        re.resize(n);
        im.resize(n);
        const double w = -2 * kPi * shiftHz / rate, sc = std::cos(w), ss = std::sin(w);
        double c = std::cos(phase), sn = std::sin(phase);
        for (std::size_t i = 0; i < n; ++i) {
            float r = iq[i].real(), m = iq[i].imag();
            if (!(r == r) || std::fabs(r) > 1e30f) r = 0;  // NaN / Inf
            if (!(m == m) || std::fabs(m) > 1e30f) m = 0;
            re[i] = static_cast<float>(r * c - m * sn);
            im[i] = static_cast<float>(r * sn + m * c);
            const double t = c * sc - sn * ss;
            sn = c * ss + sn * sc;
            c = t;
            if ((i & 4095) == 4095) {  // keep the phasor on the unit circle
                const double a = std::sqrt(c * c + sn * sn);
                c /= a;
                sn /= a;
            }
        }
        phase = std::fmod(std::atan2(sn, c) + 2 * kPi, 2 * kPi);
        if (direct) {
            out.resize(n);
            for (std::size_t i = 0; i < n; ++i) out[i] = Cf(re[i], im[i]);
            return;
        }
        ore.resize(resample.maxOutput(n) + 1);
        oim.resize(resample.maxOutput(n) + 1);
        const std::size_t k = n ? resample.process(&re[0], &im[0], n, &ore[0], &oim[0]) : 0;
        out.resize(k);
        for (std::size_t i = 0; i < k; ++i) out[i] = Cf(ore[i], oim[i]);
    }
};

// The sound kinds this decoder plays.
bool playable(const dtv::EsInfo& e) {
    return e.type == dtv::StreamAacLatm || e.type == dtv::StreamAacAdts || e.type == dtv::StreamMpeg1Audio ||
           e.type == dtv::StreamMpeg2Audio;
}
bool isSound(const dtv::EsInfo& e) {
    return dtv::isAudioStream(e.type) || e.type == 0x87 ||
           (e.type == 0x06 && (e.dvbTag == 0x6a || e.dvbTag == 0x7a || e.dvbTag == 0x7c));
}
// A service's first sound it can play (else its first sound at all).
const dtv::EsInfo* soundOf(const dtv::Service& s) {
    for (std::size_t i = 0; i < s.streams.size(); ++i)
        if (playable(s.streams[i])) return &s.streams[i];
    for (std::size_t i = 0; i < s.streams.size(); ++i)
        if (isSound(s.streams[i])) return &s.streams[i];
    return 0;
}
bool decodable(const dtv::EsInfo& e) { return e.type == dtv::StreamHevc || e.type == dtv::StreamH264; }
const dtv::EsInfo* pictureOf(const dtv::Service& s) {
    for (std::size_t i = 0; i < s.streams.size(); ++i)
        if (dtv::isVideoStream(s.streams[i].type)) return &s.streams[i];
    return 0;
}

// Services by logical channel number (those without one after, by id).
std::vector<const dtv::Service*> ordered(const std::map<std::uint16_t, dtv::Service>& all) {
    std::vector<const dtv::Service*> v;
    for (std::map<std::uint16_t, dtv::Service>::const_iterator it = all.begin(); it != all.end(); ++it)
        if (it->second.hasPmt) v.push_back(&it->second);
    std::stable_sort(v.begin(), v.end(), [](const dtv::Service* a, const dtv::Service* b) {
        const int la = a->lcn < 0 ? 100000 : a->lcn, lb = b->lcn < 0 ? 100000 : b->lcn;
        return la < lb;
    });
    return v;
}

}  // namespace

// ---------------------------------------------------------------------------
const std::vector<TvChannel>& dvbtChannels() {
    static std::vector<TvChannel> list;
    if (list.empty()) {
        for (int n = 5; n <= 12; ++n) list.push_back(TvChannel{n, (177.5 + 7.0 * (n - 5)) * 1e6});
        for (int n = 21; n <= 48; ++n) list.push_back(TvChannel{n, (306.0 + 8.0 * n) * 1e6});
    }
    return list;
}

bool dvbtChannelNear(double hz, TvChannel& out, double within) {
    const std::vector<TvChannel>& l = dvbtChannels();
    bool found = false;
    for (std::size_t i = 0; i < l.size(); ++i)  // (the nearest: within may span two channels)
        if (std::fabs(l[i].hz - hz) <= within && (!found || std::fabs(l[i].hz - hz) < std::fabs(out.hz - hz))) {
            out = l[i];
            found = true;
        }
    return found;
}

// ---------------------------------------------------------------------------
struct Dvbt2Decoder::Impl {
    RateConverter conv;
    bool rateOk = true;
    double lastDial = std::numeric_limits<double>::quiet_NaN();
    double tunedIq = 0;  // iqSeconds() when this channel started ("no signal" after a while)
    unsigned long long iqSamples = 0;  // at FS
    double timestamp = 0, timestampIq = 0;
    int workers = 0;

    std::unique_ptr<dtv::t2::Dvbt2Rx> rx;
    dtv::TsDemux demux;
    std::vector<std::uint8_t> tsBytes;
    dtv::LatmParser latm;
    dtv::AdtsSplitter adts;
    codec::AacDecoder aac;
    codec::Mp2Decoder mp2;
    std::vector<std::uint8_t> mpaBuf;  // MPEG audio bytes being cut into frames
    unsigned ascGeneration = 0;
    bool aacReady = false;

    // The service played.
    unsigned wanted = 0;
    bool userChose = false;
    unsigned shown = 0;
    std::uint16_t aPid = 0, vPid = 0;
    std::uint8_t aType = 0, vType = 0;
    unsigned demuxGen = ~0u;

    // Picture.
    VideoWorker video;
    int lastW = 0, lastH = 0;
    unsigned pictureNumber = 0;
    bool videoMap = false;       // no sound clock: pictures paced by the IQ clock from mapPts
    long long mapPts = 0;
    double mapIq = 0;

    // Sound.
    std::vector<float> audio;  // stereo, waiting for takeAudio
    long long pesPts = -1;       // of the audio PES being decoded
    long long basePts = -1;      // PTS of the sound from where baseFrames counts
    unsigned long long baseFrames = 0;
    long long bufferEndPts = -1;  // PTS just past audio's last sample
    long long audioEnd = -1;      // PTS just past the last sample handed out
    double lastAudioIq = -1;      // IQ seconds when sound was last handed out
    int rate = 48000;
    unsigned long long audioUnits = 0, audioErrors = 0;
    std::vector<float> pcm;
    std::vector<std::uint8_t> unit;

    // Messages.
    std::string text;
    std::size_t logSeen = 0;
    bool saidLock = false, saidNetwork = false;
    std::set<unsigned> saidServices;
    std::string saidNow, saidRefusal, refusal, saidPlaying;
    long long lastClock = -1;
    double clockIq = 0;

    bool keepTs = false;
    std::vector<unsigned char> ts;

    // Load: the time processIq takes against the signal's, over a second
    // of signal.  Above kBusyOn the radio's queue grows and it drops
    // samples (each drop breaks a T2 frame): the picture sheds work first.
    double busySec = 0, busySignal = 0, load = 0;
    // The overload policy (pace()): the stage of shedding, from how late
    // the blocks come (queued IQ, from their timestamps) and the load.
    double lag = 0;           // seconds the current block waited
    int stage = 0;            // 0 none, 1 non-reference pictures skipped, 2 picture paused,
                              // 3 FEC cut short, 4 IQ thrown away to catch up
    double calmFor = 0;       // seconds of signal caught up (for stepping down)
    bool dropping = false;    // throwing blocks away until caught up
    double skippedSec = 0;    // of IQ thrown away, all told
    double running = 0;       // seconds of signal since the start (the first seconds' load is the lock's set-up)
    // Clipping: samples at the converter's ends, over the same second.  More
    // than 1 in 10000 spoils 256QAM (an antenna amplifier with the radio's
    // gain up): said, with what to do.
    unsigned long long clipped = 0, clipSeen = 0;
    bool beyondScale = false;  // a sample past full scale: not a converter's (a file, a test), no claim
    double clipShare = 0;
    bool clipping = false, saidClip = false;

    Impl() { clearAll(); }

    static const char* stageName(int s) {
        static const char* n[5] = {"", "pictures nothing refers to skipped", "picture paused",
                                   "picture paused, error correction cut short", "signal skipped to catch up"};
        return n[std::max(0, std::min(4, s))];
    }
    // The overload policy, once per block of `secs` of signal: false when
    // the block is thrown away.  Up a stage at once, down one after
    // kCalmSeconds caught up; at the top, blocks are thrown away (cheap)
    // until the queue is short, then the receiver restarts at the next P1
    // (offset, clock and frame shape kept: back within a frame or two).
    bool pace(double secs) {
        lag = 0;
        if (timestamp > 0) {
            const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            lag = std::max(0.0, now - (timestamp + secs));
        }
        running += secs;
        int want = load > kBusyOn && running > kSettleSeconds ? 1 : 0;
        for (int s = 4; s > want; --s)
            if (lag >= kLagStage[s]) {
                want = s;
                break;
            }
        const int was = stage;
        if (want > stage) {
            stage = want;
            calmFor = 0;
        } else if (stage > 0 && lag < kLagOk && (stage > 1 || load < kBusyOff)) {
            // (the stages the lag brought go when it does: the load is
            // high whenever the signal is there, pictures or not)
            calmFor += secs;
            if (calmFor >= kCalmSeconds) {
                --stage;
                calmFor = 0;
            }
        } else {
            calmFor = 0;
        }
        if (stage != was) {
            video.setShed(stage >= 1);
            video.setPaused(stage >= 2);
            rx->setFecIterations(stage >= 3 ? kFecFew : 30);
            if (stage > was)
                text += "The computer is too busy for DVB-T2 (" + fmt("%.1f", lag) + " s behind, " + fmt("%.0f", 100 * load) + " % of real time): " +
                        stageName(stage) + "\n";
            else if (stage == 0)
                text += "DVB-T2 caught up: the picture back\n";
        }
        if (stage == 4 && lag >= kLagStage[4]) dropping = true;
        if (dropping) {
            if (lag > kLagDropUntil) {
                skippedSec += secs;
                return false;
            }
            dropping = false;
            rx->restart();
        }
        return true;
    }

    double iqSeconds() const { return static_cast<double>(iqSamples) / FS; }

    int workerCount() const {
        if (workers > 0) return workers;
        const unsigned hc = std::thread::hardware_concurrency();
        return std::max(1, static_cast<int>(hc ? hc / 2 : 2));
    }

    void clearAll() {
        rx.reset(new dtv::t2::Dvbt2Rx());
        rx->setWorkers(workerCount());
        stage = 0;
        calmFor = 0;
        running = 0;
        dropping = false;
        video.setShed(false);
        video.setPaused(false);
        demux.reset();
        demux.setDvb(true);
        demux.setPesHandler([this](const dtv::Pes& pes) { onPes(pes); });
        conv.rate = 0;
        stopService();
        shown = 0;
        demuxGen = ~0u;
        saidLock = saidNetwork = false;
        saidServices.clear();
        saidNow.clear();
        saidRefusal.clear();
        saidPlaying.clear();
        refusal.clear();
        lastClock = -1;
        ts.clear();
        tunedIq = iqSeconds();
    }

    void stopService() {
        demux.unsubscribeAll();
        aPid = 0;
        aType = 0;
        vPid = 0;
        vType = 0;
        video.stop();
        videoMap = false;
        pesPts = basePts = bufferEndPts = audioEnd = -1;
        baseFrames = 0;
        lastAudioIq = -1;
        latm.reset();
        adts.reset();
        aac.close();
        mp2.reset();
        mpaBuf.clear();
        aacReady = false;
        ascGeneration = latm.configGeneration();
        audio.clear();
    }

    // -----------------------------------------------------------------------
    void choose() {
        demuxGen = demux.generation();
        const std::vector<const dtv::Service*> all = ordered(demux.services());
        const dtv::Service* pick = 0;
        if (wanted) {
            const dtv::Service* s = demux.service(static_cast<std::uint16_t>(wanted));
            if (s && s->hasPmt) pick = s;
            else if (userChose && s) return;  // its PMT is still to come
        }
        // Free-to-air with sound we play, then any with sound we play, then any.
        for (int pass = 0; pass < 3 && !pick; ++pass)
            for (std::size_t i = 0; i < all.size() && !pick; ++i) {
                const dtv::EsInfo* a = soundOf(*all[i]);
                if ((pass == 0 && a && playable(*a) && !all[i]->scrambled()) || (pass == 1 && a && playable(*a)) ||
                    (pass == 2 && a))
                    pick = all[i];
            }
        if (!pick) return;
        const dtv::EsInfo* a = soundOf(*pick);
        const std::uint16_t pid = a ? a->pid : 0;
        const dtv::EsInfo* v = pick->scrambled() ? 0 : pictureOf(*pick);
        const std::uint16_t vpid = v && decodable(*v) ? v->pid : 0;
        if (pick->id == shown && pid == aPid && vpid == vPid) return;
        const bool sameService = pick->id == shown;
        stopService();
        shown = pick->id;
        aPid = pid;
        aType = a ? a->type : 0;
        if (a && playable(*a)) demux.subscribe(aPid, true);
        if (vpid) {
            vPid = vpid;
            vType = v->type;
            demux.subscribe(vPid, true);
            video.start(vType);
        }
        if (!sameService) {
            saidPlaying.clear();
            saidNow.clear();
        }
    }

    // "Playing NPO 1 (channel 1); picture HEVC: ...", once the service has
    // its name (or what it is changes).
    std::string playingLine() const {
        const dtv::Service* s = shown ? demux.service(static_cast<std::uint16_t>(shown)) : 0;
        if (!s || s->name.empty()) return std::string();
        std::string line = "Playing " + s->name;
        if (s->lcn >= 0) line += " (channel " + std::to_string(s->lcn) + ")";
        const dtv::EsInfo* a = soundOf(*s);
        if (s->scrambled()) line += ": encrypted (CA), no sound or picture";
        else if (!a) line += ": no sound";
        else if (!playable(*a)) line += std::string(": its sound is ") + dtv::streamName(*a) + ", not decoded";
        if (const dtv::EsInfo* v = pictureOf(*s))
            line += std::string("; picture ") + dtv::streamName(*v) + (s->scrambled() || decodable(*v) ? "" : ", not decoded");
        return line;
    }

    void onPes(const dtv::Pes& pes) {
        if (pes.pid == vPid && vPid) {
            if (pes.size) video.feed(pes.data, pes.size, pes.pts);
            return;
        }
        if (pes.pid != aPid || !aPid) return;
        if (pes.pts >= 0) pesPts = pes.pts;
        if (aType == dtv::StreamAacLatm) {
            latm.feed(pes.data, pes.size);
            while (latm.takeUnit(unit)) {
                if (latm.configGeneration() != ascGeneration) {
                    ascGeneration = latm.configGeneration();
                    aacReady = aac.init(latm.config());
                }
                decodeAac();
            }
        } else if (aType == dtv::StreamAacAdts) {
            adts.feed(pes.data, pes.size);
            while (adts.takeFrame(unit)) {
                if (!aacReady) aacReady = aac.initAdts(&unit[0], unit.size());
                decodeAac();
            }
        } else {
            mpaBuf.insert(mpaBuf.end(), pes.data, pes.data + pes.size);
            decodeMpa();
        }
        if (pes.partial) {  // the frame the lost packet cut: dropped, not decoded half
            latm.dropPending();
            adts.reset();
            mpaBuf.clear();
        }
    }

    void decodeAac() {
        if (!aacReady) return;
        ++audioUnits;
        if (!aac.decode(unit, pcm)) {
            ++audioErrors;
            return;
        }
        if (pcm.empty()) return;  // (the first units with SBR: its delay)
        const unsigned ch = std::max(1u, aac.channels());
        if (aac.sampleRate() >= 8000 && aac.sampleRate() <= 96000) rate = static_cast<int>(aac.sampleRate());
        const std::size_t frames = pcm.size() / ch;
        for (std::size_t i = 0; i < frames; ++i) {
            const float l = pcm[i * ch], r = ch > 1 ? pcm[i * ch + 1] : l;
            audio.push_back(l);
            audio.push_back(r);
        }
        added(frames);
        keepRecent();
    }

    // MPEG-1 / 2 Layer II: frames cut at their sync words.
    void decodeMpa() {
        std::size_t i = 0;
        while (i + 4 <= mpaBuf.size()) {
            const std::size_t len = codec::Mp2Decoder::frameSize(&mpaBuf[i], mpaBuf.size() - i);
            if (!len) {
                ++i;
                continue;
            }
            if (i + len > mpaBuf.size()) break;
            ++audioUnits;
            if (mp2.decode(&mpaBuf[i], len, pcm) && !pcm.empty()) {
                if (mp2.sampleRate()) rate = static_cast<int>(mp2.sampleRate());
                audio.insert(audio.end(), pcm.begin(), pcm.end());
                added(pcm.size() / 2);
                keepRecent();
            } else {
                ++audioErrors;
            }
            i += len;
        }
        mpaBuf.erase(mpaBuf.begin(), mpaBuf.begin() + static_cast<std::ptrdiff_t>(i));
        if (mpaBuf.size() > 65536) mpaBuf.clear();
    }

    // The PTS just past the sound decoded: from the newest PES's PTS.
    void added(std::size_t frames) {
        if (pesPts >= 0) {
            basePts = pesPts;
            baseFrames = 0;
            pesPts = -1;
        }
        baseFrames += frames;
        if (basePts >= 0) bufferEndPts = ptsWrap(basePts + static_cast<long long>(baseFrames * kTick / static_cast<unsigned>(rate)));
    }

    void keepRecent() {  // nobody takes the sound: keep the newest seconds
        const std::size_t max = static_cast<std::size_t>(kMaxAudioSeconds * rate) * 2;
        if (audio.size() > max) audio.erase(audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(audio.size() - max));
    }

    // -----------------------------------------------------------------------
    void announce() {
        std::vector<std::string> lines;
        rx->takeLog(lines);
        for (std::size_t i = 0; i < lines.size(); ++i) text += lines[i] + "\n";
        const dtv::t2::Dvbt2Status r = rx->status();
        if (r.state == dtv::t2::Dvbt2Status::Locked && r.packets > 0 && !saidLock) {
            saidLock = true;
            text += "Transport stream locked\n";
        }
        if (r.state == dtv::t2::Dvbt2Status::Searching && saidLock) saidLock = false;
        if (!saidNetwork && !demux.networkName().empty()) {
            saidNetwork = true;
            text += "Network: " + demux.networkName() + "\n";
        }
        const std::vector<const dtv::Service*> all = ordered(demux.services());
        for (std::size_t i = 0; i < all.size(); ++i) {
            const dtv::Service& s = *all[i];
            if (s.name.empty() || saidServices.count(s.id)) continue;
            saidServices.insert(s.id);
            std::string line = "Service ";
            if (s.lcn >= 0) line += std::to_string(s.lcn) + " ";
            line += s.name;
            const dtv::EsInfo* v = pictureOf(s);
            line += v ? std::string(" (TV, ") + dtv::streamName(*v) + ")" : std::string(" (radio)");
            if (s.scrambled()) line += ", encrypted";
            text += line + "\n";
        }
        const std::string playing = playingLine();
        if (!playing.empty() && playing != saidPlaying) {
            saidPlaying = playing;
            text += playing + "\n";
        }
        if (shown) {
            const dtv::Service* s = demux.service(static_cast<std::uint16_t>(shown));
            if (s && s->present.valid) {
                std::string now = "Now: " + s->present.name + " (" + hhmm(s->present.start) + "-" +
                                  hhmm(s->present.start + s->present.duration) + " UTC)";
                if (s->following.valid) now += "; next: " + s->following.name + " at " + hhmm(s->following.start);
                if (now != saidNow) {
                    saidNow = now;
                    text += now + "\n";
                }
            }
        }
        refusal = *latm.refusal() ? std::string("sound: ") + latm.refusal() : std::string();
        if (!refusal.empty() && refusal != saidRefusal) text += "Cannot decode the " + refusal + "\n";
        saidRefusal = refusal;
        if (demux.hasClock() && demux.clock() != lastClock) {
            lastClock = demux.clock();
            clockIq = iqSeconds();
        }
        if (text.size() > 65536) text.erase(0, text.size() - 65536);
    }
};

// ---------------------------------------------------------------------------
Dvbt2Decoder::Dvbt2Decoder() : d_(new Impl) {}
Dvbt2Decoder::~Dvbt2Decoder() {}

void Dvbt2Decoder::reset() {
    const bool keep = d_->keepTs;
    const int w = d_->workers;
    d_.reset(new Impl);
    d_->keepTs = keep;
    d_->workers = w;
    d_->rx->setWorkers(d_->workerCount());
}

void Dvbt2Decoder::process(const float*, std::size_t, double) {}

void Dvbt2Decoder::setTimestamp(double unixSeconds) {
    d_->timestamp = unixSeconds;
    d_->timestampIq = d_->iqSeconds();
}

void Dvbt2Decoder::setWorkers(int n) {
    d_->workers = std::max(0, std::min(n, 64));
    d_->rx->setWorkers(d_->workerCount());
}

void Dvbt2Decoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    Impl& m = *d_;
    if (!n || !iq) return;
    const std::chrono::steady_clock::time_point began = std::chrono::steady_clock::now();
    struct Timed {
        Impl& m;
        std::chrono::steady_clock::time_point t;
        double signal;
        ~Timed() {
            if (!(signal > 0)) return;
            m.busySec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
            m.busySignal += signal;
            if (m.busySignal < 1) return;
            m.load = m.busySec / m.busySignal;
            m.busySec = m.busySignal = 0;
            m.clipShare = m.clipSeen ? static_cast<double>(m.clipped) / static_cast<double>(m.clipSeen) : 0;
            m.clipped = m.clipSeen = 0;
            m.clipping = m.clipShare > kClipShare && !m.beyondScale;
            m.beyondScale = false;
            if (m.clipping && !m.saidClip) {
                m.text += "The signal is too strong: it clips the receiver (" + fmt("%.2f", 100 * m.clipShare) + " % of samples). Lower the gain (g)\n";
                m.saidClip = true;
            }
        }
    } timed{m, began, rate > 0 ? n / rate : 0};
    if (rate > 0 && !m.pace(n / rate)) return;  // thrown away to catch up
    for (std::size_t i = 0; i < n; ++i) {
        const float a = std::max(std::fabs(iq[i].real()), std::fabs(iq[i].imag()));
        if (a >= kClipLevel) {
            ++m.clipped;
            if (a > 1.001f) m.beyondScale = true;
        }
    }
    m.clipSeen += n;
    if (!(rate >= kMinRate && rate <= kMaxRate)) {
        m.rateOk = false;
        return;
    }
    m.rateOk = true;
    if (m.lastDial == m.lastDial && std::fabs(dialHz - m.lastDial) > 1) {  // another channel: start afresh
        m.clearAll();
        m.wanted = 0;
        m.userChose = false;
    }
    m.lastDial = dialHz;
    double target = dialHz;
    TvChannel ch;
    if (dvbtChannelNear(dialHz, ch)) target = ch.hz;
    if (m.conv.rate != rate) {
        m.conv.setup(rate);
        m.rx->setRfHz(target);
    }
    m.conv.process(iq, n, target - centerHz);
    if (!m.conv.out.empty()) {
        m.rx->process(&m.conv.out[0], m.conv.out.size());
        m.iqSamples += m.conv.out.size();
    }
    m.tsBytes.clear();
    m.rx->takeTs(m.tsBytes);
    if (!m.tsBytes.empty()) {
        if (m.keepTs && m.ts.size() < (256u << 20)) m.ts.insert(m.ts.end(), m.tsBytes.begin(), m.tsBytes.end());
        m.demux.feed(&m.tsBytes[0], m.tsBytes.size());
    }
    if (m.demux.generation() != m.demuxGen) m.choose();
    m.announce();
}

double Dvbt2Decoder::clockErrorPpm() const {
    const dtv::t2::Dvbt2Status r = d_->rx->status();
    if (r.state != dtv::t2::Dvbt2Status::Locked || !std::isfinite(r.clockPpm)) return std::numeric_limits<double>::quiet_NaN();
    return r.clockPpm;
}

void Dvbt2Decoder::takeText(std::string& out) {
    out += d_->text;
    d_->text.clear();
}

Status Dvbt2Decoder::status() const {
    const Impl& m = *d_;
    const dtv::t2::Dvbt2Status r = m.rx->status();
    Status s;
    s.signal = r.state >= dtv::t2::Dvbt2Status::Signalling;
    s.locked = r.state == dtv::t2::Dvbt2Status::Locked && r.packets > 0;
    s.snrDb = r.state == dtv::t2::Dvbt2Status::Locked ? r.mer : 0;
    const double all = static_cast<double>(r.fecOk + r.fecBad);
    s.quality = all > 0 ? r.fecOk / all : 0;
    s.mode = "DVB-T2";
    if (r.l1) {
        char b[96];
        std::snprintf(b, sizeof b, "DVB-T2 %dK %s PP%d", r.shape.fft / 1024, dtv::t2::guardName(r.shape.guard), r.shape.pp);
        s.mode = b;
    }
    if (!m.rateOk) {
        s.info = "DVB-T2 needs a receiver of about 9 MS/s, such as a HackRF (Device menu)";
    } else if (r.state == dtv::t2::Dvbt2Status::Searching) {
        // In plain words (the receiver's own reason is a signal row, tv()):
        // after a few seconds with nothing, say so.
        TvChannel ch;
        const std::string where = m.lastDial == m.lastDial && dvbtChannelNear(m.lastDial, ch)
                                      ? fmt(" on TV %.0f", ch.number) + fmt(" (%.1f MHz)", ch.hz / 1e6)
                                      : std::string();
        s.info = (m.iqSeconds() - m.tunedIq > kNoSignalSeconds ? "No DVB-T2 signal" : "Searching for DVB-T2") + where;
    } else if (!s.locked) {
        s.info = "DVB-T2: reading its signalling";
    } else {
        s.info = s.mode;
        for (std::size_t i = 0; i < r.post.plps.size(); ++i)
            if (r.post.plps[i].id == r.plp) {
                const dtv::t2::PlpInfo& p = r.post.plps[i];
                s.info += std::string(" ") + dtv::t2::modName(p.mod) + " " +
                          dtv::t2::codeRateName(static_cast<dtv::t2::CodeRate>(p.cod));
            }
        s.info += fmt("  MER %.1f dB", r.mer);
        if (m.shown) {
            const dtv::Service* sv = m.demux.service(static_cast<std::uint16_t>(m.shown));
            if (sv && !sv->name.empty()) s.info += "  " + sv->name;
            if (sv && sv->present.valid) s.info += ": " + sv->present.name;
        }
    }
    if (m.demux.hasClock() && m.lastClock >= 0) {
        s.timeValid = true;
        // (DVB's TDT / TOT carry UTC)
        s.stationTime = static_cast<double>(m.lastClock) + (m.iqSeconds() - m.clockIq);
        s.station = m.demux.networkName();
        if (m.timestamp > 0) {
            s.clockOffset = s.stationTime - (m.timestamp + (m.iqSeconds() - m.timestampIq));
            s.clockError = 1.0;
        }
    }
    return s;
}

int Dvbt2Decoder::audioRate() const { return d_->rate; }

void Dvbt2Decoder::takeAudio(std::vector<float>& stereo) {
    Impl& m = *d_;
    stereo.insert(stereo.end(), m.audio.begin(), m.audio.end());
    if (!m.audio.empty()) {
        m.audioEnd = m.bufferEndPts;
        m.lastAudioIq = m.iqSeconds();
    }
    m.audio.clear();
}

// The newest picture due: the sound heard now (sent audioDelaySeconds ago)
// says the time; without sound, the IQ clock from the first picture.
bool Dvbt2Decoder::takeVideoFrame(VideoFrame& f, double audioDelaySeconds) {
    Impl& m = *d_;
    if (!m.video.running()) return false;
    const double iqNow = m.iqSeconds();
    const bool audioClock = m.audioEnd >= 0 && m.lastAudioIq >= 0 && iqNow - m.lastAudioIq < 2.0;
    std::lock_guard<std::mutex> lock(m.video.lock());
    std::deque<VideoWorker::Pic>& q = m.video.pictures();
    if (q.empty()) return false;
    long long now;
    if (audioClock) {
        m.videoMap = false;
        now = ptsWrap(m.audioEnd - static_cast<long long>(std::max(0.0, audioDelaySeconds) * kTick));
    } else {
        if (!m.videoMap && q.front().pts >= 0) {
            m.videoMap = true;
            m.mapPts = q.front().pts;
            m.mapIq = iqNow + 0.3;
        }
        now = m.videoMap ? ptsWrap(m.mapPts + static_cast<long long>((iqNow - m.mapIq) * kTick)) : 0;
    }
    bool got = false;
    VideoWorker::Pic chosen;
    while (!q.empty()) {
        VideoWorker::Pic& p = q.front();
        const long long d = p.pts >= 0 ? ptsDiff(p.pts, now) : 0;
        if (d > 5 * kTick) {  // the clocks disagree (a new stream, a jump): take it, follow it from here
            if (!audioClock) {
                m.mapPts = p.pts;
                m.mapIq = iqNow;
            }
        } else if (d > 0) {
            break;  // not due yet
        }
        chosen = std::move(p);
        q.pop_front();
        got = true;
        if (d > 5 * kTick) break;
    }
    if (!got) return false;
    m.lastW = chosen.codedWidth;
    m.lastH = chosen.codedHeight;
    f.width = chosen.width;
    f.height = chosen.height;
    f.pts = chosen.pts;
    f.number = ++m.pictureNumber;
    f.rgb.swap(chosen.rgb);
    return true;
}

std::vector<Service> Dvbt2Decoder::services() const {
    const Impl& m = *d_;
    std::vector<Service> out;
    const std::vector<const dtv::Service*> all = ordered(m.demux.services());
    for (std::size_t i = 0; i < all.size(); ++i) {
        const dtv::Service& s = *all[i];
        Service v;
        v.id = s.id;
        v.label = (s.lcn >= 0 ? std::to_string(s.lcn) + " " : std::string()) +
                  (s.name.empty() ? "Service " + std::to_string(s.id) : s.name);
        const dtv::EsInfo* p = pictureOf(s);
        v.detail = p ? std::string("TV, ") + dtv::streamName(*p) : std::string("radio");
        if (s.scrambled()) v.detail += ", encrypted";
        if (s.present.valid) v.detail += ": " + s.present.name;
        const dtv::EsInfo* a = soundOf(s);
        v.audio = a != 0;
        v.selected = s.id == m.shown;
        out.push_back(v);
    }
    return out;
}

bool Dvbt2Decoder::selectService(unsigned id) {
    Impl& m = *d_;
    if (id > 0xffff || !m.demux.service(static_cast<std::uint16_t>(id))) return false;
    m.wanted = id;
    m.userChose = true;
    m.choose();
    return true;
}

dtv::t2::Dvbt2Status Dvbt2Decoder::rx() const { return d_->rx->status(); }

TvInfo Dvbt2Decoder::tv() const {
    const Impl& m = *d_;
    TvInfo t;
    t.standard = "DVB-T2";
    const dtv::t2::Dvbt2Status r = m.rx->status();
    typedef std::pair<std::string, std::string> Row;
    if (r.state < dtv::t2::Dvbt2Status::Locked && !r.why.empty()) t.signal.push_back(Row("Receiver", r.why));
    if (r.state >= dtv::t2::Dvbt2Status::Signalling && r.l1) {
        t.signal.push_back(Row("Frame", fmt("%.0fK", r.shape.fft / 1024.0) + (r.shape.extended ? " ext" : "") + ", guard " +
                                            dtv::t2::guardName(r.shape.guard) + fmt(", PP%.0f", r.shape.pp)));
        for (std::size_t i = 0; i < r.post.plps.size(); ++i)
            if (r.post.plps[i].id == r.plp) {
                const dtv::t2::PlpInfo& p = r.post.plps[i];
                t.signal.push_back(Row("PLP " + std::to_string(p.id),
                                       std::string(dtv::t2::modName(p.mod)) + " " +
                                           dtv::t2::codeRateName(static_cast<dtv::t2::CodeRate>(p.cod)) +
                                           (p.fecType ? ", 64K" : ", 16K") + (p.rotation ? ", rotated" : "")));
            }
    }
    if (r.state == dtv::t2::Dvbt2Status::Locked) {
        t.signal.push_back(Row("MER", fmt("%.1f dB", r.mer)));
        t.signal.push_back(Row("Offset", fmt("%+.1f kHz", r.cfoHz / 1000) + fmt(", clock %+.1f ppm", r.clockPpm)));
        t.signal.push_back(Row("LDPC", fmt("%.1f iterations", r.ldpcIterations) + fmt(", BCH fixed %.0f", static_cast<double>(r.bchFixed))));
        t.signal.push_back(Row("FEC blocks", fmt("%.0f ok, ", static_cast<double>(r.fecOk)) + fmt("%.0f bad", static_cast<double>(r.fecBad))));
        t.signal.push_back(Row("Packets", fmt("%.0f", static_cast<double>(r.packets))));
    }
    t.network = m.demux.networkName();
    t.serviceId = m.shown;
    if (const dtv::Service* s = m.shown ? m.demux.service(static_cast<std::uint16_t>(m.shown)) : 0) {
        t.serviceName = s->name;
        t.provider = s->provider;
        t.present = s->present;
        t.following = s->following;
        t.lcn = s->lcn;
        t.encrypted = s->scrambled();
        if (const dtv::EsInfo* v = pictureOf(*s)) {
            t.videoFormat = dtv::streamName(*v);
            if (m.lastW > 0 && decodable(*v)) t.videoFormat += fmt(" %.0f", static_cast<double>(m.lastW)) + fmt("x%.0f", static_cast<double>(m.lastH));
            if (!decodable(*v) && !s->scrambled()) t.videoRefusal = dtv::streamName(*v);
        }
        if (const dtv::EsInfo* a = soundOf(*s)) t.audioFormat = dtv::streamName(*a);
    }
    if (m.aacReady && m.aac.sampleRate()) {
        char b[80];
        const char* name = m.aac.ps() ? "HE-AAC v2" : m.aac.sbr() ? "HE-AAC" : "AAC";
        std::snprintf(b, sizeof b, "%s %g kHz", name, m.aac.sampleRate() / 1000.0);
        t.audioFormat = b;
    } else if (m.mp2.sampleRate()) {
        char b[80];
        std::snprintf(b, sizeof b, "MPEG Layer II %g kHz %u kbit/s", m.mp2.sampleRate() / 1000.0, m.mp2.bitrateKbps());
        t.audioFormat = b;
    }
    // DVB sends UTC (TDT / TOT); the TOT's offset gives local time.
    t.clockValid = m.demux.hasClock();
    t.localOffsetMinutes = m.demux.clockOffsetMinutes();
    if (t.clockValid) t.stationTime = m.demux.clock();
    t.pictures = m.video.decoded();
    t.concealedMbs = m.video.concealed();
    if (m.video.running()) {
        const std::string why = m.video.refusal();
        if (!why.empty()) t.videoRefusal = why;
    }
    if (m.clipping)
        t.signal.push_back(Row("Gain", "too high: " + fmt("%.2f", 100 * m.clipShare) + " % of samples clip; lower it (g)"));
    if (m.stage > 0)
        t.signal.push_back(Row("Computer", "busy (" + fmt("%.1f s behind", m.lag) + fmt(", %.0f %% of real time): ", 100 * m.load) +
                                               Impl::stageName(m.stage) + (m.skippedSec > 0 ? fmt("; %.1f s of signal skipped", m.skippedSec) : std::string())));
    else if (m.video.skipping())
        t.signal.push_back(Row("Picture", "the computer is behind: every other picture shown"));
    t.audioUnits = m.audioUnits;
    t.audioErrors = m.audioErrors;
    t.ts = m.demux.stats();
    t.refusal = m.saidRefusal;
    m.rx->constellation(t.constellation);
    return t;
}

void Dvbt2Decoder::setKeepTs(bool on) {
    d_->keepTs = on;
    if (!on) d_->ts.clear();
}

void Dvbt2Decoder::takeTs(std::vector<unsigned char>& bytes) {
    bytes.insert(bytes.end(), d_->ts.begin(), d_->ts.end());
    d_->ts.clear();
}

}  // namespace dec
