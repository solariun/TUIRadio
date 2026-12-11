// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/TsPlayer.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The TV player DVB-T2 and DATV share (TsPlayer.h); moved out of
//  Dvbt2Tv.cpp unchanged in what it does (spec D55).
//
//  Picture.  HEVC (src/dtv/Hevc) or H.264 (src/dtv/H264), decoded on a
//  thread of its own (VideoWorker) since an HD picture takes milliseconds:
//  the PES go in, pictures come out as small RGB frames (640 wide at most,
//  for the terminal) with their PTS; takeVideoFrame gives the one due when
//  the sound being heard was sent.  When the computer cannot keep up the
//  pictures nothing refers to are skipped (half the frame rate, no
//  damage); far behind, the waiting PES are dropped and decoding starts
//  again at the next random access point.
// ============================================================================
#include "TsPlayer.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <thread>

#include "codecs/Aac.h"
#include "codecs/Mp2.h"
#include "dtv/H264.h"
#include "dtv/Hevc.h"
#include "dtv/Latm.h"

namespace dec {

namespace {
const std::size_t kMaxPicturesOut = 50;  // decoded pictures waiting to be shown, at most
const int kNoLcnLast = 100000;           // a service without an LCN sorts after every numbered one
}  // namespace

namespace {

const double kMaxAudioSeconds = 8;
const long long kTick = 90000;     // PTS units per second
const int kMaxRgbWidth = 640;      // pictures are shrunk to this for the terminal
const std::size_t kBehindSkip = 40, kBehindOk = 8, kBehindDrop = 400;  // waiting PES (about 50 a second)
const double kAudioClockSeconds = 2.0;   // sound handed out this recently: it is the clock
const double kVideoMapLead = 0.3;        // without sound: the first picture shown this late
const long long kJumpTicks = 5 * kTick;  // clocks further apart than this: a new stream
const std::size_t kMaxMpaBytes = 65536, kMaxTextBytes = 65536;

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
        while (out_.size() > kMaxPicturesOut) out_.pop_front();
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

// The sound kinds the player plays.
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
        const int la = a->lcn < 0 ? kNoLcnLast : a->lcn, lb = b->lcn < 0 ? kNoLcnLast : b->lcn;
        return la < lb;
    });
    return v;
}

}  // namespace

struct TsPlayer::Impl {
    std::string standard;
    double now = 0;  // the signal's clock (seconds)

    dtv::TsDemux demux;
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
    bool videoMap = false;  // no sound clock: pictures paced by the signal's clock from mapPts
    long long mapPts = 0;
    double mapIq = 0;

    // Sound.
    std::vector<float> audio;     // stereo, waiting for takeAudio
    long long pesPts = -1;        // of the audio PES being decoded
    long long basePts = -1;       // PTS of the sound from where baseFrames counts
    unsigned long long baseFrames = 0;
    long long bufferEndPts = -1;  // PTS just past audio's last sample
    long long audioEnd = -1;      // PTS just past the last sample handed out
    double lastAudioIq = -1;      // signal seconds when sound was last handed out
    int rate = 48000;
    unsigned long long audioUnits = 0, audioErrors = 0;
    std::vector<float> pcm;
    std::vector<std::uint8_t> unit;

    // Messages.
    std::string text;
    bool saidNetwork = false;
    std::set<unsigned> saidServices;
    std::string saidNow, saidRefusal, refusal, saidPlaying;
    long long lastClock = -1;
    double clockIq = 0;

    explicit Impl(const std::string& s) : standard(s) { clear(true); }

    void clear(bool forgetChoice) {
        demux.reset();
        demux.setDvb(true);
        demux.setPesHandler([this](const dtv::Pes& pes) { onPes(pes); });
        stopService();
        shown = 0;
        demuxGen = ~0u;
        saidNetwork = false;
        saidServices.clear();
        saidNow.clear();
        saidRefusal.clear();
        saidPlaying.clear();
        refusal.clear();
        lastClock = -1;
        if (forgetChoice) {
            wanted = 0;
            userChose = false;
        }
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
        // None has sound (DATV often sends a picture alone): the first with a picture.
        for (std::size_t i = 0; i < all.size() && !pick; ++i)
            if (pictureOf(*all[i])) pick = all[i];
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
        std::string line = "Playing " + safeText(s->name);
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
        if (mpaBuf.size() > kMaxMpaBytes) mpaBuf.clear();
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

    void announce() {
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
            line += safeText(s.name);  // (from the air: one line, printable)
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
                std::string line = "Now: " + safeText(s->present.name) + " (" + hhmm(s->present.start) + "-" +
                                   hhmm(s->present.start + s->present.duration) + " UTC)";
                if (s->following.valid) line += "; next: " + safeText(s->following.name) + " at " + hhmm(s->following.start);
                if (line != saidNow) {
                    saidNow = line;
                    text += line + "\n";
                }
            }
        }
        refusal = *latm.refusal() ? std::string("sound: ") + latm.refusal() : std::string();
        if (!refusal.empty() && refusal != saidRefusal) text += "Cannot decode the " + refusal + "\n";
        saidRefusal = refusal;
        if (demux.hasClock() && demux.clock() != lastClock) {
            lastClock = demux.clock();
            clockIq = now;
        }
        if (text.size() > kMaxTextBytes) text.erase(0, text.size() - kMaxTextBytes);
    }
};

// ---------------------------------------------------------------------------
namespace {
const double kBusyOn = 0.9, kBusyOff = 0.8;  // processIq's time / the signal's: shed pictures, and stop
// How late a block may come (seconds it waited in the radio's queue, which
// holds 2 s) before each stage of shedding; catching up means under kLagOk
// for kCalmSeconds of signal, then one stage down.
const double kLagStage[TvPace::kTopStage + 1] = {0, 0.25, 0.5, 0.8, 1.2};
const double kLagOk = 0.1, kLagDropUntil = 0.2, kCalmSeconds = 3;
const double kSettleSeconds = 3;  // the first seconds' load is the lock's set-up
}  // namespace

TvPace::TvPace() { reset(); }

void TvPace::reset() {
    lag_ = calmFor_ = skipped_ = running_ = 0;
    stage_ = was_ = 0;
    dropping_ = restart_ = false;
}

const char* TvPace::stageName(int s) {
    static const char* n[kTopStage + 1] = {"", "pictures nothing refers to skipped", "picture paused",
                                           "picture paused, error correction cut short", "signal skipped to catch up"};
    return n[std::max(0, std::min(kTopStage, s))];
}

bool TvPace::takeRestart() {
    const bool r = restart_;
    restart_ = false;
    return r;
}

// Up a stage at once, down one after kCalmSeconds caught up; at the top,
// blocks are thrown away until the queue is short.
bool TvPace::step(double secs, double timestamp, double load) {
    lag_ = 0;
    if (timestamp > 0) {
        const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        lag_ = std::max(0.0, now - (timestamp + secs));
    }
    running_ += secs;
    int want = load > kBusyOn && running_ > kSettleSeconds ? 1 : 0;
    for (int s = kTopStage; s > want; --s)
        if (lag_ >= kLagStage[s]) {
            want = s;
            break;
        }
    was_ = stage_;
    if (want > stage_) {
        stage_ = want;
        calmFor_ = 0;
    } else if (stage_ > 0 && lag_ < kLagOk && (stage_ > 1 || load < kBusyOff)) {
        // (the stages the lag brought go when it does: the load is high
        // whenever the signal is there, pictures or not)
        calmFor_ += secs;
        if (calmFor_ >= kCalmSeconds) {
            --stage_;
            calmFor_ = 0;
        }
    } else {
        calmFor_ = 0;
    }
    if (stage_ == kTopStage && lag_ >= kLagStage[kTopStage]) dropping_ = true;
    if (dropping_) {
        if (lag_ > kLagDropUntil) {
            skipped_ += secs;
            return false;
        }
        dropping_ = false;
        restart_ = true;
    }
    return true;
}

// ---------------------------------------------------------------------------
TsPlayer::TsPlayer(const std::string& standard) : d_(new Impl(standard)) {}
TsPlayer::~TsPlayer() {}

void TsPlayer::clear(bool forgetChoice) { d_->clear(forgetChoice); }
void TsPlayer::setSignalSeconds(double s) { d_->now = s; }

void TsPlayer::feed(const std::uint8_t* ts, std::size_t n, double signalSeconds) {
    Impl& m = *d_;
    m.now = signalSeconds;
    if (ts && n) m.demux.feed(ts, n);
    if (m.demux.generation() != m.demuxGen) m.choose();
    m.announce();
}

void TsPlayer::takeText(std::string& out) {
    out += d_->text;
    d_->text.clear();
}

void TsPlayer::addText(const std::string& line) {
    d_->text += line;
    if (d_->text.size() > kMaxTextBytes) d_->text.erase(0, d_->text.size() - kMaxTextBytes);
}

int TsPlayer::audioRate() const { return d_->rate; }

void TsPlayer::takeAudio(std::vector<float>& stereo) {
    Impl& m = *d_;
    stereo.insert(stereo.end(), m.audio.begin(), m.audio.end());
    if (!m.audio.empty()) {
        m.audioEnd = m.bufferEndPts;
        m.lastAudioIq = m.now;
    }
    m.audio.clear();
}

// The newest picture due: the sound heard now (sent audioDelaySeconds ago)
// says the time; without sound, the signal's clock from the first picture.
bool TsPlayer::takeVideoFrame(Decoder::VideoFrame& f, double audioDelaySeconds) {
    Impl& m = *d_;
    if (!m.video.running()) return false;
    const double iqNow = m.now;
    const bool audioClock = m.audioEnd >= 0 && m.lastAudioIq >= 0 && iqNow - m.lastAudioIq < kAudioClockSeconds;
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
            m.mapIq = iqNow + kVideoMapLead;
        }
        now = m.videoMap ? ptsWrap(m.mapPts + static_cast<long long>((iqNow - m.mapIq) * kTick)) : 0;
    }
    bool got = false;
    VideoWorker::Pic chosen;
    while (!q.empty()) {
        VideoWorker::Pic& p = q.front();
        const long long d = p.pts >= 0 ? ptsDiff(p.pts, now) : 0;
        if (d > kJumpTicks) {  // the clocks disagree (a new stream, a jump): take it, follow it from here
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
        if (d > kJumpTicks) break;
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

std::vector<Service> TsPlayer::services() const {
    const Impl& m = *d_;
    std::vector<Service> out;
    const std::vector<const dtv::Service*> all = ordered(m.demux.services());
    for (std::size_t i = 0; i < all.size(); ++i) {
        const dtv::Service& s = *all[i];
        Service v;
        v.id = s.id;
        v.label = (s.lcn >= 0 ? std::to_string(s.lcn) + " " : std::string()) +
                  (s.name.empty() ? "Service " + std::to_string(s.id) : safeText(s.name));
        const dtv::EsInfo* p = pictureOf(s);
        v.detail = p ? std::string("TV, ") + dtv::streamName(*p) : std::string("radio");
        v.video = p != 0;
        if (s.scrambled()) v.detail += ", encrypted";
        if (s.present.valid) v.detail += ": " + safeText(s.present.name);
        const dtv::EsInfo* a = soundOf(s);
        v.audio = a != 0;
        v.selected = s.id == m.shown;
        out.push_back(v);
    }
    return out;
}

bool TsPlayer::selectService(unsigned id) {
    Impl& m = *d_;
    if (id > 0xffff || !m.demux.service(static_cast<std::uint16_t>(id))) return false;
    m.wanted = id;
    m.userChose = true;
    m.choose();
    return true;
}

void TsPlayer::setShed(bool on) { d_->video.setShed(on); }
void TsPlayer::setPaused(bool on) { d_->video.setPaused(on); }
bool TsPlayer::skipping() const { return d_->video.skipping(); }
unsigned TsPlayer::shown() const { return d_->shown; }
const dtv::TsDemux& TsPlayer::demux() const { return d_->demux; }

void TsPlayer::fillTv(TvInfo& t) const {
    const Impl& m = *d_;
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
    t.audioUnits = m.audioUnits;
    t.audioErrors = m.audioErrors;
    t.ts = m.demux.stats();
    t.refusal = m.saidRefusal;
}

std::string TsPlayer::shownSummary() const {
    const Impl& m = *d_;
    std::string out;
    if (!m.shown) return out;
    const dtv::Service* sv = m.demux.service(static_cast<std::uint16_t>(m.shown));
    if (sv && !sv->name.empty()) out += "  " + sv->name;
    if (sv && sv->present.valid) out += ": " + safeText(sv->present.name);
    return out;
}

bool TsPlayer::stationTime(double& unixSeconds, std::string& network) const {
    const Impl& m = *d_;
    if (!m.demux.hasClock() || m.lastClock < 0) return false;
    unixSeconds = static_cast<double>(m.lastClock) + (m.now - m.clockIq);
    network = m.demux.networkName();
    return true;
}

}  // namespace dec
