// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/IsdbtTv.cpp
//  Layer:  Library libtuiradio-decoders
//
//  ISDB-T one-seg television: the IQ front end, the service chosen, the
//  sound and the picture with their timing, and what the receiver reports.
//  See IsdbtTv.h; the receiver itself is in src/dtv/.
//
//  Timing.  Pictures carry the PTS of their access unit, sound the PTS of
//  its PES (then counted on by the samples).  The sound handed out with
//  takeAudio leaves a clock: the PTS just past the last sample given.  The
//  caller says how long that sound waits before it is heard, so the picture
//  due is the one whose PTS is at most clock - delay.  Without sound (none
//  decoded for 2 s), pictures are paced by the IQ itself: the samples
//  processed are real time, and the first picture is shown 0.3 s after it
//  arrived.
// ============================================================================
#include "IsdbtTv.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <deque>
#include <limits>
#include <map>
#include <set>

#include "codecs/Aac.h"
#include "dsp/DspCommon.h"
#include "dsp/Filters.h"
#include "dtv/H264.h"
#include "dtv/Latm.h"

namespace dec {

namespace {

typedef std::complex<float> Cf;
const double kPi = 3.14159265358979323846;
const double FS = dtv::isdbt::kOneSegRate;          // 1.015873 MS/s
const double kMinRate = FS - 1, kMaxRate = 20.1e6;
const double kNoSignalSeconds = 4;  // searching this long: "No ISDB-T signal"
// The segment is 429 kHz wide (mode 3); what lies beyond 400 kHz would fold
// back into it at FS.
const double kPassHz = 225e3, kStopHz = 400e3, kAttenDb = 60;
const double kDecimateFrom = 4e6, kStageRate = 2e6;  // integer decimation first, to at least 2 MS/s
const int kMaxTaps = 511;
const long long kTick = 90000;                      // PTS units per second
const std::size_t kMaxPictures = 12;
const double kMaxAudioSeconds = 8;

// a - b, both 33-bit PTS values, the short way round.
long long ptsDiff(long long a, long long b) {
    const long long m = 1LL << 33;
    long long d = (a - b) % m;
    if (d < 0) d += m;
    return d >= m / 2 ? d - m : d;
}
long long ptsWrap(long long v) {
    const long long m = 1LL << 33;
    v %= m;
    return v < 0 ? v + m : v;
}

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

// Any rate to FS: the channel mixed to 0 Hz at the input rate, integer
// decimation (from kDecimateFrom up), then the resampler.  At FS itself
// only the mixer.
struct RateConverter {
    double rate = 0;
    double phase = 0;
    dsp::detail::FirDecimator decim;
    bool decimating = false, direct = false;
    dsp::detail::Resampler resample;
    std::vector<float> re, im, dre, dim, ore, oim;
    std::vector<Cf> out;

    void setup(double r) {
        rate = r;
        phase = 0;
        direct = std::fabs(r - FS) <= 1;
        const int d = r >= kDecimateFrom ? static_cast<int>(r / kStageRate) : 1;
        decimating = d > 1 && !direct;
        const double mid = r / std::max(1, d);
        if (decimating) decim.setup(dsp::detail::designLowPass(r, kPassHz, mid - kStopHz, kAttenDb, kMaxTaps), d);
        if (!direct) resample.setup(decimating ? mid : r, FS, kPassHz, kStopHz, kAttenDb);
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
        }
        phase = std::fmod(std::atan2(sn, c) + 2 * kPi, 2 * kPi);
        if (direct) {
            out.resize(n);
            for (std::size_t i = 0; i < n; ++i) out[i] = Cf(re[i], im[i]);
            return;
        }
        const float* inRe = &re[0];
        const float* inIm = &im[0];
        std::size_t m = n;
        if (decimating) {
            dre.resize(decim.maxOutput(n));
            dim.resize(decim.maxOutput(n));
            m = decim.process(&re[0], &im[0], n, &dre[0], &dim[0]);
            inRe = dre.empty() ? 0 : &dre[0];
            inIm = dim.empty() ? 0 : &dim[0];
        }
        ore.resize(resample.maxOutput(m) + 1);
        oim.resize(resample.maxOutput(m) + 1);
        const std::size_t k = m ? resample.process(inRe, inIm, m, &ore[0], &oim[0]) : 0;
        out.resize(k);
        for (std::size_t i = 0; i < k; ++i) out[i] = Cf(ore[i], oim[i]);
    }
};

struct QueuedPicture {
    dtv::h264::Picture pic;
    unsigned number;
};

}  // namespace

// ---------------------------------------------------------------------------
const std::vector<TvChannel>& isdbtChannels() {
    static std::vector<TvChannel> list;
    if (list.empty()) {
        for (int n = 7; n <= 13; ++n) list.push_back(TvChannel{n, (177 + 6.0 * (n - 7) + 1.0 / 7) * 1e6});
        for (int n = 14; n <= 51; ++n) list.push_back(TvChannel{n, (473 + 6.0 * (n - 14) + 1.0 / 7) * 1e6});
    }
    return list;
}

bool isdbtChannelNear(double hz, TvChannel& out, double within) {
    const std::vector<TvChannel>& l = isdbtChannels();
    bool found = false;
    for (std::size_t i = 0; i < l.size(); ++i)  // (the nearest: within may span two channels)
        if (std::fabs(l[i].hz - hz) <= within && (!found || std::fabs(l[i].hz - hz) < std::fabs(out.hz - hz))) {
            out = l[i];
            found = true;
        }
    return found;
}

// ---------------------------------------------------------------------------
struct IsdbtDecoder::Impl {
    RateConverter conv;
    bool rateOk = true;
    double lastDial = std::numeric_limits<double>::quiet_NaN();
    double tunedIq = 0;  // iqSeconds() when this channel started ("no signal" after a while)
    unsigned long long iqSamples = 0;  // at FS
    double timestamp = 0, timestampIq = 0;

    std::unique_ptr<dtv::isdbt::IsdbtRx> rx;
    dtv::TsDemux demux;
    dtv::h264::Decoder video;
    dtv::LatmParser latm;
    dtv::AdtsSplitter adts;
    codec::AacDecoder aac;
    unsigned ascGeneration = 0;
    bool aacReady = false;

    // The service shown.
    unsigned wanted = 0;
    bool userChose = false;
    unsigned shown = 0;
    std::uint16_t vPid = 0, aPid = 0;
    std::uint8_t vType = 0, aType = 0;
    unsigned demuxGen = ~0u;

    // Sound.
    std::vector<float> audio;     // stereo, waiting for takeAudio
    long long audioHead = -1;     // PTS of audio[0]
    long long audioEnd = -1;      // PTS just past the last sample handed out
    double lastAudioIq = -1;      // IQ seconds when sound was last handed out
    int rate = 48000;
    unsigned long long audioUnits = 0, audioErrors = 0;
    std::vector<float> pcm;
    std::vector<std::uint8_t> unit;

    // Picture.
    std::deque<QueuedPicture> pictures;
    unsigned pictureCount = 0;
    bool videoMap = false;
    long long mapPts = 0;
    double mapIq = 0;
    int lastW = 0, lastH = 0;

    // Messages.
    std::string text;
    bool saidTmcc = false, saidTs = false, saidNetwork = false;
    std::set<unsigned> saidServices;
    std::string saidNow;
    std::string saidRefusal;
    long long lastClock = -1;
    double clockIq = 0;

    bool keepTs = false;
    std::vector<unsigned char> ts;

    Impl() { clearAll(); }

    double iqSeconds() const { return static_cast<double>(iqSamples) / FS; }

    void clearAll() {
        rx.reset(new dtv::isdbt::IsdbtRx());
        rx->setPacketHandler([this](const unsigned char* p) { packet(p); });
        demux.reset();
        demux.setPesHandler([this](const dtv::Pes& pes) { onPes(pes); });
        conv.rate = 0;
        stopService();
        shown = 0;
        demuxGen = ~0u;
        saidTmcc = saidTs = saidNetwork = false;
        saidServices.clear();
        saidNow.clear();
        saidRefusal.clear();
        lastClock = -1;
        ts.clear();
        tunedIq = iqSeconds();
    }

    void stopService() {
        demux.unsubscribeAll();
        vPid = aPid = 0;
        vType = aType = 0;
        video.reset();
        latm.reset();
        adts.reset();
        aac.close();
        aacReady = false;
        ascGeneration = latm.configGeneration();
        audio.clear();
        audioHead = audioEnd = -1;
        lastAudioIq = -1;
        pictures.clear();
        videoMap = false;
        lastW = lastH = 0;
    }

    void packet(const unsigned char* p) {
        if (keepTs && ts.size() < (64u << 20)) ts.insert(ts.end(), p, p + dtv::kTsPacket);
        demux.feedPacket(p);
    }

    // -----------------------------------------------------------------------
    void choose() {
        demuxGen = demux.generation();
        const std::map<std::uint16_t, dtv::Service>& all = demux.services();
        const dtv::Service* pick = 0;
        if (wanted) {
            const dtv::Service* s = demux.service(static_cast<std::uint16_t>(wanted));
            if (s && s->hasPmt) pick = s;
            else if (userChose && s) return;  // its PMT is still to come
        }
        if (!pick) {  // a one-seg service with a picture first, then any with a picture, then sound
            for (int pass = 0; pass < 3 && !pick; ++pass)
                for (std::map<std::uint16_t, dtv::Service>::const_iterator it = all.begin(); it != all.end() && !pick; ++it) {
                    const dtv::Service& s = it->second;
                    if (!s.hasPmt) continue;
                    const bool oneSeg = s.pmtPid >= 0x1fc8 && s.pmtPid <= 0x1fcf;
                    if ((pass == 0 && oneSeg && s.videoPid()) || (pass == 1 && s.videoPid()) || (pass == 2 && s.audioPid())) pick = &s;
                }
        }
        if (!pick) return;
        if (pick->id == shown && pick->videoPid() == vPid && pick->audioPid() == aPid) return;
        const bool sameService = pick->id == shown;
        stopService();
        shown = pick->id;
        vPid = pick->videoPid();
        aPid = pick->audioPid();
        vType = pick->videoType();
        aType = pick->audioType();
        if (vPid && vType == dtv::StreamH264) demux.subscribe(vPid);
        if (aPid && (aType == dtv::StreamAacLatm || aType == dtv::StreamAacAdts)) demux.subscribe(aPid, true);
        if (!sameService) {
            text += "Showing " + (pick->name.empty() ? std::string("service ") + std::to_string(pick->id) : pick->name);
            if (vPid && vType != dtv::StreamH264) text += " (its picture is not H.264: not shown)";
            if (aPid && aType != dtv::StreamAacLatm && aType != dtv::StreamAacAdts) text += " (its sound is not AAC: not played)";
            text += "\n";
            saidNow.clear();
        }
    }

    void onPes(const dtv::Pes& pes) {
        if (pes.pid == vPid && vPid) {
            video.decode(pes.data, pes.size, pes.pts);
            takePictures();
        } else if (pes.pid == aPid && aPid) {
            audioPes(pes);
        }
    }

    void takePictures() {
        dtv::h264::Picture p;
        while (video.takePicture(p)) {
            lastW = p.width;
            lastH = p.height;
            QueuedPicture q;
            q.number = ++pictureCount;
            q.pic = std::move(p);
            pictures.push_back(std::move(q));
            if (pictures.size() > kMaxPictures) pictures.pop_front();
        }
    }

    void audioPes(const dtv::Pes& pes) {
        long long pts = pes.pts;
        if (aType == dtv::StreamAacLatm) {
            latm.feed(pes.data, pes.size);
            while (latm.takeUnit(unit)) {
                if (latm.configGeneration() != ascGeneration) {
                    ascGeneration = latm.configGeneration();
                    aacReady = aac.init(latm.config());
                }
                decodeUnit(pts);
                pts = -1;
            }
        } else {
            adts.feed(pes.data, pes.size);
            while (adts.takeFrame(unit)) {
                if (!aacReady) aacReady = aac.initAdts(&unit[0], unit.size());
                decodeUnit(pts);
                pts = -1;
            }
        }
        if (pes.partial) {  // the frame the lost packet cut: dropped, not decoded half
            latm.dropPending();
            adts.reset();
        }
    }

    void decodeUnit(long long pts) {
        if (!aacReady) return;
        ++audioUnits;
        if (!aac.decode(unit, pcm)) {
            ++audioErrors;
            return;
        }
        if (pcm.empty()) return;  // (the first units with SBR: its delay)
        const unsigned ch = std::max(1u, aac.channels());
        const std::size_t frames = pcm.size() / ch;
        if (aac.sampleRate() >= 8000 && aac.sampleRate() <= 96000) rate = static_cast<int>(aac.sampleRate());
        if (audio.empty()) audioHead = pts >= 0 ? pts : audioEnd;
        for (std::size_t i = 0; i < frames; ++i) {
            const float l = pcm[i * ch], r = ch > 1 ? pcm[i * ch + 1] : l;
            audio.push_back(l);
            audio.push_back(r);
        }
        // Nobody takes the sound: keep the newest seconds.
        const std::size_t max = static_cast<std::size_t>(kMaxAudioSeconds * rate) * 2;
        if (audio.size() > max) {
            const std::size_t drop = audio.size() - max;
            audio.erase(audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(drop));
            if (audioHead >= 0) audioHead = ptsWrap(audioHead + static_cast<long long>(drop / 2) * kTick / rate);
        }
    }

    // -----------------------------------------------------------------------
    void announce() {
        const dtv::isdbt::RxStatus r = rx->status();
        if (r.tmccLocked && !saidTmcc) {
            saidTmcc = true;
            char b[64];
            std::snprintf(b, sizeof b, "ISDB-T found: mode %d, guard 1/%d; ", r.mode, r.guard);
            text += b + dtv::isdbt::describe(r.tmcc, r.mode) + "\n";
        }
        if (r.stage == dtv::isdbt::RxStatus::Searching && saidTmcc) {
            text += "Signal lost; searching\n";
            saidTmcc = saidTs = false;
        }
        if (r.tsLocked && !saidTs) {
            saidTs = true;
            text += "Transport stream locked\n";
        }
        if (!saidNetwork && !demux.networkName().empty()) {
            saidNetwork = true;
            text += "Network: " + demux.networkName() + "\n";
        }
        const std::map<std::uint16_t, dtv::Service>& all = demux.services();
        for (std::map<std::uint16_t, dtv::Service>::const_iterator it = all.begin(); it != all.end(); ++it) {
            const dtv::Service& s = it->second;
            if (s.name.empty() || saidServices.count(s.id)) continue;
            saidServices.insert(s.id);
            text += "Service " + s.name + (s.provider.empty() ? "" : " (" + s.provider + ")") +
                    (s.hasPmt ? "" : ", not in the one-seg layer") + "\n";
        }
        if (shown) {
            const dtv::Service* s = demux.service(static_cast<std::uint16_t>(shown));
            if (s && s->present.valid) {
                std::string now = "Now: " + s->present.name + " (" + hhmm(s->present.start) + "-" +
                                  hhmm(s->present.start + s->present.duration) + ")";
                if (s->following.valid) now += "; next: " + s->following.name + " at " + hhmm(s->following.start);
                if (now != saidNow) {
                    saidNow = now;
                    text += now + "\n";
                }
            }
        }
        std::string refusal = *video.lastRefusal() ? std::string("picture: ") + video.lastRefusal() : std::string();
        if (refusal.empty() && *latm.refusal()) refusal = std::string("sound: ") + latm.refusal();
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
IsdbtDecoder::IsdbtDecoder() : d_(new Impl) {}
IsdbtDecoder::~IsdbtDecoder() {}

void IsdbtDecoder::reset() {
    const bool keep = d_->keepTs;
    d_.reset(new Impl);
    d_->keepTs = keep;
}

void IsdbtDecoder::process(const float*, std::size_t, double) {}

void IsdbtDecoder::setTimestamp(double unixSeconds) {
    d_->timestamp = unixSeconds;
    d_->timestampIq = d_->iqSeconds();
}

void IsdbtDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    Impl& m = *d_;
    if (!n || !iq) return;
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
    if (isdbtChannelNear(dialHz, ch)) target = ch.hz;
    if (m.conv.rate != rate) m.conv.setup(rate);
    m.conv.process(iq, n, target - centerHz);
    if (!m.conv.out.empty()) {
        m.rx->process(&m.conv.out[0], m.conv.out.size());
        m.iqSamples += m.conv.out.size();
    }
    if (m.demux.generation() != m.demuxGen) m.choose();
    m.announce();
}

void IsdbtDecoder::takeText(std::string& out) {
    out += d_->text;
    d_->text.clear();
}

Status IsdbtDecoder::status() const {
    const Impl& m = *d_;
    const dtv::isdbt::RxStatus r = m.rx->status();
    Status s;
    s.signal = r.stage >= dtv::isdbt::RxStatus::PilotSearch;
    s.locked = r.tsLocked;
    s.snrDb = r.stage == dtv::isdbt::RxStatus::Tracking ? r.merDb : 0;
    const double all = static_cast<double>(r.packetsOk + r.packetsBad);
    s.quality = all > 0 ? r.packetsOk / all : 0;
    char b[160];
    if (r.mode) {
        std::snprintf(b, sizeof b, "ISDB-T mode %d 1/%d", r.mode, r.guard);
        s.mode = b;
    } else {
        s.mode = "ISDB-T";
    }
    if (!m.rateOk) {
        s.info = "ISDB-T needs 1.02 MS/s or more (2.031746 best)";
    } else if (r.stage != dtv::isdbt::RxStatus::Tracking) {
        if (r.stage == dtv::isdbt::RxStatus::Searching) {  // in plain words; after a few seconds, "No ..."
            TvChannel ch;
            s.info = m.iqSeconds() - m.tunedIq > kNoSignalSeconds ? "No ISDB-T signal" : "Searching for ISDB-T";
            if (m.lastDial == m.lastDial && isdbtChannelNear(m.lastDial, ch, 3e6)) {
                std::snprintf(b, sizeof b, " on TV %d (%.3f MHz)", ch.number, ch.hz / 1e6);
                s.info += b;
            }
        } else {
            s.info = "ISDB-T: synchronising";
        }
    } else {
        const dtv::isdbt::Layer& a = r.tmcc.layer[0];
        std::snprintf(b, sizeof b, "Mode %d 1/%d %s %s  MER %.1f dB", r.mode, r.guard, r.tmccLocked ? dtv::isdbt::modulationName(a.mod) : "?",
                      r.tmccLocked ? dtv::codeRateName(a.rate) : "", r.merDb);
        s.info = b;
        if (m.shown) {
            const dtv::Service* sv = m.demux.service(static_cast<std::uint16_t>(m.shown));
            if (sv && !sv->name.empty()) s.info += "  " + sv->name;
            if (sv && sv->present.valid) s.info += ": " + sv->present.name;
        }
    }
    if (m.demux.hasClock() && m.lastClock >= 0) {
        s.timeValid = true;
        const double utc = static_cast<double>(m.lastClock) - 60.0 * m.demux.clockOffsetMinutes();
        s.stationTime = utc + (m.iqSeconds() - m.clockIq);
        s.station = m.demux.networkName();
        if (m.timestamp > 0) {
            s.clockOffset = s.stationTime - (m.timestamp + (m.iqSeconds() - m.timestampIq));
            s.clockError = 1.0;
        }
    }
    return s;
}

int IsdbtDecoder::audioRate() const { return d_->rate; }

void IsdbtDecoder::takeAudio(std::vector<float>& stereo) {
    Impl& m = *d_;
    if (m.audio.empty()) return;
    stereo.insert(stereo.end(), m.audio.begin(), m.audio.end());
    if (m.audioHead >= 0) m.audioEnd = ptsWrap(m.audioHead + static_cast<long long>(m.audio.size() / 2) * kTick / m.rate);
    m.audio.clear();
    m.audioHead = -1;
    m.lastAudioIq = m.iqSeconds();
}

bool IsdbtDecoder::takeVideoFrame(VideoFrame& f, double audioDelaySeconds) {
    Impl& m = *d_;
    if (m.pictures.empty()) return false;
    const double iqNow = m.iqSeconds();
    const bool audioClock = m.audioEnd >= 0 && m.lastAudioIq >= 0 && iqNow - m.lastAudioIq < 2.0;
    long long now;
    if (audioClock) {
        m.videoMap = false;
        now = ptsWrap(m.audioEnd - static_cast<long long>(std::max(0.0, audioDelaySeconds) * kTick));
    } else {
        if (!m.videoMap && m.pictures.front().pic.pts >= 0) {
            m.videoMap = true;
            m.mapPts = m.pictures.front().pic.pts;
            m.mapIq = iqNow + 0.3;
        }
        now = m.videoMap ? ptsWrap(m.mapPts + static_cast<long long>((iqNow - m.mapIq) * kTick)) : 0;
    }
    bool got = false;
    QueuedPicture chosen;
    while (!m.pictures.empty()) {
        QueuedPicture& q = m.pictures.front();
        const long long d = q.pic.pts >= 0 ? ptsDiff(q.pic.pts, now) : 0;
        if (d > 5 * kTick) {  // the clocks disagree (a new stream, a jump): take it, follow it from here
            if (!audioClock) {
                m.mapPts = q.pic.pts;
                m.mapIq = iqNow;
            }
        } else if (d > 0) {
            break;  // not due yet
        }
        chosen = std::move(q);
        m.pictures.pop_front();
        got = true;
        if (d > 5 * kTick) break;
    }
    if (!got) return false;
    f.width = chosen.pic.width;
    f.height = chosen.pic.height;
    f.pts = chosen.pic.pts;
    f.number = chosen.number;
    dtv::h264::toRgb(chosen.pic, f.rgb);
    return true;
}

std::vector<Service> IsdbtDecoder::services() const {
    const Impl& m = *d_;
    std::vector<Service> out;
    const std::map<std::uint16_t, dtv::Service>& all = m.demux.services();
    for (std::map<std::uint16_t, dtv::Service>::const_iterator it = all.begin(); it != all.end(); ++it) {
        const dtv::Service& s = it->second;
        if (!s.hasPmt) continue;  // not in the layer received
        Service v;
        v.id = s.id;
        v.label = s.name.empty() ? "Service " + std::to_string(s.id) : s.name;
        v.detail = s.present.valid ? s.present.name : std::string(s.videoPid() ? "TV" : "radio");
        v.audio = s.audioPid() != 0;
        v.video = s.videoPid() != 0;
        v.selected = s.id == m.shown;
        out.push_back(v);
    }
    return out;
}

bool IsdbtDecoder::selectService(unsigned id) {
    Impl& m = *d_;
    if (id > 0xffff || !m.demux.service(static_cast<std::uint16_t>(id))) return false;
    m.wanted = id;
    m.userChose = true;
    m.choose();
    return true;
}

TvInfo IsdbtDecoder::tv() const {
    const Impl& m = *d_;
    TvInfo t;
    t.rx = m.rx->status();
    t.network = m.demux.networkName();
    t.serviceId = m.shown;
    if (const dtv::Service* s = m.shown ? m.demux.service(static_cast<std::uint16_t>(m.shown)) : 0) {
        t.serviceName = s->name;
        t.provider = s->provider;
        t.present = s->present;
        t.following = s->following;
    }
    if (m.lastW > 0) t.videoFormat = "H.264 " + std::to_string(m.lastW) + "x" + std::to_string(m.lastH);
    if (m.aacReady && m.aac.sampleRate()) {
        char b[80];
        const char* name = m.aac.ps() ? "HE-AAC v2" : m.aac.sbr() ? "HE-AAC" : "AAC";
        std::snprintf(b, sizeof b, "%s %g kHz", name, m.aac.sampleRate() / 1000.0);
        t.audioFormat = b;
    }
    t.clockValid = m.demux.hasClock();
    t.localOffsetMinutes = m.demux.clockOffsetMinutes();
    if (t.clockValid) t.stationTime = m.demux.clock() - 60LL * t.localOffsetMinutes;
    t.pictures = m.video.stats().pictures;
    t.concealedMbs = m.video.stats().concealedMbs;
    t.audioUnits = m.audioUnits;
    t.audioErrors = m.audioErrors;
    t.ts = m.demux.stats();
    t.refusal = m.saidRefusal;
    t.constellation = m.rx->constellation();
    return t;
}

std::vector<std::complex<float> > IsdbtDecoder::constellation() const { return d_->rx->constellation(); }

void IsdbtDecoder::setKeepTs(bool on) {
    d_->keepTs = on;
    if (!on) d_->ts.clear();
}

void IsdbtDecoder::takeTs(std::vector<unsigned char>& bytes) {
    bytes.insert(bytes.end(), d_->ts.begin(), d_->ts.end());
    d_->ts.clear();
}

}  // namespace dec
