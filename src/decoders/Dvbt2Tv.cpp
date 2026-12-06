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
//  with sound it can play (by logical channel number).  Its PTS are not
//  used to pace anything (there is no picture yet): the sound goes out as
//  it is decoded.
// ============================================================================
#include "Dvbt2Tv.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <limits>
#include <map>
#include <set>
#include <thread>

#include "codecs/Aac.h"
#include "codecs/Mp2.h"
#include "dsp/Filters.h"
#include "dtv/Dvbt2Fec.h"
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
    for (std::size_t i = 0; i < l.size(); ++i)
        if (std::fabs(l[i].hz - hz) <= within) {
            out = l[i];
            return true;
        }
    return false;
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
    std::uint16_t aPid = 0;
    std::uint8_t aType = 0;
    unsigned demuxGen = ~0u;

    // Sound.
    std::vector<float> audio;  // stereo, waiting for takeAudio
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

    Impl() { clearAll(); }

    double iqSeconds() const { return static_cast<double>(iqSamples) / FS; }

    int workerCount() const {
        if (workers > 0) return workers;
        const unsigned hc = std::thread::hardware_concurrency();
        return std::max(1, static_cast<int>(hc ? hc / 2 : 2));
    }

    void clearAll() {
        rx.reset(new dtv::t2::Dvbt2Rx());
        rx->setWorkers(workerCount());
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
        if (pick->id == shown && pid == aPid) return;
        const bool sameService = pick->id == shown;
        stopService();
        shown = pick->id;
        aPid = pid;
        aType = a ? a->type : 0;
        if (a && playable(*a)) demux.subscribe(aPid, true);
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
        if (const dtv::EsInfo* v = pictureOf(*s)) line += std::string("; picture ") + dtv::streamName(*v) + ": decoded in the HEVC phase";
        return line;
    }

    void onPes(const dtv::Pes& pes) {
        if (pes.pid != aPid || !aPid) return;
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
                keepRecent();
            } else {
                ++audioErrors;
            }
            i += len;
        }
        mpaBuf.erase(mpaBuf.begin(), mpaBuf.begin() + static_cast<std::ptrdiff_t>(i));
        if (mpaBuf.size() > 65536) mpaBuf.clear();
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
    m.audio.clear();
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
        if (const dtv::EsInfo* v = pictureOf(*s)) t.videoFormat = std::string(dtv::streamName(*v)) + " (picture in the HEVC phase)";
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
