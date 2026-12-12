// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  Js8Decoder (Js8.h).  The audio is low-passed and interpolated into two
//  rings, 12800 S/s (Normal, Slow) and 10240 S/s (Fast, Turbo), the rates
//  at which each submode's symbol is a power-of-two number of samples.  The
//  clock is FtxDecoder's: the earliest estimate of when the newest sample
//  was heard, corrected by the clock offset.  Just after each submode's UTC
//  period ends, its period plus 1.4 s of audio is decoded.
//
//  Putting frames together follows JS8Call's main window (band activity,
//  call activity, the message assembled by offset from its first frame to
//  its last): frames of one message share a submode and an offset (within
//  10 Hz) and follow each other within a few periods.
// ============================================================================
#include "Js8.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "Callsign.h"

namespace dec {

namespace {

const double kPi = 3.14159265358979323846;
const double kChunkSeconds = 0.1;
const std::size_t kMaxMessages = 300;
const std::size_t kMaxRecent = 100;
const std::size_t kMaxActivityText = 300;
const double kActivityAge = 15 * 60;   // band activity lines kept this long

bool finite(double v) { return v == v && v - v == 0; }

std::string trim(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && s[a] == ' ') ++a;
    while (b > a && s[b - 1] == ' ') --b;
    return s.substr(a, b - a);
}

// The last `n` bytes of s, cut on a UTF-8 character boundary.
std::string tail(const std::string& s, std::size_t n) {
    if (s.size() <= n) return s;
    std::size_t i = s.size() - n;
    while (i < s.size() && (static_cast<unsigned char>(s[i]) & 0xC0) == 0x80) ++i;
    return s.substr(i);
}

std::string hhmmss(double t) {
    const std::time_t tt = static_cast<std::time_t>(std::floor(t));
    std::tm g;
    gmtime_r(&tt, &g);
    char b[16];
    std::snprintf(b, sizeof b, "%02d:%02d:%02d", g.tm_hour, g.tm_min, g.tm_sec);
    return b;
}

bool isCall(const std::string& s) { return !s.empty() && s[0] != '@' && s[0] != '<'; }

}  // namespace

Js8Decoder::Js8Decoder()
    : mask_(0xF), homeSet_(false), homeLat_(0), homeLon_(0), fLo_(200), fHi_(3000), deep_(true), maxAge_(3600),
      tsPending_(false), ts_(0), nextTs_(0), offset_(0), anchorSet_(false), anchor_(0), inRate_(0), lowpass_(false),
      frames_(0), messagesTotal_(0), lastMs_(0), lastNew_(0), bestSnr_(-99) {
    std::memset(bq_, 0, sizeof bq_);
    std::memset(z_, 0, sizeof z_);
    ring12_.rate = 12800;
    ring10_.rate = 10240;
    ring12_.buf.assign(static_cast<std::size_t>(12800 * 34), 0.f);   // (Slow: 30 s + 1.4 s, and room)
    ring10_.buf.assign(static_cast<std::size_t>(10240 * 14), 0.f);   // (Fast: 10 s + 1.4 s)
    reset();
}

void Js8Decoder::reset() {
    anchorSet_ = false;
    tsPending_ = false;
    nextTs_ = 0;
    inRate_ = 0;
    ring12_.n = ring10_.n = 0;
    ring12_.frac = ring10_.frac = 1;
    ring12_.prev = ring10_.prev = 0;
    for (int i = 0; i < js8::kSubmodes; ++i) {
        lastSet_[i] = false;
        lastPeriod_[i] = 0;
    }
    open_.clear();
    activity_.clear();
    stations_.clear();
    messages_.clear();
    recent_.clear();
    frames_ = messagesTotal_ = 0;
    lastNew_ = 0;
    bestSnr_ = -99;
    out_.clear();
    lines_.clear();
    publish();
}

void Js8Decoder::setTimestamp(double t) {
    if (!finite(t)) return;
    ts_ = t;
    tsPending_ = true;
}

void Js8Decoder::setClockOffset(double off) {
    if (finite(off)) offset_ = off;
}

void Js8Decoder::setSubmodes(unsigned mask) { mask_ = mask & 0xF; }

void Js8Decoder::setMyCall(const std::string& call) {
    myCall_.clear();
    for (std::size_t i = 0; i < call.size(); ++i) myCall_ += static_cast<char>(std::toupper(static_cast<unsigned char>(call[i])));
}

void Js8Decoder::setMyGroups(const std::vector<std::string>& groups) {
    myGroups_.clear();
    for (std::size_t i = 0; i < groups.size(); ++i) {
        std::string g;
        for (std::size_t k = 0; k < groups[i].size(); ++k) g += static_cast<char>(std::toupper(static_cast<unsigned char>(groups[i][k])));
        if (!g.empty() && g[0] != '@') g = "@" + g;
        if (g.size() > 1) myGroups_.push_back(g);
    }
}

bool Js8Decoder::setHome(const std::string& grid) {
    double la, lo;
    if (!Locator::toLatLon(grid, la, lo)) {
        homeSet_ = false;
        return false;
    }
    homeSet_ = true;
    homeLat_ = la;
    homeLon_ = lo;
    return true;
}

void Js8Decoder::setBand(double lo, double hi) {
    if (!(lo >= 0) || !(hi > lo + 100)) return;
    fLo_ = lo;
    fHi_ = std::min(hi, 3600.0);
}

void Js8Decoder::setInputRate(double rate) {
    inRate_ = rate;
    ring12_.step = ring12_.rate / rate;
    ring10_.step = ring10_.rate / rate;
    ring12_.frac = ring10_.frac = 1;
    ring12_.prev = ring10_.prev = 0;
    ring12_.n = ring10_.n = 0;
    anchorSet_ = false;
    std::memset(z_, 0, sizeof z_);
    // above the lower ring's rate: a 6th-order Butterworth low-pass at 0.375 x 10240 (as FtxDecoder's)
    lowpass_ = rate > ring10_.rate * 1.01;
    if (lowpass_) {
        const double fc = std::min(0.375 * ring10_.rate, 0.45 * rate);
        const double K = std::tan(kPi * fc / rate);
        const double Q[3] = {0.51763809, 0.70710678, 1.93185165};
        for (int i = 0; i < 3; ++i) {
            const double norm = 1 / (1 + K / Q[i] + K * K);
            bq_[i][0] = K * K * norm;
            bq_[i][1] = 2 * bq_[i][0];
            bq_[i][2] = bq_[i][0];
            bq_[i][3] = 2 * (K * K - 1) * norm;
            bq_[i][4] = (1 - K / Q[i] + K * K) * norm;
        }
    }
}

void Js8Decoder::process(const float* audio, std::size_t n, double rate) {
    if (!audio || n == 0 || !(rate >= 4000) || !finite(rate)) return;
    if (rate != inRate_) setInputRate(rate);
    const double tBlock = tsPending_ ? ts_ : nextTs_;
    tsPending_ = false;
    nextTs_ = tBlock + n / rate;
    const std::size_t chunkN = std::max<std::size_t>(1, static_cast<std::size_t>(rate * kChunkSeconds));
    for (std::size_t o = 0; o < n; o += chunkN) {
        const std::size_t m = std::min(chunkN, n - o);
        chunk(audio + o, m, tBlock + o / rate);
    }
}

double Js8Decoder::nowUtc() const { return anchor_ + ring12_.n / ring12_.rate - offset_; }

void Js8Decoder::chunk(const float* x, std::size_t n, double t0) {
    Ring* rings[2] = {&ring12_, &ring10_};
    for (std::size_t i = 0; i < n; ++i) {
        double v = finite(x[i]) ? x[i] : 0.0;
        if (lowpass_) {
            for (int s = 0; s < 3; ++s) {
                const double y = bq_[s][0] * v + z_[s][0];
                z_[s][0] = bq_[s][1] * v - bq_[s][3] * y + z_[s][1];
                z_[s][1] = bq_[s][2] * v - bq_[s][4] * y;
                v = y;
            }
            if (!finite(v) || !finite(z_[0][0]) || !finite(z_[1][0]) || !finite(z_[2][0])) {
                std::memset(z_, 0, sizeof z_);
                v = 0;
            }
        }
        const float fv = static_cast<float>(v);
        for (int r = 0; r < 2; ++r) {
            Ring& R = *rings[r];
            const long long L = static_cast<long long>(R.buf.size());
            const double inStep = 1.0 / R.step;
            while (R.frac <= 1.0) {
                R.buf[static_cast<std::size_t>(R.n % L)] = R.prev + (fv - R.prev) * static_cast<float>(R.frac);
                ++R.n;
                R.frac += inStep;
            }
            R.frac -= 1.0;
            R.prev = fv;
        }
    }
    const double est = t0 + n / inRate_ - ring12_.n / ring12_.rate;
    if (!anchorSet_ || std::fabs(est - anchor_) > 1) {
        anchor_ = est;
        anchorSet_ = true;
    } else {
        anchor_ = std::min(anchor_ + 2e-4 * (n / inRate_), est);
    }
    const double now = nowUtc();
    for (int m = 0; m < js8::kSubmodes; ++m) {
        if (!(mask_ & (1u << m))) continue;
        const double P = js8::submodeInfo(static_cast<js8::Submode>(m)).period;
        const long long period = static_cast<long long>(std::floor((now - 0.4) / P));
        if (!lastSet_[m]) {
            lastSet_[m] = true;
            lastPeriod_[m] = period;
            continue;
        }
        if (period == lastPeriod_[m]) continue;
        lastPeriod_[m] = period;
        decodeSubmode(m, (period - 1) * P);
    }
}

void Js8Decoder::decodeSubmode(int mi, double periodStart) {
    const js8::Submode m = static_cast<js8::Submode>(mi);
    const js8::SubmodeInfo& I = js8::submodeInfo(m);
    Ring& R = I.sampleRate == ring12_.rate ? ring12_ : ring10_;
    const double fs = R.rate;
    const long long L = static_cast<long long>(R.buf.size());
    const long long len = std::min(std::min(R.n, static_cast<long long>(std::floor((I.period + 1.4) * fs))), L);
    // (at least the whole transmission: its delay and 79 symbols)
    if (len < (I.startDelay + 79 * I.symbolSeconds) * fs) return;
    const long long s0 = R.n - len;
    work_.resize(static_cast<std::size_t>(len));
    for (long long i = 0; i < len; ++i) work_[static_cast<std::size_t>(i)] = R.buf[static_cast<std::size_t>((s0 + i) % L)];
    const double t0 = anchor_ + s0 / fs - offset_;   // the window's first sample, true time
    js8::DecodeOptions opt;
    opt.fLo = fLo_;
    opt.fHi = fHi_;
    opt.passes = deep_ ? 2 : 1;
    raw_.clear();
    const std::chrono::steady_clock::time_point a = std::chrono::steady_clock::now();
    engine_.decode(m, &work_[0], work_.size(), opt, raw_);
    lastMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
    lastNew_ = static_cast<unsigned>(raw_.size());
    std::sort(raw_.begin(), raw_.end(), [](const js8::Decode& x, const js8::Decode& y) { return x.freq < y.freq; });
    for (std::size_t i = 0; i < raw_.size(); ++i) {
        Js8Heard h;
        h.time = periodStart;
        h.submode = m;
        h.offset = raw_[i].freq;
        h.snr = raw_[i].snr;
        h.dt = t0 + raw_[i].start / fs - (periodStart + I.startDelay);
        js8::unpackFrame(raw_[i].frame, raw_[i].bits3, h.frame);
        bestSnr_ = std::max(bestSnr_, h.snr);
        absorb(h);
    }
    publish();
}

int Js8Decoder::decodeNow() {
    if (!anchorSet_) return 0;
    const unsigned before = frames_;
    const double now = nowUtc();
    for (int m = 0; m < js8::kSubmodes; ++m) {
        if (!(mask_ & (1u << m))) continue;
        const double P = js8::submodeInfo(static_cast<js8::Submode>(m)).period;
        decodeSubmode(m, std::floor((now - 0.4) / P) * P - P);
    }
    return static_cast<int>(frames_ - before);
}

void Js8Decoder::lineFor(const Js8Heard& h) {
    char b[64];
    std::snprintf(b, sizeof b, "%s %c %+3d %+4.1f %4.0f  ", hhmmss(h.time).c_str(), js8::submodeInfo(h.submode).letter, h.snr, h.dt,
                  h.offset);
    Js8Line l;
    l.body = safeText(trim(h.frame.text));
    l.text = b + l.body;
    l.time = h.time;
    l.periodSeconds = js8::submodeInfo(h.submode).period;
    l.offset = h.offset;
    l.from = isCall(h.frame.from) ? h.frame.from : std::string();
    l.frame = true;
    l.cq = h.frame.isHeartbeat || h.frame.isCq || h.frame.to == "@ALLCALL" || h.frame.to == "@HB";
    l.toMe = mine(h.frame.to);
    out_ += l.text;
    out_ += '\n';
    keepLine(l);
}

bool Js8Decoder::mine(const std::string& to) const {
    if (to.empty()) return false;
    if (!myCall_.empty() && to == myCall_) return true;
    for (std::size_t g = 0; g < myGroups_.size(); ++g)
        if (to == myGroups_[g]) return true;
    return false;
}

void Js8Decoder::keepLine(const Js8Line& l) {
    lines_.push_back(l);
    while (lines_.size() > kMaxTextLines) lines_.pop_front();
}

void Js8Decoder::takeTextLines(std::vector<Js8Line>& out) {
    out.insert(out.end(), lines_.begin(), lines_.end());
    lines_.clear();
}

void Js8Decoder::addHeard(const Js8Heard& h) {
    absorb(h);
    publish();
}

void Js8Decoder::absorb(const Js8Heard& h) {
    ++frames_;
    recent_.push_back(h);
    while (recent_.size() > kMaxRecent) recent_.pop_front();
    lineFor(h);
    const js8::Frame& f = h.frame;
    const int bits3 = f.bits3;
    const bool first = (bits3 & js8::TxFirst) != 0, last = (bits3 & js8::TxLast) != 0;
    const double P = js8::submodeInfo(h.submode).period;
    const std::string text = safeText(f.text);

    // ---- the station
    if (isCall(f.from)) {
        Js8Station& s = stations_[f.from];
        s.call = f.from;
        s.lastHeard = h.time;
        s.snr = h.snr;
        s.offset = h.offset;
        s.submode = h.submode;
        ++s.heard;
        std::string grid = f.grid;
        if (grid.empty() && f.isHeartbeat) grid = trim(f.extra);
        if (!grid.empty() && Locator::isValid(grid)) s.grid = grid;
        if (homeSet_ && !s.grid.empty()) {
            double la, lo;
            if (Locator::toLatLon(s.grid, la, lo)) Locator::distanceBearing(homeLat_, homeLon_, la, lo, s.distanceKm, s.bearingDeg);
        }
    }

    // ---- band activity: the text at this offset (a new message starts it again)
    {
        long key = static_cast<long>(std::floor(h.offset + 0.5));
        for (std::map<long, Js8Activity>::iterator it = activity_.begin(); it != activity_.end(); ++it)
            if (std::fabs(it->second.offset - h.offset) <= 10 && it->second.submode == h.submode) {
                key = it->first;
                break;
            }
        Js8Activity& a = activity_[key];
        const bool fresh = a.lastHeard == 0 || first || h.time - a.lastHeard > 3 * P;
        a.offset = h.offset;
        a.submode = h.submode;
        a.snr = h.snr;
        a.lastHeard = h.time;
        a.text = tail(fresh ? text : a.text + text, kMaxActivityText);
    }

    // ---- the message this frame belongs to
    long okey = -1;
    for (std::map<long, Open>::iterator it = open_.begin(); it != open_.end(); ++it)
        if (std::fabs(it->second.msg.offset - h.offset) <= 10 && it->second.msg.submode == h.submode &&
            h.time - it->second.lastTime <= 3 * P) {
            okey = it->first;
            break;
        }
    std::vector<Js8Message> done;
    if (okey >= 0 && first) {   // a new message where one was still open: the old one ends unfinished
        done.push_back(open_[okey].msg);
        open_.erase(okey);
        okey = -1;
    }
    if (okey < 0) {
        okey = static_cast<long>(std::floor(h.offset + 0.5));
        while (open_.count(okey)) ++okey;
        Open& o = open_[okey];
        o.msg = Js8Message();
        o.msg.time = h.time;
        o.msg.submode = h.submode;
        o.msg.offset = h.offset;
    }
    Open& o = open_[okey];
    o.lastTime = h.time;
    o.msg.snr = h.snr;
    ++o.msg.frames;
    if (o.msg.from.empty() && isCall(f.from)) o.msg.from = f.from;
    if (o.msg.to.empty() && !f.to.empty()) o.msg.to = f.to;
    if (o.msg.cmd.empty() && !f.cmd.empty()) o.msg.cmd = f.cmd;
    o.msg.text += text;
    if (last) {
        o.msg.complete = true;
        done.push_back(o.msg);
        open_.erase(okey);
    }
    // messages left open too long end unfinished
    for (std::map<long, Open>::iterator it = open_.begin(); it != open_.end();) {
        const double Pm = js8::submodeInfo(it->second.msg.submode).period;
        if (h.time - it->second.lastTime > 4 * Pm) {
            done.push_back(it->second.msg);
            open_.erase(it++);
        } else {
            ++it;
        }
    }
    for (std::size_t i = 0; i < done.size(); ++i) {
        Js8Message& msg = done[i];
        msg.text = trim(msg.text);
        // (the first frame's text starts with its sender, "K1ABC: ", as JS8Call shows it)
        if (!msg.from.empty() && msg.text.compare(0, msg.from.size() + 2, msg.from + ": ") == 0) msg.text = trim(msg.text.substr(msg.from.size() + 2));
        if (msg.text.empty()) continue;
        msg.toMe = mine(msg.to);
        messages_.push_back(msg);
        ++messagesTotal_;
        while (messages_.size() > kMaxMessages) messages_.pop_front();
        if (isCall(msg.from)) stations_[msg.from].lastText = msg.text;
        if (msg.frames > 1 || !msg.complete) {
            Js8Line l;
            l.text = "  \xE2\x87\x92 ";   // ⇒
            l.text += msg.from.empty() ? "?" : msg.from;
            if (!msg.to.empty()) l.text += " \xE2\x86\x92 " + msg.to;   // →
            l.text += ": " + msg.text;
            if (!msg.complete) l.text += " \xE2\x80\xA6";   // … (its last frame not heard)
            if (msg.toMe) l.text += "  \xE2\x98\x85";        // ★
            l.body = msg.text;
            l.time = msg.time;
            l.periodSeconds = js8::submodeInfo(msg.submode).period;
            l.offset = msg.offset;
            l.from = msg.from;
            l.cq = msg.to == "@ALLCALL" || msg.to == "@HB";
            l.toMe = msg.toMe;
            out_ += l.text;
            out_ += '\n';
            keepLine(l);
        }
    }
}

void Js8Decoder::publish() {
    std::shared_ptr<Js8View> v(new Js8View());
    v->now = anchorSet_ ? nowUtc() : 0;
    double newest = 0;
    for (std::map<std::string, Js8Station>::const_iterator it = stations_.begin(); it != stations_.end(); ++it)
        newest = std::max(newest, it->second.lastHeard);
    for (std::map<long, Js8Activity>::const_iterator it = activity_.begin(); it != activity_.end(); ++it)
        newest = std::max(newest, it->second.lastHeard);
    const double ref = std::max(v->now, newest);
    // forget what is too old
    for (std::map<std::string, Js8Station>::iterator it = stations_.begin(); it != stations_.end();)
        if (ref - it->second.lastHeard > maxAge_) stations_.erase(it++);
        else ++it;
    for (std::map<long, Js8Activity>::iterator it = activity_.begin(); it != activity_.end();)
        if (ref - it->second.lastHeard > kActivityAge) activity_.erase(it++);
        else ++it;
    for (std::map<long, Js8Activity>::const_iterator it = activity_.begin(); it != activity_.end(); ++it) v->activity.push_back(it->second);
    std::sort(v->activity.begin(), v->activity.end(), [](const Js8Activity& a, const Js8Activity& b) { return a.offset < b.offset; });
    for (std::map<std::string, Js8Station>::const_iterator it = stations_.begin(); it != stations_.end(); ++it) v->stations.push_back(it->second);
    std::sort(v->stations.begin(), v->stations.end(), [](const Js8Station& a, const Js8Station& b) {
        return a.lastHeard != b.lastHeard ? a.lastHeard > b.lastHeard : a.call < b.call;
    });
    v->messages.assign(messages_.begin(), messages_.end());
    v->recent.assign(recent_.begin(), recent_.end());
    v->frames = frames_;
    v->messagesTotal = messagesTotal_;
    view_ = v;
}

void Js8Decoder::takeText(std::string& out) {
    out.swap(out_);
    out_.clear();
}

Status Js8Decoder::status() const {
    Status s;
    s.mode = "JS8";
    s.locked = frames_ > 0 && lastNew_ > 0;
    s.signal = s.locked;
    s.snrDb = s.locked ? bestSnr_ : 0;
    s.quality = s.locked ? 1 : 0;
    s.characters = frames_;
    std::string info;
    char b[96];
    std::string modes;
    for (int m = 0; m < js8::kSubmodes; ++m)
        if (mask_ & (1u << m)) {
            if (!modes.empty()) modes += '+';
            modes += js8::submodeInfo(static_cast<js8::Submode>(m)).name;
        }
    info = modes.empty() ? std::string("no speed chosen") : modes;
    if (std::fabs(offset_) >= 0.05) {
        std::snprintf(b, sizeof b, " \xC2\xB7 clock corrected %c%.1f s", offset_ > 0 ? '+' : '-', std::fabs(offset_));
        info += b;
    }
    std::snprintf(b, sizeof b, " \xC2\xB7 %u frames \xC2\xB7 %u stations", frames_, static_cast<unsigned>(stations_.size()));
    info += b;
    if (lastMs_ > 0) {
        std::snprintf(b, sizeof b, " \xC2\xB7 %.0f ms", lastMs_);
        info += b;
    }
    s.info = info;
    return s;
}

}  // namespace dec
