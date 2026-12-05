// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dstar.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The D-STAR receiver (Dstar.h has the overview):
//
//    IQ (any rate)
//      -> NCO (the dial to 0 Hz) -> boxcar to ~240 kS/s
//      -> FIR 64 taps 12 kHz, every D2-th (~48 kS/s)
//      -> AFC: the carrier offset measured (lag-2 product) and turned out
//      -> FIR 95 taps 3 kHz (the channel)
//      -> one-bit differential detector
//      -> DC (mean / midpoint of the 1 / 0 levels), bit clock, soft bits
//      -> any time: frame sync -> a header candidate (660 soft bits ->
//                   descramble, deinterleave, Viterbi, CRC)
//         hunting:  data sync -> joined mid-stream
//         voice:    96-bit frames, sync every 21st, slow data blocks,
//                   end pattern
//
//  No allocation per sample (only per event: lines, headers).
// ============================================================================
#include "Dstar.h"

#include "Ax25.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dec {

namespace {

const double kPi = 3.14159265358979323846;
const double kBaud = 4800;
const int kT2 = 64;   // stage 2 taps
const int kT3 = 95;   // channel filter taps
const double kMaxOffsetHz = 3500;   // the AFC's range
const double kChannelHz = 3000;     // the channel filter's cut-off
const int kHeaderBits = 660;
const int kFrameBits = 96;
const int kRing = 1024;
const int kMaxCand = 4;
const int kFsErrorsHunt = 4;   // bit errors allowed in bit sync tail + frame sync (31 bits)
const std::size_t kMaxText = 64 * 1024;
const std::size_t kMaxHeard = 64;

const unsigned char kSyncBytes[3] = {0x55, 0x2D, 0x16};
const unsigned char kScramble[3] = {0x70, 0x4F, 0x93};
const unsigned char kEndBytes[6] = {0x55, 0x55, 0x55, 0x55, 0xC8, 0x7A};

int popcount64(unsigned long long x) {
    int c = 0;
    while (x) {
        x &= x - 1;
        ++c;
    }
    return c;
}

// Bytes sent least significant bit first, as a pattern register (the first
// bit sent in the highest position).
unsigned long long patternOf(const unsigned char* b, int n) {
    unsigned long long p = 0;
    for (int i = 0; i < n; ++i)
        for (int k = 0; k < 8; ++k) p = (p << 1) | ((b[i] >> k) & 1);
    return p;
}

// Bit sync tail (16 bits 1010...) + frame sync 111011001010000.
unsigned long long frameSyncPattern() {
    const char* s = "1010101010101010" "111011001010000";
    unsigned long long p = 0;
    for (const char* c = s; *c; ++c) p = (p << 1) | static_cast<unsigned>(*c - '0');
    return p;
}

// The scrambler's 660 bits (x^7 + x^4 + 1, all ones).
void scramblerBits(unsigned char* out, int n) {
    unsigned s = 0x7F;
    for (int i = 0; i < n; ++i) {
        const unsigned fb = ((s >> 6) ^ (s >> 3)) & 1;
        s = ((s << 1) | fb) & 0x7F;
        out[i] = static_cast<unsigned char>(fb);
    }
}

// The interleaver: the i-th bit on the air is the coded bit index[i].
void interleaveIndex(int* idx) {
    int k = 0;
    for (int i = 0; i < kHeaderBits; ++i) {
        idx[i] = k;
        k += 24;
        if (k >= 672)
            k -= 671;
        else if (k >= 660)
            k -= 647;
    }
}

std::string trimRight(const std::string& s) {
    std::size_t e = s.size();
    while (e > 0 && (s[e - 1] == ' ' || s[e - 1] == '\0')) --e;
    return s.substr(0, e);
}

std::string field(const unsigned char* p, int n) { return safeText(trimRight(std::string(reinterpret_cast<const char*>(p), n))); }

std::string fmt(const char* f, double a) {
    char b[64];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

std::string latLonText(double lat, double lon) {
    char b[80];
    std::snprintf(b, sizeof b, "%.4f\xC2\xB0%c %.4f\xC2\xB0%c", std::fabs(lat), lat >= 0 ? 'N' : 'S', std::fabs(lon),
                  lon >= 0 ? 'E' : 'W');
    return b;
}

bool isHex(char c) { return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'); }

// NMEA "ddmm.mmmm" + hemisphere -> degrees (false when malformed).
bool nmeaCoord(const std::string& v, const std::string& h, bool lat, double& out) {
    if (v.empty() || v.size() > 16 || h.size() != 1) return false;
    for (std::size_t i = 0; i < v.size(); ++i)
        if (!((v[i] >= '0' && v[i] <= '9') || v[i] == '.')) return false;
    const double x = std::atof(v.c_str());
    const double deg = std::floor(x / 100), min = x - deg * 100;
    if (min >= 60) return false;
    double d = deg + min / 60;
    if (d > (lat ? 90 : 180)) return false;
    const char c = h[0];
    if (lat ? (c != 'N' && c != 'S') : (c != 'E' && c != 'W')) return false;
    if (c == 'S' || c == 'W') d = -d;
    out = d;
    return true;
}

}  // namespace

unsigned dstarCrc(const unsigned char* p, std::size_t n) {
    unsigned crc = 0xFFFF;
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= p[i];
        for (int k = 0; k < 8; ++k) crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
    return ~crc & 0xFFFF;
}

std::string DstarHeader::flagText() const {
    std::string s;
    const unsigned f = flags[0];
    const char* bits[5] = {"data", "repeater", "interrupted", "control", "urgent"};
    for (int i = 0; i < 5; ++i)
        if (f & (0x80 >> i)) s += std::string(s.empty() ? "" : ", ") + bits[i];
    const char* low[8] = {"", "relay unavailable", "no response", "ack", "resend", "unused", "auto reply", "repeater control"};
    if (f & 7) s += std::string(s.empty() ? "" : ", ") + low[f & 7];
    return s;
}

// ---------------------------------------------------------------------------
// The receiver
// ---------------------------------------------------------------------------
struct DstarDecoder::Impl {
    explicit Impl(DstarDecoder* o) : owner(o), homeSet(false), homeLat(0), homeLon(0) {
        scramblerBits(scr, kHeaderBits);
        interleaveIndex(ilv);
        fsPat = frameSyncPattern();
        syncPat = patternOf(kSyncBytes, 3);
        endPat = patternOf(kEndBytes, 6);
        resetAll();
    }

    DstarDecoder* owner;
    bool homeSet;
    double homeLat, homeLon;

    // tables
    unsigned char scr[kHeaderBits];
    int ilv[kHeaderBits];
    unsigned long long fsPat, syncPat, endPat;

    // front end
    double rate, off;
    bool inView;
    int D1, D2, L;
    double dcRate;
    double fs2;
    double cw, sw, mr, mi, ar, ai;
    int k1;
    double h2[kT2], h3[kT3];
    double z2r[2 * kT2], z2i[2 * kT2];
    int z2k, k2;
    double z3r[2 * kT3], z3i[2 * kT3];
    int z3k;
    double dr[32], di[32];   // delay line for the differential detector
    int dk;
    double wr[4], wi[4];   // the last wide-band samples (the AFC)
    int wk;
    double accR, accI, afcW, nco;
    int rotN;
    double pwr;      // the channel's power (~20 ms)
    double noiseP;   // ... when it carried only noise (0 = not yet)
    // bit clock and levels
    double ph, step, prevV, m1, m0, dc, amp;
    double dcHist[32];   // the DC at each of the last bits
    int lastSign;
    // eye statistics (SNR estimate)
    double eAbs, eSq;
    // bits
    unsigned long long sr;
    long long bitCount;
    double streamT;

    // receiver state
    enum Mode { Hunt, Voice } mode;
    bool inv;
    struct Cand {
        long long start;   // the frame sync's last bit
        bool inv;
    };
    Cand cand[kMaxCand];   // headers being collected
    int nCand;
    float ring[kRing];   // the last bits' soft values (as sliced)
    int fb, fi;
    unsigned char fbits[kFrameBits];
    int missed;
    int noiseFrames;   // frames in a row that look like noise
    int endHold;
    unsigned char vdec[330][4];   // Viterbi decisions

    // the transmission
    struct Tx {
        bool active, confirmed, haveHeader;
        DstarHeader hdr;
        long long startBit, lastSyncBit;
        unsigned frames;
        long syncErr, syncBits, hdrErr, hdrBits;
        std::string msg[4];
        unsigned msgMask;
        std::string lastMsg;
        std::string gps;
        bool gpsSync;   // gps holds a line from its start
        std::vector<unsigned char> hdrBuf;
        unsigned char block[6];
        std::vector<std::string> printed;
        std::string pending;
        std::string rawLine;
        int heard;   // index in heard list, -1
        bool hasPos;
        double lat, lon;
    } tx;

    // results
    std::vector<DstarHeader> headers;
    std::vector<DstarHeard> heardList;
    unsigned nOk, nBad, nTx;
    std::string lastMy, lastMessage;
    double lastBer;

    void resetAll() {
        rate = 0;
        off = 0;
        inView = true;
        streamT = 0;
        bitCount = 0;
        headers.clear();
        heardList.clear();
        nOk = nBad = nTx = 0;
        lastMy.clear();
        lastMessage.clear();
        lastBer = 0;
        clearTx();
        mode = Hunt;
        inv = false;
        nCand = fb = fi = missed = noiseFrames = endHold = 0;
        eAbs = 1;
        eSq = 2;
    }

    void setup(double r) {
        rate = r;
        D1 = std::max(1, static_cast<int>(std::floor(r / 240000 + 0.5)));
        const double fs1 = r / D1;
        D2 = std::max(1, static_cast<int>(std::floor(fs1 / 48000 + 0.5)));
        fs2 = fs1 / D2;
        L = std::max(2, std::min(31, static_cast<int>(std::floor(fs2 / kBaud + 0.5))));
        design(h2, kT2, std::min(12000.0, 0.4 * fs1) / fs1);
        design(h3, kT3, std::min(kChannelHz, 0.4 * fs2) / fs2);
        std::memset(z2r, 0, sizeof z2r);
        std::memset(z2i, 0, sizeof z2i);
        std::memset(z3r, 0, sizeof z3r);
        std::memset(z3i, 0, sizeof z3i);
        std::memset(dr, 0, sizeof dr);
        std::memset(di, 0, sizeof di);
        z2k = k2 = z3k = dk = 0;
        mr = 1;
        mi = 0;
        ar = ai = 0;
        k1 = 0;
        accR = accI = 0;
        afcW = nco = 0;
        rotN = 0;
        std::memset(wr, 0, sizeof wr);
        std::memset(wi, 0, sizeof wi);
        wk = 0;
        pwr = 0;
        noiseP = 0;
        ph = 0;
        step = kBaud / fs2;
        dcRate = 1 / (8 * fs2 / kBaud);   // (8 bits)
        prevV = 0;
        m1 = 1.2;
        m0 = -1.2;
        dc = 0;
        amp = 1.2;
        for (int i = 0; i < 32; ++i) dcHist[i] = 0;
        for (int i = 0; i < kRing; ++i) ring[i] = 2;   // (noise-like until bits arrive)
        lastSign = 0;
        eAbs = 1;
        eSq = 2;
        sr = 0;
        setOffset(off);
        endTx(false);
        mode = Hunt;
        nCand = 0;
    }

    void setOffset(double o) {
        off = o;
        const double w = -2 * kPi * o / rate;
        cw = std::cos(w);
        sw = std::sin(w);
    }

    static void design(double* h, int n, double fc) {
        double sum = 0;
        for (int i = 0; i < n; ++i) {
            const double x = i - (n - 1) / 2.0, w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
            h[i] = (x == 0 ? 2 * fc : std::sin(2 * kPi * fc * x) / (kPi * x)) * w;
            sum += h[i];
        }
        for (int i = 0; i < n; ++i) h[i] /= sum;
    }

    void processIq(const std::complex<float>* iq, std::size_t n, double r, double centerHz, double dialHz) {
        if (!iq || !n || !(r >= 40000 && r <= 1e9)) return;
        if (!(std::fabs(centerHz) < 1e12) || !(std::fabs(dialHz) < 1e12)) return;
        const double o = dialHz - centerHz;
        if (r != rate) {
            off = o;
            setup(r);
        } else if (o != off) {   // (a retune: a new channel)
            setup(r);
            setOffset(o);
        }
        inView = std::fabs(o) < r * 0.48;
        if (!inView) {
            streamT += n / r;
            return;
        }
        double xr = mr, xi = mi, sr_ = ar, si_ = ai;
        int k = k1;
        const int d1 = D1;
        const double c = cw, s = sw;
        for (std::size_t j = 0; j < n; ++j) {
            double x = iq[j].real(), y = iq[j].imag();
            if (!(std::fabs(x) <= 1e30)) x = 0;
            if (!(std::fabs(y) <= 1e30)) y = 0;
            sr_ += x * xr - y * xi;
            si_ += x * xi + y * xr;
            const double t = xr * c - xi * s;
            xi = xr * s + xi * c;
            xr = t;
            if (++k == d1) {
                k = 0;
                stage2(sr_ / d1, si_ / d1);
                sr_ = si_ = 0;
                const double g = 1.5 - 0.5 * (xr * xr + xi * xi);
                xr *= g;
                xi *= g;
            }
        }
        mr = xr;
        mi = xi;
        ar = sr_;
        ai = si_;
        k1 = k;
        streamT += n / r;
    }

    void stage2(double r, double i) {
        if (D2 == 1) {
            afc(r, i);
            return;
        }
        z2r[z2k] = z2r[z2k + kT2] = r;
        z2i[z2k] = z2i[z2k + kT2] = i;
        if (++z2k == kT2) z2k = 0;
        if (++k2 < D2) return;
        k2 = 0;
        double yr = 0, yi = 0;
        const double* pr = z2r + z2k;
        const double* pi = z2i + z2k;
        for (int j = 0; j < kT2; ++j) {
            yr += h2[j] * pr[j];
            yi += h2[j] * pi[j];
        }
        afc(yr, yi);
    }

    // At fs2, before the channel filter: the carrier offset measured and
    // turned out.  The offset is the angle of the mean product of each
    // sample with the one two before (half of it): weighted by power, and
    // free of the noise's own correlation (the wide filter's noise is
    // nearly uncorrelated two samples apart, so it does not pull the
    // estimate towards 0 Hz as the one-sample product would).
    void afc(double r, double i) {
        const int p2 = (wk + 2) & 3;   // (two samples back)
        const double pr = r * wr[p2] + i * wi[p2], pq = i * wr[p2] - r * wi[p2];
        wr[wk] = r;
        wi[wk] = i;
        wk = (wk + 1) & 3;
        const double a = mode == Voice ? 1.0 / 8000 : nCand ? 1.0 / 2000 : 1.0 / 400;
        accR += (pr - accR) * a;
        accI += (pq - accI) * a;
        if (!(std::fabs(accR) <= 1e300) || !(std::fabs(accI) <= 1e300)) accR = accI = 0;
        if (++rotN >= 16) {
            rotN = 0;
            double w = 0.5 * std::atan2(accI, accR);
            const double lim = 2 * kPi * kMaxOffsetHz / fs2;
            w = std::max(-lim, std::min(lim, w));
            afcW = w;
        }
        nco -= afcW;
        if (nco > kPi) nco -= 2 * kPi;
        if (nco < -kPi) nco += 2 * kPi;
        const double c = std::cos(nco), s = std::sin(nco);
        stage3(r * c - i * s, r * s + i * c);
    }

    void stage3(double r, double i) {
        z3r[z3k] = z3r[z3k + kT3] = r;
        z3i[z3k] = z3i[z3k + kT3] = i;
        if (++z3k == kT3) z3k = 0;
        double yr = 0, yi = 0;
        const double* pr = z3r + z3k;
        const double* pi = z3i + z3k;
        for (int j = 0; j < kT3; ++j) {
            yr += h3[j] * pr[j];
            yi += h3[j] * pi[j];
        }
        sample(yr, yi);
    }

    // One channel sample at fs2.
    void sample(double zr, double zi) {
        const int prevL = (dk + 32 - L) & 31;
        pwr += (zr * zr + zi * zi - pwr) * 0.001;
        if (!(pwr <= 1e300)) pwr = 0;
        // one-bit differential detector
        const double qr = zr * dr[prevL] + zi * di[prevL], qi = zi * dr[prevL] - zr * di[prevL];
        const double d = std::atan2(qi, qr);
        dr[dk] = zr;
        di[dk] = zi;
        dk = (dk + 1) & 31;

        if (!tracking()) dc += (d - dc) * dcRate;
        const double v = d - dc;
        const int sg = v > 0 ? 1 : -1;
        if (sg != lastSign && lastSign != 0) {
            const double f = std::fabs(v) / (std::fabs(v) + std::fabs(prevV) + 1e-30);   // samples since it
            double e = ph + step * (1 - f) - 0.5;
            e -= std::floor(e + 0.5);
            ph -= (mode == Voice ? 0.02 : nCand ? 0.04 : 0.12) * e;
        }
        lastSign = sg;
        ph += step;
        if (ph >= 1) {
            ph -= 1;
            const double o = ph / step;
            const double mid = v - o * (v - prevV);
            slice(mid + dc);
        }
        prevV = v;
    }

    // A bit at mid-bit: x is the detector's value (before DC).  Hunting,
    // the DC is the detector's plain mean (sample()); in a transmission,
    // the midpoint of the 1 and 0 levels (data need not be balanced).
    void slice(double x) {
        const double v = x - dc;
        if (!tracking()) {
            amp += (std::fabs(v) - amp) * 0.05;
            m1 = dc + amp;
            m0 = dc - amp;
        } else {
            if (v > 0)
                m1 += (x - m1) * 0.01;
            else
                m0 += (x - m0) * 0.01;
            if (m1 - m0 < 0.4) {   // (levels collapsed: start again)
                const double c = 0.5 * (m1 + m0);
                m1 = c + 0.6;
                m0 = c - 0.6;
            }
            dc = std::max(-2.5, std::min(2.5, 0.5 * (m1 + m0)));
        }
        eAbs += (std::fabs(v) - eAbs) * 0.002;
        eSq += (v * v - eSq) * 0.002;
        onBit(v);
    }

    int errs(unsigned long long pat, int n, bool inverted) const {
        const unsigned long long mask = n >= 64 ? ~0ULL : ((1ULL << n) - 1);
        return popcount64(((inverted ? ~sr : sr) ^ pat) & mask);
    }

    // The levels followed by decision (not the plain mean): in a
    // transmission, or while a header is collected.  (The carrier and the
    // bit clock are held only in a transmission: a false frame sync in
    // noise must not slow the acquisition of a real one.)
    bool tracking() const { return mode == Voice || nCand > 0; }

    // The mean |soft value| of the last n bits.  (A GMSK signal's are
    // about 0.8-1.2 rad, noise's, uniform in ±pi, about pi/2: a pattern
    // matched by chance in noise is mostly told apart by it.)
    double meanAbs(int n) const {
        double m = 0;
        for (int i = 0; i < n; ++i) m += std::fabs(ring[(bitCount - i) & (kRing - 1)]);
        return m / n;
    }

    void onBit(double v) {
        ++bitCount;
        dcHist[bitCount & 31] = dc;
        ring[bitCount & (kRing - 1)] = static_cast<float>(std::max(-4.0, std::min(4.0, v)));
        sr = (sr << 1) | (v > 0 ? 1u : 0u);
        if (endHold > 0) --endHold;
        if (mode == Hunt && nCand == 0 && (bitCount & 7) == 0 && meanAbs(48) > 1.45)   // (noise only)
            noiseP = noiseP > 0 ? noiseP + (std::min(pwr, 2 * noiseP) - noiseP) * 0.05 : pwr;   // (a rise clipped)
        // A frame sync: a header follows.  (The frame sync's 15 bits within
        // 2 errors, and with the bit sync's last 16 within 4 (2 in a
        // transmission): the bit sync alone is 5 away.)  The header is
        // collected while hunting goes on (a false frame sync in noise
        // must not hide the real one); the DC is taken from within the bit
        // sync (the hunting mean has been pulled by the frame sync's
        // uneven bits).
        {
            const int e = errs(fsPat, 31, false), ef = errs(fsPat, 15, false);
            const int lim = mode == Hunt ? kFsErrorsHunt : 2;
            const bool straight = e <= lim && ef <= 2, inverted = 31 - e <= lim && 15 - ef <= 2;
            if ((straight || inverted) && nCand < kMaxCand && meanAbs(31) < 1.45) {
                if (mode == Hunt) {
                    dc = dcHist[(bitCount - 20) & 31];
                    m1 = dc + 1.2;
                    m0 = dc - 1.2;
                }
                cand[nCand].start = bitCount;
                cand[nCand].inv = !straight;
                ++nCand;
            }
        }
        // Headers complete?
        for (int k = 0; k < nCand; ++k) {
            if (bitCount - cand[k].start < kHeaderBits) continue;
            const Cand c = cand[k];
            for (int j = k; j + 1 < nCand; ++j) cand[j] = cand[j + 1];
            --nCand;
            --k;
            unsigned char h[41];
            int e = 0;
            const int r = decodeHeader(c, h, e);
            if (r == 0) continue;   // (nothing like a header: a false frame sync)
            if (mode == Voice) endTx(false);
            nCand = 0;
            inv = c.inv;
            startTx(false);
            tx.startBit = c.start - 15;
            mode = Voice;
            fb = 0;
            fi = 0;
            missed = noiseFrames = 0;
            if (r == 2) {
                tx.hdrErr += e;
                tx.hdrBits += kHeaderBits;
                gotHeader(h, false);
            }
            return;
        }
        const unsigned b = (v > 0 ? 1u : 0u) ^ (inv ? 1u : 0u);
        if (mode == Hunt) {
            if (endHold > 0) return;
            const int e = errs(syncPat, 24, false);
            if (e <= 1 || 24 - e <= 1) {   // a sync frame's data: mid-stream entry
                inv = e > 1;
                startTx(true);
                mode = Voice;
                fb = 0;
                missed = noiseFrames = 0;
                ++tx.frames;
                tx.syncBits += 24;
                tx.syncErr += std::min(e, 24 - e);
                tx.lastSyncBit = bitCount;
                fi = 1;
            }
            return;
        }
        // Voice
        fbits[fb] = static_cast<unsigned char>(b);
        // the end pattern
        if (errs(endPat, 48, inv) <= 3) {
            endTx(true);
            mode = Hunt;
            endHold = 200;
            return;
        }
        const int se = errs(syncPat, 24, inv);
        if (fb == kFrameBits - 1) {
            frame(se);
            fb = 0;
            fi = (fi + 1) % 21;
        } else {
            ++fb;
            if (se <= 1 && missed > 0) {   // (a slip: realign on the sync)
                fbits[kFrameBits - 1] = static_cast<unsigned char>(b);
                fi = 0;
                frame(se);
                fb = 0;
                fi = 1;
            }
        }
        if (mode == Voice && (missed >= 3 || noiseFrames >= 3)) {
            endTx(false);
            mode = Hunt;
        }
    }

    // A whole voice frame (fbits; the data's last bit just arrived).
    void frame(int syncErrors) {
        ++tx.frames;
        // (the carrier gone: noise's soft values are larger, see meanAbs)
        noiseFrames = meanAbs(kFrameBits) > 1.4 ? noiseFrames + 1 : 0;
        if (fi == 0) {
            if (syncErrors <= 4) {
                missed = 0;
                tx.syncErr += syncErrors;
                tx.syncBits += 24;
                tx.lastSyncBit = bitCount;
                if (!tx.confirmed) confirm();
            } else {
                ++missed;
            }
            if (owner->raw_ && !tx.rawLine.empty()) {
                emit("  slow data:" + tx.rawLine + "\n");
                tx.rawLine.clear();
            }
            return;
        }
        unsigned char d[3];
        for (int i = 0; i < 3; ++i) {
            unsigned x = 0;
            for (int k = 0; k < 8; ++k) x |= static_cast<unsigned>(fbits[72 + i * 8 + k]) << k;
            d[i] = static_cast<unsigned char>(x ^ kScramble[i]);
        }
        const int half = (fi - 1) & 1;
        std::memcpy(tx.block + half * 3, d, 3);
        if (half == 1) slowBlock(tx.block);
    }

    // ---- the transmission ----
    void clearTx() {
        tx.active = tx.confirmed = tx.haveHeader = false;
        tx.hdr = DstarHeader();
        tx.startBit = tx.lastSyncBit = 0;
        tx.frames = 0;
        tx.syncErr = tx.syncBits = tx.hdrErr = tx.hdrBits = 0;
        for (int i = 0; i < 4; ++i) tx.msg[i].clear();
        tx.msgMask = 0;
        tx.lastMsg.clear();
        tx.gps.clear();
        tx.gpsSync = false;
        tx.hdrBuf.clear();
        tx.printed.clear();
        tx.pending.clear();
        tx.rawLine.clear();
        tx.heard = -1;
        tx.hasPos = false;
        tx.lat = tx.lon = 0;
    }

    void startTx(bool midStream) {
        clearTx();
        tx.active = true;
        tx.startBit = bitCount - (midStream ? kFrameBits : 0);
        tx.gpsSync = !midStream;
    }

    void confirm() {
        tx.confirmed = true;
        owner->text_ += tx.pending;
        tx.pending.clear();
        bound();
    }

    void endTx(bool endPattern) {
        if (tx.active && tx.confirmed) {
            const long long last = endPattern ? bitCount : tx.lastSyncBit;
            const double secs = std::max(0.0, (last - tx.startBit) / kBaud);
            const double bits = static_cast<double>(tx.syncBits + tx.hdrBits);
            const double ber = bits > 0 ? (tx.syncErr + tx.hdrErr) / bits : 0;
            lastBer = ber;
            char b[160];
            std::snprintf(b, sizeof b, "  end%s \xC2\xB7 %.1f s \xC2\xB7 %u frames \xC2\xB7 BER est %.1f%%\n",
                          endPattern ? "" : " (signal lost)", secs, tx.frames, 100 * ber);
            if (owner->raw_ && !tx.rawLine.empty()) emit("  slow data:" + tx.rawLine + "\n");
            emit(b);
            ++nTx;
        }
        clearTx();
    }

    void emit(const std::string& s) {
        if (tx.confirmed) {
            owner->text_ += s;
            bound();
        } else if (tx.pending.size() < 8192) {
            tx.pending += s;
        }
    }

    void bound() {
        std::string& t = owner->text_;
        if (t.size() > kMaxText) {
            std::size_t cut = t.size() - kMaxText / 2;
            const std::size_t nl = t.find('\n', cut);
            cut = nl == std::string::npos ? cut : nl + 1;
            t.erase(0, cut);
        }
    }

    bool printedOnce(const std::string& s) {
        if (std::find(tx.printed.begin(), tx.printed.end(), s) != tx.printed.end()) return false;
        if (tx.printed.size() >= 64) tx.printed.erase(tx.printed.begin());
        tx.printed.push_back(s);
        return true;
    }

    // ---- the header ----
    // The header after a frame sync: 0 when the bits look like noise (no
    // header at all), 1 a header whose CRC is wrong (counted), 2 a header
    // (h, e = bit errors corrected).
    int decodeHeader(const Cand& cd, unsigned char* h, int& e) {
        float in[kHeaderBits], c[kHeaderBits];
        for (int i = 0; i < kHeaderBits; ++i) {
            const float x = ring[(cd.start + 1 + i) & (kRing - 1)];
            const float y = cd.inv ? -x : x;
            in[i] = scr[i] ? -y : y;
        }
        for (int i = 0; i < kHeaderBits; ++i) c[ilv[i]] = in[i];
        unsigned char bits[330];
        viterbi(c, bits);
        for (int i = 0; i < 41; ++i) {
            unsigned x = 0;
            for (int k = 0; k < 8; ++k) x |= static_cast<unsigned>(bits[i * 8 + k]) << k;
            h[i] = static_cast<unsigned char>(x);
        }
        // bit errors: the decoded bits encoded again, against the hard bits
        int s1 = 0, s2 = 0;
        e = 0;
        for (int i = 0; i < 330; ++i) {
            const int b = bits[i];
            const int o0 = b ^ s1 ^ s2, o1 = b ^ s2;
            e += (o0 != (c[2 * i] > 0 ? 1 : 0)) + (o1 != (c[2 * i + 1] > 0 ? 1 : 0));
            s2 = s1;
            s1 = b;
        }
        const unsigned crc = dstarCrc(h, 39);
        if (crc != (h[39] | (static_cast<unsigned>(h[40]) << 8))) {
            // (noise decodes with some 30-40% of the bits "wrong"; a real
            //  header that failed, with far fewer: only that counts)
            if (e > kHeaderBits / 10) return 0;
            ++nBad;
            return 1;
        }
        return 2;
    }

    void viterbi(const float* c, unsigned char* out) {
        double pm[4] = {0, -1e9, -1e9, -1e9};
        for (int t = 0; t < 330; ++t) {
            const double r0 = c[2 * t], r1 = c[2 * t + 1];
            double nm[4];
            for (int ns = 0; ns < 4; ++ns) {
                const int b = ns >> 1, b1 = ns & 1;
                double best = -1e300;
                int bc = 0;
                for (int b2 = 0; b2 < 2; ++b2) {
                    const int s = (b1 << 1) | b2;
                    const int o0 = b ^ b1 ^ b2, o1 = b ^ b2;
                    const double m = pm[s] + (o0 ? r0 : -r0) + (o1 ? r1 : -r1);
                    if (m > best) {
                        best = m;
                        bc = b2;
                    }
                }
                nm[ns] = best;
                vdec[t][ns] = static_cast<unsigned char>(bc);
            }
            for (int s = 0; s < 4; ++s) pm[s] = nm[s];
        }
        int s = 0;   // (two tail zeros: ends in state 0)
        for (int t = 329; t >= 0; --t) {
            out[t] = static_cast<unsigned char>(s >> 1);
            s = ((s & 1) << 1) | vdec[t][s];
        }
    }

    void gotHeader(const unsigned char* h, bool fromSlow) {
        DstarHeader d;
        d.flags[0] = h[0];
        d.flags[1] = h[1];
        d.flags[2] = h[2];
        d.rpt2 = field(h + 3, 8);
        d.rpt1 = field(h + 11, 8);
        d.ur = field(h + 19, 8);
        d.my = field(h + 27, 8);
        d.suffix = field(h + 35, 4);
        d.time = streamT;
        d.fromSlowData = fromSlow;
        ++nOk;
        if (headers.size() < 256) headers.push_back(d);
        tx.haveHeader = true;
        tx.hdr = d;
        if (!fromSlow) tx.confirmed = true;   // (CRC right)
        char fl[32];
        std::snprintf(fl, sizeof fl, "%02X %02X %02X", d.flags[0], d.flags[1], d.flags[2]);
        std::string line = "D-STAR MY " + d.my;
        if (!d.suffix.empty()) line += " /" + d.suffix;
        line += " \xE2\x86\x92 UR " + d.ur;
        if (!d.rpt1.empty() || !d.rpt2.empty()) line += " via RPT1 " + d.rpt1 + " RPT2 " + d.rpt2;
        line += " \xC2\xB7 flags " + std::string(fl);
        const std::string ft = d.flagText();
        if (!ft.empty()) line += " (" + ft + ")";
        if (fromSlow) line += " (from slow data)";
        emit(line + "\n");
        lastMy = d.my + (d.suffix.empty() ? "" : " /" + d.suffix);
        heardUpdate();
    }

    void heardUpdate() {
        if (!tx.haveHeader) return;
        const std::string& my = tx.hdr.my;
        if (my.empty()) return;
        std::size_t i = 0;
        while (i < heardList.size() && heardList[i].my != my) ++i;
        if (i == heardList.size()) {
            if (heardList.size() >= kMaxHeard) {
                std::size_t old = 0;
                for (std::size_t j = 1; j < heardList.size(); ++j)
                    if (heardList[j].lastSeen < heardList[old].lastSeen) old = j;
                heardList.erase(heardList.begin() + old);
            }
            DstarHeard h;
            h.my = my;
            h.firstSeen = streamT;
            heardList.push_back(h);
            i = heardList.size() - 1;
        }
        DstarHeard& h = heardList[i];
        h.suffix = tx.hdr.suffix;
        h.ur = tx.hdr.ur;
        h.rpt1 = tx.hdr.rpt1;
        h.rpt2 = tx.hdr.rpt2;
        h.lastSeen = streamT;
        if (tx.heard < 0) ++h.transmissions;
        tx.heard = 1;
        if (!tx.lastMsg.empty()) h.message = tx.lastMsg;
        if (tx.hasPos) {
            h.lat = tx.lat;
            h.lon = tx.lon;
            h.hasPos = true;
        }
    }

    // ---- slow data ----
    void slowBlock(const unsigned char* b) {
        if (owner->raw_ && tx.rawLine.size() < 400) {
            char x[8];
            if (!tx.rawLine.empty()) tx.rawLine += " \xC2\xB7";
            for (int i = 0; i < 6; ++i) {
                std::snprintf(x, sizeof x, " %02X", b[i]);
                tx.rawLine += x;
            }
        }
        const int type = b[0] >> 4, n = b[0] & 0x0F;
        if (type != 5) tx.hdrBuf.clear();
        if (type == 4) {
            if (n > 3) return;
            tx.msg[n].assign(reinterpret_cast<const char*>(b + 1), 5);
            tx.msgMask |= 1u << n;
            if (tx.msgMask == 15) {
                const std::string m = safeText(trimRight(tx.msg[0] + tx.msg[1] + tx.msg[2] + tx.msg[3]));
                tx.msgMask = 0;
                if (!m.empty() && m != tx.lastMsg) {
                    tx.lastMsg = m;
                    lastMessage = m;
                    emit("  message: " + m + "\n");
                    heardUpdate();
                }
            }
        } else if (type == 3) {
            const int k = std::min(n, 5);
            for (int i = 0; i < k; ++i) gpsByte(b[1 + i]);
        } else if (type == 5) {
            const int k = std::min(n, 5);
            for (int i = 0; i < k; ++i) tx.hdrBuf.push_back(b[1 + i]);
            if (tx.hdrBuf.size() >= 41 || k < 5) {
                if (tx.hdrBuf.size() >= 41) {
                    const unsigned char* h = &tx.hdrBuf[tx.hdrBuf.size() - 41];
                    if (dstarCrc(h, 39) == (h[39] | (static_cast<unsigned>(h[40]) << 8)) && !tx.haveHeader) {
                        gotHeader(h, true);
                    }
                }
                tx.hdrBuf.clear();
            }
        }
    }

    void gpsByte(unsigned char c) {
        if (c == '\r' || c == '\n') {
            if (!tx.gps.empty() && tx.gpsSync) gpsLine(tx.gps);   // (joined mid-line: the rest dropped)
            tx.gpsSync = true;
            tx.gps.clear();
            return;
        }
        if (tx.gps.size() >= 300) tx.gps.clear();   // (no line end: drop)
        tx.gps += static_cast<char>(c);
    }

    void gpsLine(const std::string& line) {
        if (line.compare(0, 5, "$$CRC") == 0) {
            dprs(line);
        } else if (line[0] == '$') {
            nmea(line);
        } else {
            const std::string t = safeText(trimRight(line));
            if (!t.empty() && printedOnce("t" + t)) emit("  GPS text: " + t + "\n");
        }
    }

    void setPos(double lat, double lon) {
        tx.hasPos = true;
        tx.lat = lat;
        tx.lon = lon;
        heardUpdate();
    }

    std::string distText(double lat, double lon) const {
        if (!homeSet) return "";
        double km = 0, deg = 0;
        aprsDistance(homeLat, homeLon, lat, lon, km, deg);
        char b[80];
        std::snprintf(b, sizeof b, " \xC2\xB7 %.0f km, bearing %.0f\xC2\xB0", km, deg);
        return b;
    }

    void nmea(const std::string& line) {
        const std::size_t star = line.find('*');
        if (star == std::string::npos || star + 3 > line.size()) return;
        unsigned c = 0;
        for (std::size_t i = 1; i < star; ++i) c ^= static_cast<unsigned char>(line[i]);
        if (!isHex(line[star + 1]) || !isHex(line[star + 2])) return;
        if (std::strtoul(line.substr(star + 1, 2).c_str(), 0, 16) != c) return;
        std::vector<std::string> f;
        std::string cur;
        for (std::size_t i = 1; i < star && f.size() < 32; ++i) {
            if (line[i] == ',') {
                f.push_back(cur);
                cur.clear();
            } else {
                cur += line[i];
            }
        }
        f.push_back(cur);
        if (f[0].size() != 5) return;
        const std::string s = f[0].substr(2);
        double lat = 0, lon = 0;
        std::string extra;
        if (s == "RMC" && f.size() >= 9) {
            if (f[2] != "A") return;
            if (!nmeaCoord(f[3], f[4], true, lat) || !nmeaCoord(f[5], f[6], false, lon)) return;
            if (!f[7].empty()) {
                const double kmh = std::atof(f[7].c_str()) * 1.852;
                if (kmh >= 0 && kmh < 3000) {
                    extra = " \xC2\xB7 " + fmt("%.0f", kmh) + " km/h";
                    if (!f[8].empty()) {
                        const double cg = std::atof(f[8].c_str());
                        if (cg >= 0 && cg <= 360) extra += ", course " + fmt("%.0f", cg) + "\xC2\xB0";
                    }
                }
            }
        } else if (s == "GGA" && f.size() >= 10) {
            if (f[6].empty() || f[6] == "0") return;
            if (!nmeaCoord(f[2], f[3], true, lat) || !nmeaCoord(f[4], f[5], false, lon)) return;
            if (!f[9].empty()) {
                const double alt = std::atof(f[9].c_str());
                if (alt > -1000 && alt < 100000) extra = " \xC2\xB7 " + fmt("%.0f", alt) + " m up";
            }
        } else {
            return;
        }
        const std::string p = latLonText(lat, lon) + extra;
        setPos(lat, lon);
        if (printedOnce("p" + p)) emit("  position: " + p + distText(lat, lon) + "\n");
    }

    void dprs(const std::string& line) {
        if (line.size() < 12 || line[9] != ',') return;
        for (int i = 5; i < 9; ++i)
            if (!isHex(line[i])) return;
        const unsigned want = static_cast<unsigned>(std::strtoul(line.substr(5, 4).c_str(), 0, 16));
        std::string rest = line.substr(10);
        const std::string withCr = rest + "\r";
        const bool ok = dstarCrc(reinterpret_cast<const unsigned char*>(rest.data()), rest.size()) == want ||
                        dstarCrc(reinterpret_cast<const unsigned char*>(withCr.data()), withCr.size()) == want;
        const std::string tnc2 = safeText(rest);
        if (!printedOnce("d" + tnc2)) return;
        emit("  D-PRS: " + tnc2 + (ok ? "" : " (crc bad)") + "\n");
        const std::size_t gt = rest.find('>'), colon = rest.find(':');
        if (gt == std::string::npos || colon == std::string::npos || gt > colon || gt == 0 || gt > 9) return;
        const std::string src = rest.substr(0, gt);
        std::size_t de = rest.find(',', gt);
        if (de == std::string::npos || de > colon) de = colon;
        const std::string dst = rest.substr(gt + 1, de - gt - 1);
        AprsReport r;
        aprsParse(src, dst, rest.substr(colon + 1), r);
        if (r.kind == AprsKind::None) return;
        if (aprsHas(r.lat) && aprsHas(r.lon)) {
            if (homeSet) aprsDistance(homeLat, homeLon, r.lat, r.lon, r.distanceKm, r.bearingDeg);
            if (ok) setPos(r.lat, r.lon);
        }
        emit("  APRS " + safeText(aprsWhat(r)) + ": " + safeText(aprsDescribe(r)) + "\n");
    }
};

// ---------------------------------------------------------------------------
DstarDecoder::DstarDecoder() : raw_(false), impl_(new Impl(this)) {}
DstarDecoder::~DstarDecoder() { delete impl_; }

void DstarDecoder::reset() {
    text_.clear();
    impl_->resetAll();
}

void DstarDecoder::process(const float* audio, std::size_t n, double rate) {
    (void)audio;
    (void)n;
    (void)rate;
}

void DstarDecoder::takeText(std::string& out) {
    out += text_;
    text_.clear();
}

void DstarDecoder::takeHeaders(std::vector<DstarHeader>& out) {
    out.insert(out.end(), impl_->headers.begin(), impl_->headers.end());
    impl_->headers.clear();
}

std::vector<DstarHeard> DstarDecoder::heard() const {
    std::vector<DstarHeard> v = impl_->heardList;
    for (std::size_t i = 1; i < v.size(); ++i)
        for (std::size_t j = i; j > 0 && v[j].lastSeen > v[j - 1].lastSeen; --j) std::swap(v[j], v[j - 1]);
    return v;
}

unsigned DstarDecoder::headersOk() const { return impl_->nOk; }
unsigned DstarDecoder::headersBad() const { return impl_->nBad; }
unsigned DstarDecoder::transmissions() const { return impl_->nTx; }

Status DstarDecoder::status() const {
    const Impl& m = *impl_;
    Status s;
    s.mode = "D-STAR DV";
    s.baud = kBaud;
    s.inverted = m.inv;
    s.locked = m.mode != Impl::Hunt && m.tx.confirmed;
    s.signal = s.locked || m.nCand > 0;
    if (s.locked) {
        // The channel's power against the noise's (the channel filter's
        // noise bandwidth is about 6 kHz), else (no noise heard yet) the
        // eye: mean² / variance of the soft values, saturating near 13 dB.
        const double var = m.eSq - m.eAbs * m.eAbs;
        if (m.noiseP > 0 && m.pwr > m.noiseP)
            s.snrDb = 10 * std::log10((m.pwr - m.noiseP) / m.noiseP);
        else if (var > 1e-12)
            s.snrDb = 10 * std::log10(m.eAbs * m.eAbs / var);
        const double bits = static_cast<double>(m.tx.syncBits + m.tx.hdrBits);
        const double ber = bits > 0 ? (m.tx.syncErr + m.tx.hdrErr) / bits : 0;
        s.quality = std::max(0.0, std::min(1.0, 1 - 10 * ber));
    }
    s.characters = static_cast<unsigned>(m.nOk);
    std::string info;
    if (!m.inView) {
        info = "dial out of view";
    } else if (s.locked) {
        info = m.tx.haveHeader ? "MY " + m.lastMy : "in a transmission";
    } else {
        info = "searching";
        if (!m.lastMy.empty()) info += " \xC2\xB7 last MY " + m.lastMy;
    }
    if (!m.lastMessage.empty()) info += " \xC2\xB7 " + m.lastMessage;
    if (m.nBad) {
        char b[48];
        std::snprintf(b, sizeof b, " \xC2\xB7 %u header CRC fail%s", m.nBad, m.nBad == 1 ? "" : "s");
        info += b;
    }
    s.info = info;
    return s;
}

void DstarDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    impl_->processIq(iq, n, rate, centerHz, dialHz);
}

void DstarDecoder::setHome(double lat, double lon) {
    if (!(std::fabs(lat) <= 90) || !(std::fabs(lon) <= 180)) {
        impl_->homeSet = false;
        return;
    }
    impl_->homeSet = true;
    impl_->homeLat = lat;
    impl_->homeLon = lon;
}

}  // namespace dec
