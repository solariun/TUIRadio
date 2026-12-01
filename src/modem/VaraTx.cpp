// ============================================================================
//  VARA-Modem - a sound-card and SDR data modem for amateur radio, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/modem/VaraTx.cpp
//  Layer:  Modem (VARA HF transmit)
//
//  What this file does
//  -------------------
//  VaraTx.h: frames, broadcast blocks, chat records, and the tone-shift
//  modulator, each the inverse of a receiver step (docs/VARA-HF.md).
// ============================================================================
#include "VaraTx.h"

#include "decoders/vara/VaraDsp.h"
#include "decoders/vara/VaraOfdm.h"
#include "decoders/vara/VaraPsk.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>

namespace modem {

using namespace dec::vara;

namespace {
const double kPi = 3.14159265358979323846;
}

const Level* levelOf(int bandwidth, int number, std::uint32_t tableSeed) {
    if (number < 1 || number > ladder(bandwidth)) return 0;
    // (buildLevels caches by its arguments; the highest level gives them all)
    std::shared_ptr<const std::vector<Level> > all = buildLevels(ladder(bandwidth), tableSeed, bandwidth);
    if (!all || static_cast<int>(all->size()) < number) return 0;
    // Kept alive for the program's life: one table per (bandwidth, seed).
    static std::mutex mutex;
    static std::map<std::pair<int, std::uint32_t>, std::shared_ptr<const std::vector<Level> > > keep;
    std::lock_guard<std::mutex> lock(mutex);
    keep[std::make_pair(bandwidth, tableSeed)] = all;
    return &(*all)[static_cast<std::size_t>(number - 1)];
}

std::size_t payloadCapacity(const Level& level) { return level.frameBytes > 3 ? static_cast<std::size_t>(level.frameBytes - 3) : 0; }

bool dataFrame(const Level& level, const std::vector<std::uint8_t>& payload, std::vector<std::uint8_t>& frame,
               std::string& error, std::uint8_t control, std::uint8_t marker) {
    const std::size_t total = static_cast<std::size_t>(level.frameBytes);
    if (total < 4) {
        error = "this level has no room for a data frame";
        return false;
    }
    const std::size_t field = total - 3;
    const bool nextLevel = (control & kControlNextLevel) != 0;
    const std::size_t room = field - (nextLevel ? 1 : 0);
    frame.assign(total, 0);
    if (payload.size() == room) {
        control = static_cast<std::uint8_t>(control | kControlFull);
        for (std::size_t i = 0; i < room; ++i) frame[i] = payload[i];
    } else if (payload.size() + 2 <= room) {
        control = static_cast<std::uint8_t>(control & ~kControlFull);
        for (std::size_t i = 0; i < payload.size(); ++i) frame[i] = payload[i];
        frame[payload.size()] = 0x14;
        frame[payload.size() + 1] = marker;
    } else {
        char buf[160];
        std::snprintf(buf, sizeof buf, "%zu bytes do not fit a %d Hz level %d frame (at most %zu, or exactly %zu)", payload.size(),
                      level.bandwidth, level.number, room >= 2 ? room - 2 : 0, room);
        error = buf;
        return false;
    }
    // (with kControlNextLevel the caller puts the level in frame[field - 1] by passing it as the payload's last byte
    //  position; here it is left 0 unless the payload filled it)
    frame[field] = control;
    const std::uint16_t crc = crc16(&frame[0], total - 2);
    frame[total - 2] = static_cast<std::uint8_t>(crc >> 8);
    frame[total - 1] = static_cast<std::uint8_t>(crc & 0xFF);
    return true;
}

std::vector<std::uint8_t> rawBroadcast(const std::vector<std::uint8_t>& bytes) {
    std::vector<std::uint8_t> out(1, 0x20);
    out.insert(out.end(), bytes.begin(), bytes.end());
    return out;
}

std::vector<std::uint8_t> textBroadcast(const std::string& text) {
    std::vector<std::uint8_t> out(1, 0x21);
    std::vector<int> bits;
    for (std::size_t i = 0; i < text.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(text[i]);
        if (c < 0x20 || c > 0x7E) c = ' ';
        for (int b = 6; b >= 0; --b) bits.push_back((c >> b) & 1);
    }
    // padded to a whole byte with the complement of the last bit (§10.4)
    const int pad = bits.empty() ? 0 : !bits.back();
    while (bits.size() % 8) bits.push_back(pad);
    for (std::size_t i = 0; i < bits.size(); i += 8) {
        int v = 0;
        for (int b = 0; b < 8; ++b) v = (v << 1) | bits[i + static_cast<std::size_t>(b)];
        out.push_back(static_cast<std::uint8_t>(v));
    }
    return out;
}

namespace {

std::string upper(const std::string& s) {
    std::string out;
    for (std::size_t i = 0; i < s.size(); ++i) out += static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    return out;
}

bool validCall(const std::string& c) {
    if (c.empty() || c.size() > 7) return false;
    bool digit = false, letter = false;
    for (std::size_t i = 0; i < c.size(); ++i) {
        const char ch = c[i];
        if (ch >= '0' && ch <= '9') digit = true;
        else if (ch >= 'A' && ch <= 'Z') letter = true;
        else return false;
    }
    return digit && letter;
}

// "FN31" or "FN31PR" -> six characters ("FN31  " for four), "" if not a locator.
std::string locator6(const std::string& l) {
    if (l.size() != 4 && l.size() != 6) return std::string();
    if (l[0] < 'A' || l[0] > 'R' || l[1] < 'A' || l[1] > 'R' || l[2] < '0' || l[2] > '9' || l[3] < '0' || l[3] > '9') return std::string();
    if (l.size() == 6 && (l[4] < 'A' || l[4] > 'X' || l[5] < 'A' || l[5] > 'X')) return std::string();
    return l.size() == 6 ? l : l + "  ";
}

std::string record(char kind, const std::string& tag, const std::string& callsign, const std::string& locator) {
    const std::string call = upper(callsign), loc = locator6(upper(locator));
    if (!validCall(call) || loc.empty() || tag.size() != 2) return std::string();
    std::string r(1, kind);
    r += tag + loc + call + std::string(7 - call.size(), ' ') + "    ";
    return r;
}

}  // namespace

std::string beaconRecord(const std::string& callsign, const std::string& locator, int flags, char rank) {
    if (flags < 0 || flags > 15) return std::string();
    if (!((rank >= '0' && rank <= '3') || (rank >= 'A' && rank <= 'D') || rank == 'Z')) return std::string();
    std::string tag(1, rank);
    tag += static_cast<char>('A' + flags);
    return record('2', tag, callsign, locator);
}

std::string cqRecord(const std::string& callsign, const std::string& locator, const std::string& slot) {
    return record('1', slot, callsign, locator);
}

std::vector<std::uint8_t> onAirBits(const Level& level, const std::vector<std::uint8_t>& frame, std::uint32_t whiteSeed) {
    const std::size_t nbits = frame.size() * 8;
    const std::vector<std::uint8_t> white = whitening(nbits, whiteSeed);
    std::vector<std::uint8_t> info(static_cast<std::size_t>(level.k), 0);  // (spare K mod 8 bits: 0, as make_lessons.py)
    for (std::size_t i = 0; i < nbits && i < info.size(); ++i)
        info[i] = static_cast<std::uint8_t>(((frame[i / 8] >> (7 - i % 8)) & 1) ^ white[i]);
    return turboEncode(info, level);
}

std::vector<int> fskTones(const Level& level, const std::vector<std::uint8_t>& bits) {
    const Row& r = level.row;
    const int nbins = r.last - r.first + 1, symbols = r.symbols - 1;
    std::vector<int> pilotOf(static_cast<std::size_t>(symbols), -1);
    for (std::size_t p = 0; p < level.pilotAt.size(); ++p)
        if (level.pilotAt[p] >= 0 && level.pilotAt[p] < symbols) pilotOf[static_cast<std::size_t>(level.pilotAt[p])] = static_cast<int>(p);
    std::vector<int> tones(static_cast<std::size_t>(symbols));
    std::size_t at = 0;
    for (int i = 0; i < symbols; ++i) {
        int value;
        const int p = pilotOf[static_cast<std::size_t>(i)];
        if (p >= 0) {
            value = level.pilotValue[static_cast<std::size_t>(p)];
        } else {
            int label = 0;
            for (int b = 0; b < r.bps; ++b) label = (label << 1) | (at < bits.size() ? bits[at++] & 1 : 0);
            value = kGray[label];
        }
        const int hop = level.hops[static_cast<std::size_t>(i)];
        int off = (hop + r.step * value - r.first) % nbins;
        if (off < 0) off += nbins;
        tones[static_cast<std::size_t>(i)] = r.first + off;
    }
    return tones;
}

Audio fskAudio(const Level& level, const std::vector<int>& tones, float amplitude) {
    const int sps = level.row.sps, len = 16 * sps;
    const double spacing = 3000.0 / sps;
    Audio out(tones.size() * static_cast<std::size_t>(len));
    const std::size_t ramp = static_cast<std::size_t>(kRate * 0.002);
    double phase = 0;
    std::size_t n = 0;
    for (std::size_t s = 0; s < tones.size(); ++s) {
        const double w = 2 * kPi * tones[s] * spacing / kRate;
        for (int j = 0; j < len; ++j, ++n) {
            double a = amplitude;
            if (n < ramp) a *= 0.5 - 0.5 * std::cos(kPi * n / ramp);
            const std::size_t left = out.size() - 1 - n;
            if (left < ramp) a *= 0.5 - 0.5 * std::cos(kPi * left / ramp);
            out[n] = static_cast<float>(a * std::sin(phase));
            phase += w;
            if (phase > 2 * kPi) phase -= 2 * kPi;
        }
    }
    return out;
}

bool encodeFrame(int bandwidth, int number, const std::vector<std::uint8_t>& frame, Audio& out, std::string& error,
                 float amplitude, std::uint32_t tableSeed, std::uint32_t whiteSeed) {
    const Level* level = levelOf(bandwidth, number, tableSeed);
    if (!level) {
        error = "no such level";
        return false;
    }
    if (static_cast<int>(frame.size()) != level->frameBytes) {
        error = "a frame of this level is " + std::to_string(level->frameBytes) + " bytes";
        return false;
    }
    const std::vector<std::uint8_t> bits = onAirBits(*level, frame, whiteSeed);
    if (level->row.kind == Modulation::Fsk) out = fskAudio(*level, fskTones(*level, bits), amplitude);
    else if (level->row.kind == Modulation::Psk) out = pskAudio(*level, bits, whiteSeed, amplitude);
    else out = ofdmAudio(*level, bits, whiteSeed, amplitude);
    return true;
}

// ---- PSK (§8.3) -----------------------------------------------------------------

namespace {

// The receiver's matched filter (VaraPsk.cpp pulse()), used as the transmit pulse too (§8.3.2: presumed to match).
std::vector<double> pskPulse(double span) {
    std::vector<double> h;
    if (span == 0.5) {
        for (int n = -16; n <= 16; ++n) {
            const double x = n / 16.0;
            double v = n == 0 ? 1.0 : std::abs(n) == 8 ? 0.5 : std::sin(kPi * x) * std::cos(kPi * x) / (kPi * x * (1 - 4 * x * x));
            h.push_back(v);
        }
        return h;
    }
    const int reach = static_cast<int>(32 * span);
    for (int n = -reach; n <= reach; ++n) {
        const double x = n / 32.0;
        double v = n == 0 ? 4 / kPi
                 : std::abs(n) == 8 ? (1 / std::sqrt(2.0)) * ((1 + 2 / kPi) * std::sin(kPi / 4) + (1 - 2 / kPi) * std::cos(kPi / 4))
                                    : 4 * x * std::cos(2 * kPi * x) / (kPi * x * (1 - 16 * x * x));
        h.push_back(v);
    }
    return h;
}

std::vector<int> pskDelays(int count) {
    std::vector<int> d;
    for (int c = 0; c < count; ++c) d.push_back(count == 3 ? (c == 0 ? 0 : c == 1 ? 11 : 21) : (c % 2 ? 16 : 0));
    return d;
}

int takeLabel(const std::vector<std::uint8_t>& bits, std::size_t& at, int bps) {
    int label = 0;
    for (int b = 0; b < bps; ++b) label = (label << 1) | (at < bits.size() ? bits[at++] & 1 : 0);
    return label;
}

// Scales a signal so its peak is `amplitude`.
void peakTo(Audio& x, float amplitude) {
    float peak = 0;
    for (std::size_t i = 0; i < x.size(); ++i) peak = std::max(peak, std::fabs(x[i]));
    if (peak > 0)
        for (std::size_t i = 0; i < x.size(); ++i) x[i] = x[i] / peak * amplitude;
}

}  // namespace

Audio pskAudio(const Level& level, const std::vector<std::uint8_t>& bits, std::uint32_t whiteSeed, float amplitude) {
    const Row& r = level.row;
    const int symbols = r.symbols - 1, C = r.carriers, sps = 32, up = 16;
    std::shared_ptr<const PhaseTable> phasors = pskPhasors(whiteSeed);
    const std::vector<Cd>& points = pskPoints(r.bps);
    const std::vector<double> h = pskPulse(r.span);
    const int reach = static_cast<int>(h.size() / 2);
    const std::vector<int> delays = pskDelays(C);
    const std::size_t base = static_cast<std::size_t>(symbols * sps + 32 + 2 * reach);  // 3 kHz samples per carrier
    Audio out(base * up, 0.0f);
    std::size_t at = 0;
    for (int c = 0; c < C; ++c) {
        // the carrier's cells: differential, a marker repeats the previous one
        std::vector<bool> data(static_cast<std::size_t>(symbols), true);
        data[0] = false;
        const std::vector<int>& marks = level.markers[static_cast<std::size_t>(c)];
        for (std::size_t i = 0; i < marks.size(); ++i)
            if (marks[i] > 0 && marks[i] < symbols) data[static_cast<std::size_t>(marks[i])] = false;
        std::vector<Cd> x(base, Cd(0, 0));
        Cd d(1, 0);
        for (int m = 0; m < symbols; ++m) {
            if (data[static_cast<std::size_t>(m)]) d = d * points[static_cast<std::size_t>(takeLabel(bits, at, r.bps))];
            const Cd sent = d * std::conj((*phasors)(c, m));
            const long centre = reach + delays[static_cast<std::size_t>(c)] + sps * m;
            for (int u = -reach; u <= reach; ++u) x[static_cast<std::size_t>(centre + u)] += sent * h[static_cast<std::size_t>(u + reach)];
        }
        // to 48 kHz and up to the carrier's frequency
        std::vector<float> re(base), im(base);
        for (std::size_t i = 0; i < base; ++i) re[i] = static_cast<float>(x[i].real()), im[i] = static_cast<float>(x[i].imag());
        const std::vector<float> re48 = resamplePoly(re, up, 1), im48 = resamplePoly(im, up, 1);
        const double w = 2 * kPi * r.freqs[static_cast<std::size_t>(c)] / kRate;
        for (std::size_t i = 0; i < out.size() && i < re48.size(); ++i)
            out[i] += static_cast<float>(re48[i] * std::cos(w * i) - im48[i] * std::sin(w * i));
    }
    peakTo(out, amplitude);
    return out;
}

// ---- OFDM (§8.4) ----------------------------------------------------------------

namespace {

std::vector<Cd> qam(int bps) {
    std::vector<Cd> p;
    if (bps == 4) {
        const double A[4] = {-0.7778175, -0.2592725, 0.7778175, 0.2592725};
        for (int v = 0; v < 16; ++v) p.push_back(Cd(A[v >> 2], A[v & 3]));
    } else if (bps == 5) {
        const double a0 = 0.2121320, a1 = 0.6363961, a2 = 1.0606602;
        const Cd base[8] = {Cd(a0, a0), Cd(a1, a0), Cd(a1, a2), Cd(a2, a0), Cd(a0, a1), Cd(a1, a1), Cd(a0, a2), Cd(a2, a1)};
        for (int i = 0; i < 8; ++i) p.push_back(base[i]);
        for (int i = 0; i < 8; ++i) p.push_back(std::conj(base[i]));
        for (int i = 0; i < 8; ++i) p.push_back(-std::conj(base[i]));
        for (int i = 0; i < 8; ++i) p.push_back(-base[i]);
    }
    return p;
}

}  // namespace

Audio ofdmAudio(const Level& level, const std::vector<std::uint8_t>& bits, std::uint32_t whiteSeed, float amplitude) {
    const Row& r = level.row;
    const int rows = r.symbols - 1, C = r.carriers, first = r.firstBin, N = 1024, cp = 128;
    std::shared_ptr<const PhaseTable> phasors = ofdmPhasors(whiteSeed);
    std::vector<Cd> cells(static_cast<std::size_t>(rows * C));
    std::size_t at = 0;
    for (int c = 0; c < C; ++c) {
        const int bin = first + c;
        std::vector<bool> marker(static_cast<std::size_t>(rows), false), pilot(static_cast<std::size_t>(rows), false);
        const std::vector<int>& marks = level.markers[static_cast<std::size_t>(c)];
        for (std::size_t i = 0; i < marks.size(); ++i)
            if (marks[i] - 2 >= 0 && marks[i] - 2 < rows) marker[static_cast<std::size_t>(marks[i] - 2)] = true;
        if (r.qam) {
            for (int row = 0; row < rows; ++row) {
                const int s = row + 2;
                pilot[static_cast<std::size_t>(row)] = (s % 8 == 2 && bin % 2 == 0) || (s % 8 == 3 && bin % 2 == 1);
            }
            const std::vector<Cd> pts = qam(r.bps);
            for (int row = 0; row < rows; ++row) {
                Cd v;
                if (pilot[static_cast<std::size_t>(row)]) v = Cd(1, 0);
                else if (marker[static_cast<std::size_t>(row)]) v = row > 0 ? cells[static_cast<std::size_t>((row - 1) * C + c)] : Cd(1, 0);
                else v = pts[static_cast<std::size_t>(takeLabel(bits, at, r.bps))];
                cells[static_cast<std::size_t>(row * C + c)] = v;
            }
        } else {
            const std::vector<Cd>& pts = pskPoints(r.bps);
            Cd d(1, 0);
            for (int row = 0; row < rows; ++row) {
                if (row > 0 && !marker[static_cast<std::size_t>(row)]) d = d * pts[static_cast<std::size_t>(takeLabel(bits, at, r.bps))];
                cells[static_cast<std::size_t>(row * C + c)] = d;
            }
        }
    }
    Fft fft(N);
    std::vector<Cd> spec(N);
    Audio out(static_cast<std::size_t>(rows * (N + cp)), 0.0f);
    for (int row = 0; row < rows; ++row) {
        std::fill(spec.begin(), spec.end(), Cd(0, 0));
        for (int c = 0; c < C; ++c) {
            const Cd g = cells[static_cast<std::size_t>(row * C + c)] * std::conj((*phasors)(first + c, row));
            spec[static_cast<std::size_t>(first + c)] = g;
            spec[static_cast<std::size_t>(N - first - c)] = std::conj(g);
        }
        fft.transform(spec, true);
        float* o = &out[static_cast<std::size_t>(row * (N + cp))];
        for (int i = 0; i < cp; ++i) o[i] = static_cast<float>(spec[static_cast<std::size_t>(N - cp + i)].real());
        for (int i = 0; i < N; ++i) o[cp + i] = static_cast<float>(spec[static_cast<std::size_t>(i)].real());
    }
    peakTo(out, amplitude);
    return out;
}

// ---- control frames (§9) ------------------------------------------------------------

std::vector<std::vector<int> > controlCodeword(std::uint32_t state, int format, int family) {
    static const int kSymbols[3] = {31, 15, 7}, kTones[3] = {1, 1, 2};
    static const int kCount[3] = {2, 5, 6}, kFirst[3] = {50, 29, 22};
    std::vector<std::vector<int> > out;
    if (format < 0 || format > 2 || family < 1 || family > 3) return out;
    Rnd rnd;
    rnd.at(state);
    for (int i = 0; i < kSymbols[format]; ++i) {
        std::vector<int> bases;
        while (static_cast<int>(bases.size()) < kTones[format]) {
            const int base = 14 * static_cast<int>(rnd.draw(static_cast<std::uint32_t>(kCount[family - 1]))) + kFirst[family - 1];
            bool seen = false;
            for (std::size_t k = 0; k < bases.size(); ++k) seen = seen || bases[k] == base;
            if (!seen) bases.push_back(base);
        }
        const int odd = (i % 2 == 0 && family != 1) ? 1 : 0;
        std::vector<int> sym;
        for (std::size_t k = 0; k < bases.size(); ++k) sym.push_back(bases[k] + odd + 2 * static_cast<int>(rnd.draw(7)));
        out.push_back(sym);
    }
    return out;
}

Audio controlAudio(const std::vector<std::vector<int> >& codeword, float amplitude) {
    const int len = 2048;
    const double spacing = 48000.0 / 2048;  // 23.4375 Hz
    Audio out(codeword.size() * len, 0.0f);
    const std::size_t ramp = static_cast<std::size_t>(kRate * 0.002);
    std::vector<double> phase(2, 0.0);
    for (std::size_t s = 0; s < codeword.size(); ++s) {
        const std::vector<int>& tones = codeword[s];
        const double a = tones.empty() ? 0 : amplitude / tones.size();
        for (std::size_t k = 0; k < tones.size() && k < phase.size(); ++k) {
            const double w = 2 * kPi * tones[k] * spacing / kRate;
            for (int j = 0; j < len; ++j) {
                const std::size_t n = s * len + static_cast<std::size_t>(j);
                double g = a;
                if (n < ramp) g *= 0.5 - 0.5 * std::cos(kPi * n / ramp);
                const std::size_t left = out.size() - 1 - n;
                if (left < ramp) g *= 0.5 - 0.5 * std::cos(kPi * left / ramp);
                out[n] += static_cast<float>(g * std::sin(phase[k]));
                phase[k] += w;
                if (phase[k] > 2 * kPi) phase[k] -= 2 * kPi;
            }
        }
    }
    return out;
}

bool broadcastAudio(const std::vector<std::uint8_t>& block, Audio& out, std::string& error, int level, float amplitude) {
    static const int kLevels[3] = {1, 2, 4};
    int use = level;
    if (use == 0) {
        for (int i = 0; i < 3 && use == 0; ++i) {
            const Level* lv = levelOf(500, kLevels[i]);
            if (lv && block.size() + 2 <= payloadCapacity(*lv)) use = kLevels[i];
        }
        if (use == 0) use = 4;
    }
    const Level* lv = levelOf(500, use);
    std::vector<std::uint8_t> frame;
    Audio data;
    if (!lv || !dataFrame(*lv, block, frame, error) || !encodeFrame(500, use, frame, data, error, amplitude)) {
        if (!lv) error = "no such level";
        return false;
    }
    out = controlAudio(controlCodeword(kBroadcastAnnouncement, 0, 1), amplitude);
    out.insert(out.end(), static_cast<std::size_t>(kRate * 0.04), 0.0f);
    out.insert(out.end(), data.begin(), data.end());
    return true;
}

}  // namespace modem
