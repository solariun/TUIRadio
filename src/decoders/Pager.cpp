// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Pager.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See Pager.h.  POCSAG: ITU-R M.584.  FLEX: the frame as other open
//  receivers read it (sync 1 at 1600 symbols/s with the mode's code, frame
//  information word, sync 2, 11 blocks of 8 interleaved words a phase).
// ============================================================================
#include "Pager.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace dec {

namespace {

const double kPi = 3.14159265358979323846;
const double kRate = 48000;
const double kRateTolerance = 1;
const double kHistorySeconds = 2.6;           // a FLEX frame's data and some
const uint32_t kPocsagSync = 0x7CD215D8, kPocsagIdle = 0x7A89C197;
const uint32_t kFlexMarker = 0xA6C6AAAA;
const uint32_t kBchGenerator = 0x769;         // x^10 + x^9 + x^8 + x^6 + x^5 + x^3 + 1
const double kSyncRho = 0.88;                 // correlation that counts as a sync
const double kMinDeviationHz = 1200, kMaxDeviationHz = 9000;
const int kPocsagWords = 16, kPocsagMaxWords = 400;
const int kFlexWords = 88, kFlexSyncRate = 1600;
const double kFlexSync2Seconds = 0.025, kFlexDataSeconds = 1.76;
const long long kFlexGroupBase = 2029568;
const int kFlexGroups = 16;
const std::size_t kMaxGroupAddresses = 100;
const double kMaxOffsetHz = 4000;             // further out it is the next channel's skirt
const int kMinGoodWords = 12;                 // of a batch (16): noise passes half of them

struct Mode {
    const char* name;
    double symbols;     // of the sync, a second
    int rate;           // bit/s
    int flexCode;       // 0: POCSAG
    double dataSymbols;
    int levels;
};
const Mode kModes[] = {{"POCSAG 512", 512, 512, 0, 512, 2},
                       {"POCSAG 1200", 1200, 1200, 0, 1200, 2},
                       {"POCSAG 2400", 2400, 2400, 0, 2400, 2},
                       {"FLEX 1600", kFlexSyncRate, 1600, 0x870C, 1600, 2},
                       {"FLEX 3200", kFlexSyncRate, 3200, 0xB068, 1600, 4},
                       {"FLEX 3200", kFlexSyncRate, 3200, 0x7B18, 3200, 2},
                       {"FLEX 6400", kFlexSyncRate, 6400, 0xDEA0, 3200, 4},
                       {"FLEX 6400", kFlexSyncRate, 6400, 0x4C7C, 3200, 4}};
const int kModeCount = sizeof kModes / sizeof kModes[0];

uint32_t reversed(uint32_t v) {
    uint32_t r = 0;
    for (int i = 0; i < 32; ++i) r = r << 1 | (v >> i & 1);
    return r;
}

uint32_t remainder31(uint32_t word) {  // of the 31 code bits (the word without its parity)
    uint32_t v = word >> 1;
    for (int i = 30; i >= 10; --i)
        if (v >> i & 1) v ^= kBchGenerator << (i - 10);
    return v;
}
bool odd(uint32_t v) {
    bool p = false;
    for (; v; v &= v - 1) p = !p;
    return p;
}

// syndrome -> the wrong bits (a mask over the 32-bit word), up to two
const std::vector<uint32_t>& corrections() {
    static const std::vector<uint32_t> table = [] {
        std::vector<uint32_t> t(1 << 10, 0);
        for (int a = 1; a < 32; ++a) {
            const uint32_t one = 1u << a;
            t[remainder31(one)] = one;
            for (int b = a + 1; b < 32; ++b) t[remainder31(one | 1u << b)] = one | 1u << b;
        }
        return t;
    }();
    return table;
}

// The sync's symbols, +1 for a 1 bit, first sent first.
std::vector<float> syncPattern(const Mode& m) {
    std::vector<float> p;
    if (!m.flexCode) {
        for (int i = 31; i >= 0; --i) p.push_back(kPocsagSync >> i & 1 ? 1.f : -1.f);
        return p;
    }
    for (int i = 15; i >= 0; --i) p.push_back(m.flexCode >> i & 1 ? 1.f : -1.f);
    for (int i = 31; i >= 0; --i) p.push_back(kFlexMarker >> i & 1 ? 1.f : -1.f);
    for (int i = 15; i >= 0; --i) p.push_back(m.flexCode >> i & 1 ? -1.f : 1.f);
    return p;
}
const std::vector<float>& patternOf(int mode) {
    static const std::vector<std::vector<float> > all = [] {
        std::vector<std::vector<float> > v;
        for (int i = 0; i < kModeCount; ++i) v.push_back(syncPattern(kModes[i]));
        return v;
    }();
    return all[mode];
}

std::string trimmed(const std::string& s) {
    const std::size_t a = s.find_first_not_of(' '), b = s.find_last_not_of(' ');
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

std::string clean(const std::string& s) {
    std::string t;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (c == '\r' || c == '\n' || c == '\t') t += ' ';
        else if (c >= 0x20 && c < 0x7f) t += static_cast<char>(c);
    }
    return trimmed(safeText(t));
}

const char kDigits[] = "0123456789*U -][";
const char kFlexDigits[] = "0123456789 U -][";

}  // namespace

const char* alertName(AlertKind k) {
    static const char* const kNames[] = {"", "medical", "fire", "police", "rescue", "test"};
    return kNames[static_cast<int>(k)];
}

uint32_t pagerWord(uint32_t data) {
    uint32_t w = (data & 0x1FFFFF) << 11;
    w |= remainder31(w) << 1;
    return w | (odd(w) ? 1u : 0u);
}

int pagerFix(uint32_t& word) {
    const uint32_t s = remainder31(word);
    if (s == 0) {
        if (!odd(word)) return 0;
        word ^= 1;
        return 1;
    }
    const uint32_t mask = corrections()[s];
    if (!mask) return -1;
    uint32_t w = word ^ mask;
    int fixed = mask & (mask - 1) ? 2 : 1;
    if (odd(w)) {  // the parity bit too: a third error is not trusted
        if (fixed == 2) return -1;
        w ^= 1;
        fixed = 2;
    }
    word = w;
    return fixed;
}

AlertKind pagerAlert(const std::string& text, bool& urgent) {
    std::string t = " ";
    for (std::size_t i = 0; i < text.size(); ++i) t += static_cast<char>(std::tolower(static_cast<unsigned char>(text[i])));
    t += " ";
    struct Word { const char* w; AlertKind k; bool urgent; };
    static const Word kWords[] = {{" test", AlertKind::Test, false},         {"proefalarm", AlertKind::Test, false},
                                  {" a0 ", AlertKind::Medical, true},        {" a1 ", AlertKind::Medical, true},
                                  {" a2 ", AlertKind::Medical, false},       {" b1 ", AlertKind::Medical, false},
                                  {" b2 ", AlertKind::Medical, false},       {"ambu", AlertKind::Medical, false},
                                  {"reanimatie", AlertKind::Medical, true},  {"traumaheli", AlertKind::Medical, true},
                                  {"lifeliner", AlertKind::Medical, true},   {"rtw", AlertKind::Medical, false},
                                  {"notarzt", AlertKind::Medical, true},     {" inem", AlertKind::Medical, false},
                                  {"cardiac", AlertKind::Medical, true},     {" p 1 ", AlertKind::Fire, true},
                                  {" p1 ", AlertKind::Fire, true},           {" p 2 ", AlertKind::Fire, false},
                                  {" p2 ", AlertKind::Fire, false},          {"brand", AlertKind::Fire, false},
                                  {"feuer", AlertKind::Fire, true},          {" fire", AlertKind::Fire, true},
                                  {"incendio", AlertKind::Fire, true},       {"incendie", AlertKind::Fire, true},
                                  {"politie", AlertKind::Police, false},     {"polizei", AlertKind::Police, false},
                                  {"police", AlertKind::Police, false},      {"policia", AlertKind::Police, false},
                                  {"knrm", AlertKind::Rescue, true},         {"reddingsboot", AlertKind::Rescue, true},
                                  {"lifeboat", AlertKind::Rescue, true},     {"rettung", AlertKind::Rescue, false}};
    urgent = t.find("prio 1") != std::string::npos || t.find("prio1") != std::string::npos;
    for (std::size_t i = 0; i < sizeof kWords / sizeof kWords[0]; ++i)
        if (t.find(kWords[i].w) != std::string::npos) {
            urgent |= kWords[i].urgent;
            return kWords[i].k;
        }
    return AlertKind::None;
}

PagerDecoder::PagerDecoder() : timestamp_(0), dial_(0), rateOk_(true) { reset(); }

void PagerDecoder::reset() {
    last_ = std::complex<float>();
    sums_.assign(1, 0.0);
    base_ = 0;
    jobs_.clear();
    peaks_.assign(kModeCount, Peak());
    openActive_ = false;
    openBits_.clear();
    openUntil_ = 0;
    groups_.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    work_ = std::make_shared<PagerView>();
    view_ = std::make_shared<PagerView>();
    text_.clear();
    changed_ = false;
}

void PagerDecoder::process(const float*, std::size_t, double) {}

void PagerDecoder::setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }

double PagerDecoder::symbol(double end, double length) const {
    // (all of the symbol: noise matters more than its blurred edges)
    const double kKeep = 1;
    const double b = end - length * (1 - kKeep) / 2, a = b - length * kKeep;
    const long long ia = static_cast<long long>(std::lrint(a)) - base_, ib = static_cast<long long>(std::lrint(b)) - base_;
    if (ia < 0 || ib >= static_cast<long long>(sums_.size()) || ib <= ia) return 0;
    return (sums_[ib] - sums_[ia]) / static_cast<double>(ib - ia);
}

// One rate's sync ending at the newest sample.
void PagerDecoder::look(int mode) {
    const Mode& m = kModes[mode];
    const std::vector<float>& p = patternOf(mode);
    const double length = kRate / m.symbols;
    const long long now = base_ + static_cast<long long>(sums_.size()) - 1;
    const int n = static_cast<int>(p.size());
    if (static_cast<double>(sums_.size()) < n * length + 2) return;
    double sv = 0, svv = 0, spv = 0, sp = 0;
    for (int i = 0; i < n; ++i) {
        const double v = symbol(now - (n - 1 - i) * length, length);
        sv += v;
        svv += v * v;
        spv += v * p[i];
        sp += p[i];
        if (i == 15 && std::fabs(spv - sp * sv / 16) < 0.5 * std::sqrt(16 * std::max(0.0, svv - sv * sv / 16))) return;  // (hopeless already)
    }
    const double vv = svv - sv * sv / n, pp = n - sp * sp / n, pv = spv - sp * sv / n;
    const double rho = vv > 0 ? pv / std::sqrt(vv * pp) : 0;
    Peak& k = peaks_[mode];
    if (std::fabs(rho) >= kSyncRho && (!k.active || std::fabs(rho) > std::fabs(k.rho))) {
        k.active = true;
        k.rho = rho;
        k.at = now;
        k.height = pv / pp;
        k.middle = (sv - k.height * sp) / n;
        return;
    }
    if (!k.active || now - k.at < static_cast<long long>(length / 2)) return;
    k.active = false;
    const double deviation = std::fabs(k.height);
    if (deviation < kMinDeviationHz || deviation > kMaxDeviationHz || std::fabs(k.middle) > kMaxOffsetHz) return;
    const Job j = {k.at, mode, k.middle, k.height};
    add(j);
}

void PagerDecoder::add(const Job& j) {
    jobs_.push_back(j);
    work_->syncs++;
    work_->lastSync = timestamp_;
    work_->mode = kModes[j.mode].name;
    work_->offsetHz = j.middle;
    work_->deviationHz = std::fabs(j.height);
    changed_ = true;
}

void PagerDecoder::countWord(int fixed) {
    if (fixed < 0) work_->wordsBad++;
    else if (fixed) work_->wordsFixed++;
    else work_->wordsGood++;
}

void PagerDecoder::publish(PagerMessage& m) {
    m.time = timestamp_;
    m.text = clean(m.text);
    m.alert = pagerAlert(m.text, m.urgent);
    work_->received++;
    work_->messages.push_front(m);
    while (work_->messages.size() > PagerView::kMaxMessages) work_->messages.pop_back();
    changed_ = true;
    char b[96];
    std::snprintf(b, sizeof b, "%s %d  %09lld%s", m.flex ? "FLEX" : "POCSAG", m.rate, m.addresses.empty() ? 0LL : m.addresses[0], m.flex ? "" : "/");
    std::string line = b;
    if (!m.flex) line += static_cast<char>('0' + m.function);
    if (m.addresses.size() > 1) line += " +" + std::to_string(m.addresses.size() - 1);
    if (m.alert != AlertKind::None) line += std::string("  [") + alertName(m.alert) + (m.urgent ? "!]" : "]");
    line += "  " + (m.text.empty() ? "(" + m.type + ")" : m.text) + "\n";
    std::lock_guard<std::mutex> lock(mutex_);
    text_ += line;
}

// ------------------------------------------------------------- POCSAG --

void PagerDecoder::finishPocsag() {
    if (!openActive_) return;
    openActive_ = false;
    std::string alpha, digits;
    int printable = 0, letters = 0;
    for (std::size_t i = 0; i + 7 <= openBits_.size(); i += 7) {
        int c = 0;
        for (int b = 0; b < 7; ++b) c |= openBits_[i + b] << b;
        if (c == 0 || c == 3 || c == 4) continue;
        ++letters;
        if ((c >= 0x20 && c < 0x7f) || c == '\r' || c == '\n') ++printable;
        alpha += static_cast<char>(c);
    }
    for (std::size_t i = 0; i + 4 <= openBits_.size(); i += 4) {
        int c = 0;
        for (int b = 0; b < 4; ++b) c |= openBits_[i + b] << b;
        digits += kDigits[c];
    }
    // By the usual convention function 0 is digits and 3 is text; what the
    // bits look like decides when it does not hold.
    const bool looksText = letters > 0 && printable * 10 >= letters * 9;
    const bool text = open_.function == 3 ? letters > 0 : open_.function == 0 ? looksText && letters > 6 && digits.find_first_of("*U][") != std::string::npos : looksText;
    if (openBits_.empty()) open_.type = "tone";
    else if (text) {
        open_.type = "alpha";
        open_.text = alpha;
    } else {
        open_.type = "numeric";
        open_.text = digits;
    }
    publish(open_);
    openBits_.clear();
}

bool PagerDecoder::readPocsag(const Job& j) {
    const Mode& m = kModes[j.mode];
    const double length = kRate / m.symbols;
    std::vector<uint32_t> words(kPocsagWords);
    std::vector<int> fixed(kPocsagWords);
    int good = 0;
    for (int w = 0; w < kPocsagWords; ++w) {
        uint32_t v = 0;
        for (int b = 0; b < 32; ++b) v = v << 1 | ((symbol(j.at + (32 * w + b + 1) * length, length) - j.middle) * j.height > 0 ? 1u : 0u);
        fixed[w] = pagerFix(v);
        words[w] = v;
        good += fixed[w] >= 0;
    }
    if (good < kMinGoodWords) return false;
    if (openActive_ && (j.at > openUntil_ || open_.rate != m.rate)) finishPocsag();
    for (int w = 0; w < kPocsagWords; ++w) {
        countWord(fixed[w]);
        if (fixed[w] < 0) {
            if (openActive_ && openBits_.size() < static_cast<std::size_t>(20 * kPocsagMaxWords)) {
                open_.lost++;
                openBits_.insert(openBits_.end(), 20, 0);
            }
            continue;
        }
        const uint32_t v = words[w];
        if (v == kPocsagIdle) {
            finishPocsag();
        } else if (!(v >> 31)) {
            finishPocsag();
            if (fixed[w] > 1) continue;  // (half of all noise words are two bits from some address)
            open_ = PagerMessage();
            open_.rate = m.rate;
            open_.addresses.push_back(static_cast<long long>((v >> 13 & 0x3FFFF) << 3 | static_cast<uint32_t>(w / 2)));
            open_.function = static_cast<int>(v >> 11 & 3);
            openActive_ = true;
        } else if (openActive_ && openBits_.size() < static_cast<std::size_t>(20 * kPocsagMaxWords)) {
            for (int b = 0; b < 20; ++b) openBits_.push_back(static_cast<int>(v >> (30 - b) & 1));
        }
    }
    openUntil_ = j.at + static_cast<long long>((32 * (kPocsagWords + 1) + 4) * length);  // (the next batch's sync by then)
    return true;
}

// --------------------------------------------------------------- FLEX --

bool PagerDecoder::readFlex(const Job& j) {
    const Mode& m = kModes[j.mode];
    const double sync = kRate / kFlexSyncRate;
    // In the sync a 1 is the low tone; in what follows a 1 is the high one.
    const double up = -j.height;
    uint32_t fiw = 0;
    for (int b = 0; b < 32; ++b) fiw |= ((symbol(j.at + (16 + b + 1) * sync, sync) - j.middle) * up > 0 ? 1u : 0u) << b;
    uint32_t w = reversed(fiw);
    const int fixed = pagerFix(w);
    countWord(fixed);
    if (fixed < 0) return false;
    fiw = reversed(w);
    unsigned sum = fiw >> 20 & 1;
    for (int i = 0; i < 20; i += 4) sum += fiw >> i & 0xF;
    if ((sum & 0xF) != 0xF) return false;
    const double length = kRate / m.dataSymbols;
    const double start = j.at + 48 * sync + kFlexSync2Seconds * kRate;
    const int symbols = static_cast<int>(std::lrint(kFlexDataSeconds * m.dataSymbols));
    const bool pairs = m.dataSymbols > kFlexSyncRate;
    std::vector<uint32_t> phases[4];
    for (int p = 0; p < 4; ++p) phases[p].assign(kFlexWords, 0);
    for (int s = 0; s < symbols; ++s) {
        const double v = (symbol(start + (s + 1) * length, length) - j.middle) / up;  // +-1, +-1/3
        const int at = pairs ? s / 2 : s, first = pairs && s % 2 ? 2 : 0;
        const int word = at / 256 * 8 + at % 8, bit = at / 8 % 32;
        if (word >= kFlexWords) break;
        if (v > 0) phases[first][word] |= 1u << bit;
        if (m.levels == 4 && std::fabs(v) < 2.0 / 3) phases[first + 1][word] |= 1u << bit;
    }
    for (int p = 0; p < 4; ++p) {
        if ((p % 2 && m.levels != 4) || (p >= 2 && !pairs)) continue;
        flexPhase(phases[p], m.rate);
    }
    return true;
}

void PagerDecoder::flexPhase(const std::vector<uint32_t>& raw, int rate) {
    std::vector<uint32_t> d(kFlexWords);
    std::vector<bool> ok(kFlexWords);
    int good = 0;
    for (int i = 0; i < kFlexWords; ++i) {
        uint32_t w = reversed(raw[i]);
        const int f = pagerFix(w);
        ok[i] = f >= 0;
        d[i] = reversed(w) & 0x1FFFFF;
        good += ok[i];
        if (raw[i] != 0 && raw[i] != 0xFFFFFFFF) countWord(f);
    }
    if (!ok[0] || good < kFlexWords * 3 / 4 || d[0] == 0 || d[0] == 0x1FFFFF) return;
    const int vectors = static_cast<int>(d[0] >> 10 & 0x3F), addresses = static_cast<int>(d[0] >> 8 & 3) + 1;
    if (vectors < addresses || vectors >= kFlexWords) return;
    for (int i = addresses; i < vectors; ++i) {
        const int v = vectors + i - addresses;
        if (v >= kFlexWords) break;
        const uint32_t a = d[i];
        const bool isLong = a < 0x8001 || (a > 0x1E0000 && a < 0x1F0001) || a > 0x1F7FFE;
        if (!ok[i] || a == 0 || a == 0x1FFFFF) {
            if (isLong) ++i;
            continue;
        }
        long long address = static_cast<long long>(a) - 0x8000;
        if (isLong) {
            if (i + 1 >= vectors || !ok[i + 1]) {
                ++i;
                continue;
            }
            address = (static_cast<long long>(d[i + 1] ^ 0x1FFFFF) << 15) + 2068480 + a;
            ++i;  // (two words, two vectors)
        }
        if (address <= 0 || !ok[v]) continue;
        const uint32_t vec = d[v];
        const int type = static_cast<int>(vec >> 4 & 7);
        int first = static_cast<int>(vec >> 7 & 0x7F), count = static_cast<int>(vec >> 14 & 0x7F);
        PagerMessage m;
        m.flex = true;
        m.rate = rate;
        m.function = type;
        if (type == 1) {  // "listen for the message of group n"
            const int group = static_cast<int>(vec >> 17 & 0xF);
            std::vector<long long>& g = groups_[group];
            if (g.size() < kMaxGroupAddresses) g.push_back(address);
            continue;
        }
        const long long group = address - kFlexGroupBase;
        if (group >= 0 && group < kFlexGroups) {
            m.addresses.swap(groups_[static_cast<int>(group)]);
            groups_.erase(static_cast<int>(group));
        }
        if (m.addresses.empty()) m.addresses.push_back(address);
        if (type == 5 || type == 0) {
            uint32_t header;
            if (isLong) {
                if (v + 1 >= kFlexWords || !ok[v + 1]) continue;
                header = d[v + 1];
                --count;
            } else {
                if (first >= kFlexWords) continue;
                header = d[first++];
                --count;
            }
            const int fragment = static_cast<int>(header >> 11 & 3);
            for (int k = 0; k < count && first + k < kFlexWords; ++k) {
                if (!ok[first + k]) {
                    m.lost++;
                    m.text += "???";
                    continue;
                }
                for (int c = k == 0 && fragment == 3 ? 1 : 0; c < 3; ++c) {
                    const char ch = static_cast<char>(d[first + k] >> (7 * c) & 0x7F);
                    if (ch != 3 && ch != 0) m.text += ch;
                }
            }
            m.type = "alpha";
        } else if (type == 3 || type == 4 || type == 7) {
            int last = std::min(kFlexWords - 1, first + static_cast<int>(vec >> 14 & 7));
            std::vector<uint32_t> w;
            if (isLong && v + 1 < kFlexWords) w.push_back(d[v + 1]);
            for (int k = first; k <= last - (isLong ? 1 : 0); ++k) {
                if (!ok[k]) m.lost++;
                w.push_back(ok[k] ? d[k] : 0);
            }
            int skip = type == 7 ? 10 : 2, digit = 0, have = 0;
            for (std::size_t k = 0; k < w.size(); ++k)
                for (int b = 0; b < 21; ++b) {
                    if (skip) {
                        --skip;
                        continue;
                    }
                    digit |= static_cast<int>(w[k] >> b & 1) << have;
                    if (++have == 4) {
                        if (digit != 0xC) m.text += kFlexDigits[digit];
                        digit = have = 0;
                    }
                }
            m.type = "numeric";
        } else
            m.type = type == 2 ? "tone" : "binary";
        publish(m);
    }
}

// -------------------------------------------------------------- input --

void PagerDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double, double dialHz) {
    rateOk_ = std::fabs(rate - kRate) < kRateTolerance;
    if (!rateOk_) return;
    if (dialHz != dial_) {
        reset();
        dial_ = dialHz;
    }
    const float toHz = static_cast<float>(kRate / (2 * kPi));
    for (std::size_t i = 0; i < n; ++i) {
        const std::complex<float> x = std::isfinite(iq[i].real()) && std::isfinite(iq[i].imag()) ? iq[i] : std::complex<float>();
        const std::complex<float> d = x * std::conj(last_);
        last_ = x;
        const float f = d.real() != 0 || d.imag() != 0 ? std::atan2(d.imag(), d.real()) * toHz : 0;
        sums_.push_back(sums_.back() + f);
        for (int m = 0; m < kModeCount; ++m) look(m);
        const long long now = base_ + static_cast<long long>(sums_.size()) - 1;
        for (std::size_t j = 0; j < jobs_.size();) {
            const Mode& m = kModes[jobs_[j].mode];
            const double need = m.flexCode ? 48 * kRate / kFlexSyncRate + (kFlexSync2Seconds + kFlexDataSeconds) * kRate
                                           : 32.0 * kPocsagWords * kRate / m.symbols;
            if (static_cast<double>(now - jobs_[j].at) < need + 2) {
                ++j;
                continue;
            }
            const Job job = jobs_[j];
            jobs_.erase(jobs_.begin() + static_cast<long>(j));
            if (m.flexCode) readFlex(job);
            else readPocsag(job);
        }
        if (openActive_ && now > openUntil_ + static_cast<long long>(32 * kPocsagWords * kRate / open_.rate)) finishPocsag();
    }
    const std::size_t keep = static_cast<std::size_t>(kHistorySeconds * kRate);
    if (sums_.size() > 2 * keep) {
        const std::size_t drop = sums_.size() - keep;
        sums_.erase(sums_.begin(), sums_.begin() + static_cast<long>(drop));
        base_ += static_cast<long long>(drop);
        const double zero = sums_[0];
        for (std::size_t i = 0; i < sums_.size(); ++i) sums_[i] -= zero;
    }
    if (changed_) {
        changed_ = false;
        work_->serial++;
        std::shared_ptr<const PagerView> v = std::make_shared<PagerView>(*work_);
        std::lock_guard<std::mutex> lock(mutex_);
        view_ = v;
    }
}

void PagerDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

std::shared_ptr<const PagerView> PagerDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

Status PagerDecoder::status() const {
    Status s;
    const std::shared_ptr<const PagerView> v = view();
    const double kFreshSeconds = 5;
    s.locked = s.signal = v->syncs > 0 && timestamp_ - v->lastSync < kFreshSeconds;
    const double words = static_cast<double>(v->wordsGood + v->wordsFixed + v->wordsBad);
    s.quality = words > 0 ? static_cast<double>(v->wordsGood) / words : 0;
    s.characters = static_cast<unsigned>(v->received);
    s.mode = v->mode.empty() ? "PAGER" : v->mode;
    if (!rateOk_) s.info = "needs 48 kS/s";
    else if (!v->syncs) s.info = "listening";
    else {
        char b[96];
        std::snprintf(b, sizeof b, "%llu messages, words %.0f%% good", v->received, 100 * s.quality);
        s.info = b;
    }
    return s;
}

}  // namespace dec
