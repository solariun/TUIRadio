// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Observatory.cpp
//  Layer:  Application
//
//  See Observatory.h.  Bands: ITU Radio Regulations and the public band plans
//  of CEPT (ECC/ERC 25), the FCC and APT; TS 36.101 / 38.101 for the mobile
//  ones.  They say where to look, not what a country has licensed.
// ============================================================================
#include "Observatory.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "Emergency.h"

namespace app {
namespace obs {

namespace {

const int R1 = emergency::kRegion1, R2 = emergency::kRegion2, R3 = emergency::kRegion3, ALL = emergency::kAllRegions;

const Band kBands[] = {
    // name, MHz, regions, group, decoder, pick, fixed, raster kHz, what
    {"FM radio", 87.5, 108, ALL, Group::Broadcast, "", Pick::None, 0, 100, "broadcast stations"},
    {"Air band", 118, 137, ALL, Group::Air, "", Pick::None, 0, 25, "aircraft and towers, AM voice"},
    {"Weather satellites VHF", 137, 138, ALL, Group::Space, "", Pick::None, 0, 5, "low orbit weather and Orbcomm downlinks"},
    {"Marine VHF, AIS", 156, 162.6, ALL, Group::Sea, "AIS", Pick::Fixed, 162, 25, "ships; NOAA weather radio in the Americas"},
    {"Pagers 169 MHz", 169.4, 169.8, R1, Group::Pager, "PAGER", Pick::Fixed, 169.65, 12.5, "alerts to fire and ambulance crews (NL: P2000)"},
    {"Pagers 152-159 MHz", 152, 159, R2, Group::Pager, "PAGER", Pick::Strongest, 0, 5, "hospital and fire paging"},
    {"Pagers 929-932 MHz", 929, 932, R2, Group::Pager, "PAGER", Pick::Strongest, 0, 25, "FLEX paging"},
    {"Pagers 280 MHz", 279, 281, R3, Group::Pager, "PAGER", Pick::Strongest, 0, 25, "paging"},
    {"Emergency services TETRA", 390, 395, R1, Group::Safety, "TETRA", Pick::Strongest, 0, 12.5, "police, fire, ambulance networks"},
    {"Public safety TETRA", 851, 869, R3, Group::Safety, "TETRA", Pick::Strongest, 0, 12.5, "trunked radio"},
    {"Public safety 700 MHz", 769, 775, R2, Group::Safety, "P25", Pick::Strongest, 0, 12.5, "P25 police, fire, EMS"},
    {"Public safety 800 MHz", 851, 861, R2, Group::Safety, "P25", Pick::Strongest, 0, 12.5, "P25 trunked police, fire, EMS"},
    {"Public safety VHF", 150, 162, R2, Group::Safety, "P25", Pick::Strongest, 0, 7.5, "P25 and FM, police and fire"},
    {"Radiosondes", 400, 406, ALL, Group::Space, "", Pick::None, 0, 10, "weather balloons"},
    {"Distress beacons", 406, 406.1, ALL, Group::Safety, "", Pick::None, 0, 3, "406 MHz beacons to the rescue satellites"},
    {"Civil TETRA", 420, 430, R1, Group::Safety, "TETRA", Pick::Strongest, 0, 12.5, "transport, utilities, airports"},
    {"70 cm amateur, DMR", 430, 440, ALL, Group::Amateur, "DMR", Pick::Strongest, 0, 12.5, "repeaters, satellites, relief nets"},
    {"PMR446", 446, 446.2, R1, Group::Safety, "DMR", Pick::Strongest, 0, 6.25, "licence-free hand-held radios"},
    {"Business radio UHF", 450, 470, ALL, Group::Safety, "DMR", Pick::Strongest, 0, 12.5, "companies, hospitals, security; GMRS / FRS"},
    {"ISM 433 MHz", 433.05, 434.79, R1 | R3, Group::Sensors, "", Pick::None, 0, 25, "sensors, remote controls"},
    {"LTE 600", 617, 652, R2, Group::Mobile, "NR", Pick::Block, 0, 100, "band 71 / n71"},
    {"LTE 700 (US)", 728, 768, R2, Group::Mobile, "LTE", Pick::Block, 0, 100, "bands 12, 13, 14 (FirstNet)"},
    {"5G 700", 758, 803, R1 | R3, Group::Mobile, "NR", Pick::Block, 0, 100, "band n28"},
    {"LTE 800", 791, 821, R1, Group::Mobile, "LTE", Pick::Block, 0, 100, "band 20"},
    {"LTE 850", 869, 894, R2 | R3, Group::Mobile, "LTE", Pick::Block, 0, 100, "bands 5, 26"},
    {"ISM 868 MHz", 863, 870, R1, Group::Sensors, "", Pick::None, 0, 100, "LoRa, alarms, meters"},
    {"ISM 915 MHz", 902, 928, R2 | R3, Group::Sensors, "", Pick::None, 0, 200, "LoRa, meters, tags"},
    {"GSM 850", 869, 894, R2, Group::Mobile, "GSM", Pick::Block, 0, 200, "second generation cells"},
    {"GSM 900", 925, 960, R1 | R3, Group::Mobile, "GSM", Pick::Block, 0, 200, "second generation cells, trains"},
    {"LTE 900", 925, 960, R1 | R3, Group::Mobile, "LTE", Pick::Block, 0, 100, "band 8"},
    {"Aircraft ADS-B", 1088, 1092, ALL, Group::Air, "ADSB", Pick::Fixed, 1090, 1000, "positions of aircraft"},
    {"L band satellites", 1525, 1559, ALL, Group::Space, "", Pick::None, 0, 10, "Inmarsat: distress and weather to ships"},
    {"GPS, Galileo, BeiDou", 1559, 1591, ALL, Group::Space, "GNSS", Pick::Fixed, 1575.42, 1000, "below the noise: only a decoder sees it"},
    {"GLONASS", 1597, 1606, ALL, Group::Space, "", Pick::None, 0, 562.5, "below the noise"},
    {"Iridium", 1616, 1626.5, ALL, Group::Space, "", Pick::None, 0, 41.667, "satellite telephones, bursts"},
    {"Weather satellites L", 1670, 1710, ALL, Group::Space, "", Pick::None, 0, 100, "HRPT, GOES, Meteosat"},
    {"GSM 1800", 1805, 1880, R1 | R3, Group::Mobile, "GSM", Pick::Block, 0, 200, "second generation cells"},
    {"LTE 1800", 1805, 1880, R1 | R3, Group::Mobile, "LTE", Pick::Block, 0, 100, "band 3"},
    {"GSM 1900", 1930, 1990, R2, Group::Mobile, "GSM", Pick::Block, 0, 200, "second generation cells"},
    {"PCS 1900", 1930, 1990, R2, Group::Mobile, "LTE", Pick::Block, 0, 100, "bands 2, 25"},
    {"Starlink direct to cell", 1990, 1995, R2 | R3, Group::Space, "LTE", Pick::Fixed, 1992.5, 100, "satellites that telephones hear"},
    {"LTE, 5G 2100", 2110, 2170, R1 | R3, Group::Mobile, "LTE", Pick::Block, 0, 100, "band 1"},
    {"AWS", 2110, 2200, R2, Group::Mobile, "LTE", Pick::Block, 0, 100, "bands 4, 66"},
    {"S band telemetry", 2200, 2290, ALL, Group::Space, "", Pick::None, 0, 100, "spacecraft telemetry"},
    {"TD-LTE 2300", 2300, 2400, R3, Group::Mobile, "LTE", Pick::Block, 0, 100, "band 40"},
    {"SiriusXM", 2320, 2345, R2, Group::Space, "SDARS", Pick::Fixed, 2330.207, 1, "satellite radio, encrypted: carriers only"},
    {"2.4 GHz", 2400, 2484, ALL, Group::Wifi, "BLE", Pick::Fixed, 2402, 1000, "Wi-Fi, Bluetooth, Zigbee, drones"},
    {"5G, LTE 2500", 2496, 2690, R2, Group::Mobile, "NR", Pick::Block, 0, 100, "bands 41, n41"},
    {"LTE 2600", 2570, 2690, R1 | R3, Group::Mobile, "LTE", Pick::Block, 0, 100, "bands 7, 38"},
    {"5G 3500", 3300, 3800, R1 | R3, Group::Mobile, "NR", Pick::Block, 0, 100, "bands n77, n78"},
    {"5G C band", 3700, 3980, R2, Group::Mobile, "NR", Pick::Block, 0, 100, "band n77"},
    {"5G 4700", 4800, 5000, R3, Group::Mobile, "NR", Pick::Block, 0, 100, "band n79"},
    {"5 GHz Wi-Fi low", 5150, 5350, ALL, Group::Wifi, "", Pick::None, 0, 5000, "Wi-Fi channels 36 to 64"},
    {"5 GHz Wi-Fi middle", 5470, 5725, ALL, Group::Wifi, "", Pick::None, 0, 5000, "Wi-Fi channels 100 to 144"},
    {"5.8 GHz", 5725, 5850, ALL, Group::Wifi, "", Pick::None, 0, 5000, "Wi-Fi 149 to 165, drone video"}};

const double kUsableSpan = 0.75;          // of a spectrum: the filter's edges are left out
const double kSettleSeconds = 0.20;       // after a tuning, before its spectra count
const int kFramesAStep = 4;
const double kStepTimeout = 2.0;          // a receiver that shows nothing: go on
const double kDecodeSeconds = 5, kDecodeHeardSeconds = 7;
const double kNarrowSeconds = 4, kNarrowHeardSeconds = 9;  // a carrier that is not what was hoped: soon left
const double kPagerSeconds = 14;          // pagers are silent most of the time
const double kGnssSeconds = 20;
const double kHoldSweepEvery = 60;        // holding a band with a decoder: look at it again
const double kOverDb = 6;
const double kMinBlockHz = 1e6;
const double kFlatDb = 0.05;
const double kCarrierHz = 20e3;           // about the width of a narrow channel's signal
const std::size_t kCandidates = 8;
const double kWalkHz = 12e6;              // the LTE / 5G decoders' width, a little less
const double kGsmWalkHz = 3.5e6;          // the GSM decoder's
const int kDecodesAVisit = 3;
const double kMinSampleRate = 1e6;
const int kMaxSteps = 200;

double quantile(std::vector<float> v, double q) {
    v.erase(std::remove_if(v.begin(), v.end(), [](float x) { return !std::isfinite(x); }), v.end());
    if (v.empty()) return 0;
    const std::size_t k = static_cast<std::size_t>(q * static_cast<double>(v.size() - 1));
    std::nth_element(v.begin(), v.begin() + static_cast<long>(k), v.end());
    return v[k];
}

double dwell(const Band& b, bool heard) {
    const std::string d = b.decoder;
    if (d == "GNSS") return kGnssSeconds;
    if (b.group == Group::Pager) return kPagerSeconds;
    if (b.group == Group::Safety || b.group == Group::Amateur) return heard ? kNarrowHeardSeconds : kNarrowSeconds;
    return heard ? kDecodeHeardSeconds : kDecodeSeconds;
}

}  // namespace

const char* groupName(Group g) {
    static const char* const kNames[] = {"broadcast", "air", "sea", "safety", "pager", "mobile", "space", "sensors", "Wi-Fi", "amateur"};
    return kNames[static_cast<int>(g)];
}

bool crisisGroup(Group g) {
    return g == Group::Safety || g == Group::Pager || g == Group::Mobile || g == Group::Air || g == Group::Sea;
}

const std::vector<Band>& allBands() {
    static const std::vector<Band> all(kBands, kBands + sizeof kBands / sizeof kBands[0]);
    return all;
}

std::vector<Band> bandsOf(int region) {
    std::vector<Band> v;
    for (std::size_t i = 0; i < allBands().size(); ++i)
        if (region == 0 || (allBands()[i].regions & region)) v.push_back(allBands()[i]);
    return v;
}

std::vector<Block> blocks(const std::vector<float>& db, double lowHz, double stepHz, double minHz) {
    std::vector<Block> out;
    if (db.empty() || !(stepHz > 0)) return out;
    const double floor = quantile(db, 0.1), top = quantile(db, 0.98);
    if (top - floor < kOverDb) return out;
    const double level = floor + std::max(kOverDb / 2, (top - floor) * 0.45);
    std::size_t from = 0;
    bool in = false;
    double sum = 0;
    for (std::size_t i = 0; i <= db.size(); ++i) {
        const bool over = i < db.size() && std::isfinite(db[i]) && db[i] > level;
        if (over && !in) {
            from = i;
            sum = 0;
        }
        if (over) sum += db[i];
        if (!over && in) {
            const double width = static_cast<double>(i - from) * stepHz;
            if (width >= minHz) {
                const Block b = {lowHz + (static_cast<double>(from + i - 1) / 2) * stepHz, width, sum / static_cast<double>(i - from) - floor};
                out.push_back(b);
            }
        }
        in = over;
    }
    std::sort(out.begin(), out.end(), [](const Block& a, const Block& b) { return a.db > b.db; });
    return out;
}

std::vector<Block> carriers(const std::vector<float>& db, double lowHz, double stepHz, double rasterHz, std::size_t most) {
    std::vector<Block> all;
    if (db.empty() || !(stepHz > 0) || !(rasterHz > 0)) return all;
    const double floor = quantile(db, 0.5);
    // The power over a channel's width: its middle, not its highest bin.
    const long half = static_cast<long>(kCarrierHz / 2 / stepHz), n = static_cast<long>(db.size());
    std::vector<double> power(db.size());
    for (long i = 0; i < n; ++i) {
        double sum = 0;
        long used = 0;
        for (long k = std::max(0L, i - half); k <= std::min(n - 1, i + half); ++k)
            if (std::isfinite(db[static_cast<std::size_t>(k)])) {
                sum += std::pow(10.0, db[static_cast<std::size_t>(k)] / 10);
                ++used;
            }
        power[static_cast<std::size_t>(i)] = used ? 10 * std::log10(std::max(1e-30, sum / static_cast<double>(used))) : floor;
    }
    for (std::size_t i = 0; i < db.size(); ++i) {
        if (power[i] < floor + kOverDb) continue;
        // A top, or the middle of a flat one (coarse spectra have steps).
        std::size_t end = i;
        while (end + 1 < db.size() && power[end + 1] > power[i] - kFlatDb && power[end + 1] < power[i] + kFlatDb) ++end;
        const bool top = (i == 0 || power[i - 1] < power[i]) && (end + 1 >= db.size() || power[end + 1] < power[i]);
        const double middle = static_cast<double>(i + end) / 2;
        i = end;
        if (!top) continue;
        const Block b = {std::floor((lowHz + middle * stepHz) / rasterHz + 0.5) * rasterHz, stepHz, power[i] - floor};
        all.push_back(b);
    }
    std::sort(all.begin(), all.end(), [](const Block& a, const Block& b) { return a.db > b.db; });
    std::vector<Block> out;
    for (std::size_t i = 0; i < all.size() && out.size() < most; ++i) {
        bool near = false;
        for (std::size_t k = 0; k < out.size(); ++k) near |= std::fabs(out[k].hz - all[i].hz) < std::max(kCarrierHz, std::max(rasterHz, 2 * stepHz)) * 0.9;
        if (!near) out.push_back(all[i]);
    }
    return out;
}

Observatory::Observatory()
    : region_(0), current_(-1), low_(0), high_(1e12), mode_(Mode::Tour), phase_(Phase::Start), phaseStart_(0), stepStart_(0), sweepRate_(0), span_(0), sweepStep_(0),
      sweepSteps_(1), framesHere_(0), serial_(0), changed_(false), heardHere_(false), crisis_(false), clockKnown_(false), clockFirst_(false), decodesHere_(0), tours_(0), eventsTotal_(0), liveRows_(0) {
    setRegion(0);
}

void Observatory::setRegion(int region) {
    region_ = region;
    const std::vector<Band> list = bandsOf(region);
    std::vector<BandState> next;
    for (std::size_t i = 0; i < list.size(); ++i) {
        BandState s;
        for (std::size_t k = 0; k < bands_.size(); ++k)  // (what is known of a band both regions have stays)
            if (std::string(bands_[k].band.name) == list[i].name) s = bands_[k];
        s.band = list[i];
        next.push_back(s);
    }
    bands_.swap(next);
    current_ = -1;
    phase_ = Phase::Start;
    order_ = Order();
    if (mode_ == Mode::Hold) mode_ = Mode::Tour;
    setReach(low_, high_);
}

void Observatory::setReach(double lowHz, double highHz) {
    low_ = lowHz;
    high_ = highHz;
    for (std::size_t i = 0; i < bands_.size(); ++i) bands_[i].refused = false;
    for (std::size_t i = 0; i < bands_.size(); ++i)
        bands_[i].reachable = bands_[i].band.low * 1e6 >= lowHz && bands_[i].band.high * 1e6 <= highHz;
}

void Observatory::setMode(Mode m) {
    if (m == Mode::Hold && current_ < 0) return;
    if (mode_ == Mode::Pause && m != Mode::Pause) phase_ = Phase::Start;  // (the dial was somebody else's)
    mode_ = m;
}

void Observatory::setCrisis(bool on) {
    crisis_ = on;
    if (on && current_ >= 0 && !crisisGroup(bands_[static_cast<std::size_t>(current_)].band.group)) {
        current_ = -1;
        phase_ = Phase::Start;
        if (mode_ != Mode::Pause) mode_ = Mode::Tour;  // (paused: the dial stays the user's)
    }
}

void Observatory::refused(double now) {
    if (current_ < 0) return;
    bands_[static_cast<std::size_t>(current_)].refused = true;
    if (phase_ == Phase::Decode) begin(mode_ == Mode::Tour ? nextBand() : current_, now);
}

void Observatory::hold(int band) {
    if (band < 0 || band >= static_cast<int>(bands_.size()) || !bands_[static_cast<std::size_t>(band)].reachable) return;
    const bool paused = mode_ == Mode::Pause;
    mode_ = Mode::Hold;
    if (band == current_ && !paused) return;
    current_ = band;
    phase_ = Phase::Start;
}

void Observatory::skip(double now) {
    const int n = following(current_);
    if (n >= 0) begin(n, now);
    if (mode_ == Mode::Pause) mode_ = Mode::Tour;
}

int Observatory::following(int from) const {
    const int n = static_cast<int>(bands_.size());
    for (int k = 1; k <= n; ++k) {
        const int i = (from + k + n) % n;
        const BandState& b = bands_[static_cast<std::size_t>(i)];
        if (b.reachable && (!crisis_ || crisisGroup(b.band.group))) return i;
    }
    return -1;
}

int Observatory::nextBand() {
    if (clockFirst_) {
        clockFirst_ = false;
        return following(-1);
    }
    return following(current_);
}

Order Observatory::make(double hz, bool decode) {
    Order o;
    o.change = true;
    o.hz = hz;
    o.decode = decode;
    o.band = current_;
    if (decode) dec::parseKind(bands_[static_cast<std::size_t>(current_)].band.decoder, o.kind);
    return o;
}

void Observatory::begin(int band, double now) {
    if (band <= current_ && !(band < current_ && bands_[static_cast<std::size_t>(band)].visits == 0)) ++tours_;  // (back to one seen before)
    current_ = band;
    phase_ = Phase::Sweep;
    phaseStart_ = stepStart_ = now;
    sweepStep_ = framesHere_ = 0;
    span_ = 0;  // (measured at the first step)
    heardHere_ = false;
    decodesHere_ = 0;
    sum_.assign(BandState::kBins, 0.0);
    count_.assign(BandState::kBins, 0);
    top_.assign(BandState::kBins, -std::numeric_limits<float>::infinity());
    changed_ = true;
}

Order Observatory::step(double now, double sampleRate) {
    if (bands_.empty() || mode_ == Mode::Pause || !(sampleRate > 0)) return Order();
    if (current_ < 0) {
        int first = following(-1);
        if (first < 0) return Order();
        for (std::size_t i = 0; i < bands_.size() && !clockKnown_ && !clockFirst_; ++i)
            if (bands_[i].reachable && std::string(bands_[i].band.decoder) == "LTE" && bands_[i].band.pick == Pick::Block) {
                first = static_cast<int>(i);
                clockFirst_ = true;
            }
        begin(first, now);
        tours_ = 0;
    } else if (phase_ == Phase::Start) {
        begin(current_, now);
    }
    const BandState& b = bands_[static_cast<std::size_t>(current_)];
    if (phase_ == Phase::Sweep) {
        const double low = b.band.low * 1e6, width = (b.band.high - b.band.low) * 1e6;
        if (span_ <= 0 || std::fabs(sampleRate - sweepRate_) > 1) {  // (the rate moved: the steps are other ones)
            sweepRate_ = sampleRate;
            sweepStep_ = framesHere_ = 0;
            stepStart_ = now;
            changed_ = true;
            span_ = std::max(kMinSampleRate, sampleRate) * kUsableSpan;
            sweepSteps_ = std::min(kMaxSteps, std::max(1, static_cast<int>(std::ceil(width / span_))));
        }
        if (framesHere_ >= kFramesAStep || now - stepStart_ > kStepTimeout || now < stepStart_) {
            ++sweepStep_;
            framesHere_ = 0;
            stepStart_ = now;
            changed_ = true;
        }
        if (sweepStep_ >= sweepSteps_) {
            finishSweep(now);
            if (!startDecode(now)) {
                if (mode_ == Mode::Tour) begin(nextBand(), now);
                else begin(current_, now);
                return step(now, sampleRate);
            }
        } else if (changed_) {
            changed_ = false;
            order_ = make(low + width * (sweepStep_ + 0.5) / sweepSteps_, false);
            return order_;
        }
    }
    if (phase_ == Phase::Decode) {
        if (changed_) {
            changed_ = false;
            return order_;
        }
        const double time = mode_ == Mode::Hold ? std::max(kHoldSweepEvery, dwell(b.band, heardHere_)) : dwell(b.band, heardHere_);
        if (now - phaseStart_ >= time || now < phaseStart_) {
            // a wide band: a few carriers a visit
            if (b.band.pick != Pick::Fixed && ++decodesHere_ < kDecodesAVisit && startDecode(now)) {
                changed_ = false;
                return order_;
            }
            begin(mode_ == Mode::Hold ? current_ : nextBand(), now);
            if (mode_ == Mode::Hold) --tours_;
            return step(now, sampleRate);
        }
    }
    Order same = order_;
    same.change = false;
    return same;
}

void Observatory::spectrum(double now, const std::vector<float>& db, double centerHz, double spanHz, unsigned serial) {
    if (current_ < 0 || mode_ == Mode::Pause || phase_ == Phase::Start || db.empty() || !(spanHz > 0) || !std::isfinite(centerHz) || serial == serial_ ||
        now - (phase_ == Phase::Sweep ? stepStart_ : phaseStart_) < kSettleSeconds)
        return;
    if (std::fabs(centerHz - order_.hz) > spanHz / 2) return;  // (still the last tuning)
    serial_ = serial;
    const bool sweep = phase_ == Phase::Sweep;
    if (sweep) ++framesHere_;
    BandState& s = bands_[static_cast<std::size_t>(current_)];
    const Band& b = s.band;
    if (s.live.size() != BandState::kBins) s.live.assign(BandState::kBins, std::numeric_limits<float>::quiet_NaN());
    ++liveRows_;
    const double low = b.low * 1e6, step = (b.high - b.low) * 1e6 / static_cast<double>(BandState::kBins);
    const double from = centerHz - spanHz * kUsableSpan / 2, to = centerHz + spanHz * kUsableSpan / 2, bin = spanHz / static_cast<double>(db.size());
    for (std::size_t i = 0; i < BandState::kBins; ++i) {
        const double a = low + static_cast<double>(i) * step, z = a + step;
        if (z <= from || a >= to) continue;
        // the highest bin of the cell: a narrow line keeps its height
        // (bin k is centred k bins above the span's low end: DC is bin size / 2)
        const long first = std::max(0L, static_cast<long>(std::floor((std::max(a, from) - centerHz + spanHz / 2) / bin + 0.5)));
        const long last = std::min(static_cast<long>(db.size()) - 1, std::max(first, static_cast<long>(std::ceil((std::min(z, to) - centerHz + spanHz / 2) / bin + 0.5)) - 1));
        float v = -std::numeric_limits<float>::infinity();
        for (long k = first; k <= last; ++k)
            if (std::isfinite(db[static_cast<std::size_t>(k)])) v = std::max(v, db[static_cast<std::size_t>(k)]);
        if (!std::isfinite(v)) continue;
        s.live[i] = v;
        if (!sweep) continue;
        sum_[i] += v;
        ++count_[i];
        top_[i] = std::max(top_[i], v);
    }
}

void Observatory::finishSweep(double now) {
    BandState& b = bands_[static_cast<std::size_t>(current_)];
    std::vector<float> average(BandState::kBins, std::numeric_limits<float>::quiet_NaN()), highest = average;
    bool any = false;
    for (std::size_t i = 0; i < BandState::kBins; ++i)
        if (count_[i]) {
            average[i] = static_cast<float>(sum_[i] / count_[i]);
            highest[i] = top_[i];
            any = true;
        }
    if (!any) return;
    // (a step between two tunings' edges: the neighbour's value)
    for (std::size_t i = 1; i < average.size(); ++i)
        if (!std::isfinite(average[i])) {
            average[i] = average[i - 1];
            highest[i] = highest[i - 1];
        }
    for (std::size_t i = average.size() - 1; i-- > 0;)
        if (!std::isfinite(average[i])) {
            average[i] = average[i + 1];
            highest[i] = highest[i + 1];
        }
    b.average.swap(average);
    b.highest.swap(highest);
    b.history.push_front(b.average);
    if (b.history.size() > BandState::kHistory) b.history.pop_back();
    b.visited = now;
    b.visits++;
    b.floorDb = quantile(b.average, 0.2);
    const std::size_t peak = static_cast<std::size_t>(std::max_element(b.average.begin(), b.average.end()) - b.average.begin());
    const double low = b.band.low * 1e6, step = (b.band.high - b.band.low) * 1e6 / static_cast<double>(BandState::kBins);
    b.peakDb = b.average[peak];
    b.peakHz = low + (static_cast<double>(peak) + 0.5) * step;
    std::size_t over = 0;
    for (std::size_t i = 0; i < b.average.size(); ++i) over += b.average[i] > b.floorDb + kOverDb;
    b.occupied = static_cast<double>(over) / static_cast<double>(b.average.size());
    b.found = b.band.pick == Pick::Block ? blocks(b.average, low + step / 2, step, kMinBlockHz)
                                         : carriers(b.average, low + step / 2, step, b.band.rasterKhz * 1e3, kCandidates);
}

bool Observatory::startDecode(double now) {
    BandState& b = bands_[static_cast<std::size_t>(current_)];
    dec::Kind kind;
    if (b.refused || b.band.pick == Pick::None || !dec::parseKind(b.band.decoder, kind)) return false;
    double hz = b.band.fixed * 1e6;
    if (b.band.pick != Pick::Fixed) {
        if (b.band.pick == Pick::Block) {
            // The decoder finds the carriers inside its own width: walk the band.
            const double low = b.band.low * 1e6, width = (b.band.high - b.band.low) * 1e6;
            const std::size_t steps = static_cast<std::size_t>(std::max(1.0, std::ceil(width / (kind == dec::Kind::Gsm ? kGsmWalkHz : kWalkHz))));
            const double raster = b.band.rasterKhz * 1e3;
            hz = std::floor((low + width * (static_cast<double>(b.next++ % steps) + 0.5) / static_cast<double>(steps)) / raster + 0.5) * raster;
        } else {
            if (b.found.empty()) return false;
            hz = b.found[b.next++ % b.found.size()].hz;
        }
    } else if (kind == dec::Kind::Ble) {
        static const double kChannels[] = {2402e6, 2426e6, 2480e6};
        hz = kChannels[b.next++ % 3];
    } else if (kind == dec::Kind::Sdars) {
        static const double kCarriers[] = {2322.293e6, 2330.207e6, 2333.465e6, 2335.305e6, 2342.205e6, 2344.045e6};
        hz = kCarriers[b.next++ % 6];
    }
    order_ = make(hz, true);
    phase_ = Phase::Decode;
    phaseStart_ = now;
    heardHere_ = false;
    changed_ = true;
    return true;
}

void Observatory::heard(double now, unsigned long long count) {
    if (current_ < 0 || !count) return;
    BandState& b = bands_[static_cast<std::size_t>(current_)];
    b.heard += count;
    b.lastHeard = now;
    heardHere_ = true;
}

bool Observatory::event(double now, Group g, const std::string& key, const std::string& text, bool urgent) {
    if (keys_.size() >= kMaxKeys) keys_.clear();
    if (!keys_.insert(key).second) return false;
    const Event e = {now, g, text, urgent};
    events_.push_front(e);
    ++eventsTotal_;
    if (events_.size() > kMaxEvents) events_.pop_back();
    return true;
}

double Observatory::progress(double now) const {
    if (current_ < 0 || phase_ == Phase::Start) return 0;
    if (phase_ == Phase::Sweep) return std::min(1.0, (sweepStep_ + framesHere_ / static_cast<double>(kFramesAStep)) / std::max(1, sweepSteps_));
    const Band& b = bands_[static_cast<std::size_t>(current_)].band;
    const double time = mode_ == Mode::Hold ? std::max(kHoldSweepEvery, dwell(b, heardHere_)) : dwell(b, heardHere_);
    return std::max(0.0, std::min(1.0, (now - phaseStart_) / time));
}

std::vector<Occupancy> channels24(const BandState& b) {
    std::vector<Occupancy> out;
    if (b.average.empty()) return out;
    struct Set { const char* name; int first, last; double base, step, width; };
    static const Set kSets[] = {{"Wi-Fi ", 1, 13, 2407, 5, 16}, {"Zigbee ", 11, 26, 2350, 5, 2}};
    const double step = (b.band.high - b.band.low) / static_cast<double>(b.average.size());
    for (std::size_t s = 0; s < 2; ++s)
        for (int c = kSets[s].first; c <= kSets[s].last; ++c) {
            const double mid = kSets[s].base + kSets[s].step * c;
            double sum = 0;
            int n = 0;
            for (std::size_t i = 0; i < b.average.size(); ++i) {
                const double f = b.band.low + (static_cast<double>(i) + 0.5) * step;
                if (std::fabs(f - mid) > kSets[s].width / 2) continue;
                sum += b.average[i];
                ++n;
            }
            const Occupancy o = {kSets[s].name + std::to_string(c), n ? std::max(0.0, sum / n - b.floorDb) : 0};
            out.push_back(o);
        }
    static const double kBle[3] = {2402, 2426, 2480};
    for (int k = 0; k < 3; ++k) {
        const std::size_t i = static_cast<std::size_t>(std::max(0.0, std::min(static_cast<double>(b.average.size()) - 1, (kBle[k] - b.band.low) / step)));
        const Occupancy o = {"BLE " + std::to_string(37 + k), std::max(0.0, b.average[i] - b.floorDb)};
        out.push_back(o);
    }
    return out;
}

}  // namespace obs
}  // namespace app
