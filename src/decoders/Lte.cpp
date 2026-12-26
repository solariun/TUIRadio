// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Lte.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See Lte.h.  Networks: ITU-T E.212 (public lists), the ones most used.
// ============================================================================
#include "Lte.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace dec {

namespace {

const double kRates[] = {15.36e6, 7.68e6, 3.84e6, 1.92e6};
const double kBands[] = {13.3e6, 6.6e6, 3.3e6, 1.4e6};
const int kRateCount = 4;
const std::size_t kBlock = 16384;
const double kFreshSeconds = 5;
const int kSurveyEvery = 12;           // searches
const double kSurveyMinRate = 3e6;     // (at 1.92 MS/s only one carrier fits)
const double kSameCarrierHz = 50e3;

struct Network { const char* mcc; const char* mnc; const char* name; };
const Network kNetworks[] = {
    {"204", "04", "Vodafone NL"}, {"204", "08", "KPN"}, {"204", "16", "Odido"}, {"204", "20", "Odido"},
    {"206", "01", "Proximus"}, {"206", "10", "Orange BE"}, {"206", "20", "Base"}, {"208", "01", "Orange FR"},
    {"208", "10", "SFR"}, {"208", "15", "Free"}, {"208", "20", "Bouygues"}, {"214", "01", "Vodafone ES"},
    {"214", "03", "Orange ES"}, {"214", "04", "Yoigo"}, {"214", "07", "Movistar"}, {"222", "01", "TIM"},
    {"222", "10", "Vodafone IT"}, {"222", "50", "Iliad"}, {"222", "88", "WindTre"}, {"226", "01", "Vodafone RO"},
    {"226", "10", "Orange RO"}, {"228", "01", "Swisscom"}, {"228", "02", "Sunrise"}, {"228", "03", "Salt"},
    {"230", "01", "T-Mobile CZ"}, {"230", "02", "O2 CZ"}, {"230", "03", "Vodafone CZ"}, {"232", "01", "A1"},
    {"232", "03", "Magenta"}, {"232", "05", "Drei"}, {"234", "10", "O2 UK"}, {"234", "15", "Vodafone UK"},
    {"234", "20", "Three UK"}, {"234", "30", "EE"}, {"234", "33", "EE"}, {"238", "01", "TDC"},
    {"238", "02", "Telenor DK"}, {"238", "20", "Telia DK"}, {"240", "01", "Telia SE"}, {"240", "02", "3 SE"},
    {"240", "07", "Tele2"}, {"240", "08", "Telenor SE"}, {"242", "01", "Telenor"}, {"242", "02", "Telia NO"},
    {"244", "05", "Elisa"}, {"244", "12", "DNA"}, {"244", "91", "Telia FI"}, {"255", "01", "Vodafone UA"},
    {"255", "03", "Kyivstar"}, {"255", "06", "lifecell"}, {"260", "01", "Plus"}, {"260", "02", "T-Mobile PL"},
    {"260", "03", "Orange PL"}, {"260", "06", "Play"}, {"262", "01", "Telekom"}, {"262", "02", "Vodafone DE"},
    {"262", "03", "O2 DE"}, {"262", "23", "1&1"}, {"268", "01", "Vodafone PT"}, {"268", "03", "NOS"},
    {"268", "06", "MEO"}, {"272", "01", "Vodafone IE"}, {"272", "02", "Three IE"}, {"272", "03", "eir"},
    {"286", "01", "Turkcell"}, {"286", "02", "Vodafone TR"}, {"302", "220", "Telus"}, {"302", "610", "Bell"},
    {"302", "720", "Rogers"}, {"310", "260", "T-Mobile US"}, {"310", "410", "AT&T"}, {"310", "830", "Starlink direct to cell"},
    {"311", "480", "Verizon"}, {"312", "190", "Starlink direct to cell"}, {"313", "100", "FirstNet"}, {"334", "020", "Telcel"},
    {"334", "050", "AT&T MX"}, {"404", "10", "Airtel IN"}, {"404", "20", "Vi"}, {"405", "840", "Jio"},
    {"440", "10", "NTT docomo"}, {"440", "11", "Rakuten"}, {"440", "20", "SoftBank"}, {"440", "51", "KDDI au"},
    {"450", "05", "SK Telecom"}, {"450", "06", "LG U+"}, {"450", "08", "KT"}, {"460", "00", "China Mobile"},
    {"460", "01", "China Unicom"}, {"460", "11", "China Telecom"}, {"466", "92", "Chunghwa"}, {"502", "12", "Maxis"},
    {"505", "01", "Telstra"}, {"505", "02", "Optus"}, {"505", "03", "Vodafone AU"}, {"510", "10", "Telkomsel"},
    {"515", "02", "Globe"}, {"515", "03", "Smart"}, {"520", "03", "AIS"}, {"520", "04", "True"},
    {"525", "01", "Singtel"}, {"530", "01", "One NZ"}, {"530", "05", "Spark"}, {"655", "01", "Vodacom"},
    {"655", "10", "MTN"}, {"722", "070", "Movistar AR"}, {"722", "310", "Claro AR"}, {"722", "34", "Personal"},
    {"724", "03", "TIM BR"}, {"724", "04", "TIM BR"}, {"724", "05", "Claro BR"}, {"724", "06", "Vivo"},
    {"724", "10", "Vivo"}, {"724", "11", "Vivo"}, {"724", "31", "Oi"}, {"730", "01", "Entel CL"},
    {"732", "101", "Claro CO"}, {"716", "10", "Claro PE"}};

struct Country { const char* mcc; const char* name; };
const Country kCountries[] = {
    {"202", "Greece"}, {"204", "Netherlands"}, {"206", "Belgium"}, {"208", "France"}, {"214", "Spain"}, {"216", "Hungary"},
    {"219", "Croatia"}, {"220", "Serbia"}, {"222", "Italy"}, {"226", "Romania"}, {"228", "Switzerland"}, {"230", "Czechia"},
    {"231", "Slovakia"}, {"232", "Austria"}, {"234", "United Kingdom"}, {"235", "United Kingdom"}, {"238", "Denmark"},
    {"240", "Sweden"}, {"242", "Norway"}, {"244", "Finland"}, {"246", "Lithuania"}, {"247", "Latvia"}, {"248", "Estonia"},
    {"250", "Russia"}, {"255", "Ukraine"}, {"260", "Poland"}, {"262", "Germany"}, {"268", "Portugal"}, {"270", "Luxembourg"},
    {"272", "Ireland"}, {"274", "Iceland"}, {"284", "Bulgaria"}, {"286", "Turkey"}, {"293", "Slovenia"}, {"302", "Canada"},
    {"310", "United States"}, {"311", "United States"}, {"312", "United States"}, {"313", "United States"}, {"334", "Mexico"},
    {"404", "India"}, {"405", "India"}, {"440", "Japan"}, {"441", "Japan"}, {"450", "South Korea"}, {"460", "China"},
    {"466", "Taiwan"}, {"502", "Malaysia"}, {"505", "Australia"}, {"510", "Indonesia"}, {"515", "Philippines"},
    {"520", "Thailand"}, {"525", "Singapore"}, {"530", "New Zealand"}, {"602", "Egypt"}, {"621", "Nigeria"}, {"631", "Angola"},
    {"639", "Kenya"}, {"643", "Mozambique"}, {"655", "South Africa"}, {"716", "Peru"}, {"722", "Argentina"}, {"724", "Brazil"},
    {"730", "Chile"}, {"732", "Colombia"}};

struct Band { int band; double low, high; };  // the downlink, MHz (TS 36.101)
const Band kLteBands[] = {{1, 2110, 2170}, {2, 1930, 1990}, {25, 1990, 1995}, {3, 1805, 1880}, {4, 2110, 2155}, {66, 2110, 2200},
                          {7, 2620, 2690}, {5, 869, 894}, {8, 925, 960}, {20, 791, 821}, {28, 758, 803}, {12, 729, 746},
                          {13, 746, 756}, {14, 758, 768}, {17, 734, 746}, {71, 617, 652}, {26, 859, 894}, {30, 2350, 2360},
                          {32, 1452, 1496}, {38, 2570, 2620}, {39, 1880, 1920}, {40, 2300, 2400}, {41, 2496, 2690},
                          {42, 3400, 3600}, {43, 3600, 3800}, {87, 420, 425}, {72, 461, 466}, {31, 462.5, 467.5}};

}  // namespace

const double LteDecoder::kBlockSeconds = 0.2;

std::string mobileNetworkName(const std::string& mcc, const std::string& mnc) {
    for (std::size_t i = 0; i < sizeof kNetworks / sizeof kNetworks[0]; ++i)
        if (mcc == kNetworks[i].mcc && mnc == kNetworks[i].mnc) return kNetworks[i].name;
    return "";
}
std::string mobileCountry(const std::string& mcc) {
    for (std::size_t i = 0; i < sizeof kCountries / sizeof kCountries[0]; ++i)
        if (mcc == kCountries[i].mcc) return kCountries[i].name;
    return "";
}
int lteBandAt(double hz) {
    for (std::size_t i = 0; i < sizeof kLteBands / sizeof kLteBands[0]; ++i)
        if (hz >= kLteBands[i].low * 1e6 && hz <= kLteBands[i].high * 1e6) return kLteBands[i].band;
    return 0;
}
bool isDirectToCell(double hz, const std::string& mcc, const std::string& mnc) {
    if ((mcc == "310" && mnc == "830") || (mcc == "312" && mnc == "190")) return true;
    return mcc.empty() && hz > 1990e6 && hz < 1995e6;
}

LteDecoder::LteDecoder()
    : timestamp_(0), rate_(0), dial_(0), width_(0), synchronous_(false), surveyedHz_(0), surveyedRate_(0), sinceSurvey_(0), stop_(false), busy_(false), jobRate_(0), jobHz_(0), jobWhen_(0), generation_(0),
      view_(std::make_shared<LteView>()) {
    thread_ = std::thread(&LteDecoder::work, this);
}

LteDecoder::~LteDecoder() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

void LteDecoder::reset() {
    fill_.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    work_ = LteView();
    view_ = std::make_shared<LteView>();
    text_.clear();
}

void LteDecoder::process(const float*, std::size_t, double) {}

InputSpec LteDecoder::input(double dialHz) const { return iqInput(dialHz, kBands[width_], kRates[width_], kBlock, true); }

bool LteDecoder::narrower() {
    if (width_ + 1 >= kRateCount) return false;
    ++width_;
    return true;
}

void LteDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double, double dialHz) {
    if (rate != rate_ || dialHz != dial_) {
        rate_ = rate;
        dial_ = dialHz;
        fill_.clear();
    }
    bool known = false;
    for (int i = 0; i < kRateCount; ++i) known |= std::fabs(rate - kRates[i]) < 1;
    if (!known) return;
    const std::size_t want = static_cast<std::size_t>(kBlockSeconds * rate);
    while (n) {
        if (fill_.empty() && !synchronous_) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (busy_) return;
        }
        const std::size_t take = std::min(n, want - fill_.size());
        for (std::size_t i = 0; i < take; ++i)
            fill_.push_back(std::isfinite(iq[i].real()) && std::isfinite(iq[i].imag()) ? iq[i] : lte::Cf());
        iq += take;
        n -= take;
        if (fill_.size() < want) return;
        if (synchronous_) {
            search(fill_, rate, dialHz, timestamp_);
            fill_.clear();
            continue;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            job_.swap(fill_);
            jobRate_ = rate;
            jobHz_ = dialHz;
            jobWhen_ = timestamp_;
            busy_ = true;
        }
        fill_.clear();
        wake_.notify_all();
        return;
    }
}

void LteDecoder::work() {
    std::vector<lte::Cf> block;
    for (;;) {
        double rate, hz, when;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            while (!stop_ && !busy_) wake_.wait(lock);
            if (stop_) return;
            block.swap(job_);
            rate = jobRate_;
            hz = jobHz_;
            when = jobWhen_;
        }
        search(block, rate, hz, when);
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
    }
}

void LteDecoder::search(const std::vector<lte::Cf>& block, double rate, double hz, double when) {
    unsigned generation;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        generation = generation_;
    }
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    // Which carriers there are: looked for on a new dial and now and then.
    const bool fresh = hz != surveyedHz_ || rate != surveyedRate_;
    const bool survey = rate > kSurveyMinRate && (fresh || ++sinceSurvey_ >= kSurveyEvery);
    if (fresh) carriers_.assign(1, 0.0);
    if (survey) {
        const std::vector<double> more = rx_.survey(&block[0], block.size(), rate, hz);
        for (std::size_t i = 0; i < more.size(); ++i) {
            bool known = false;
            for (std::size_t k = 0; k < carriers_.size(); ++k) known |= std::fabs(carriers_[k] - more[i]) < kSameCarrierHz;
            if (!known) carriers_.push_back(more[i]);
        }
        sinceSurvey_ = 0;
    }
    surveyedHz_ = hz;
    surveyedRate_ = rate;
    std::vector<lte::Cell> found;
    std::vector<double> foundHz, proven(1, 0.0);
    for (std::size_t i = 0; i < carriers_.size(); ++i) {
        const double offset = carriers_[i];
        if (offset != 0) lte::Receiver::moved(&block[0], block.size(), rate, offset, moved_);
        const std::vector<lte::Cell> here = rx_.search(offset != 0 ? &moved_[0] : &block[0], block.size(), rate, hz + offset);
        if (!here.empty() && offset != 0) proven.push_back(offset);
        found.insert(found.end(), here.begin(), here.end());
        foundHz.resize(found.size(), hz + offset);
    }
    if (survey) carriers_.swap(proven);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();

    std::lock_guard<std::mutex> lock(mutex_);
    if (generation != generation_) return;
    work_.serial++;
    work_.searches++;
    work_.searchMs = ms;
    work_.hz = hz;
    work_.rate = rate;
    double best = -1e9;
    for (std::size_t i = 0; i < found.size(); ++i) {
        const lte::Cell& c = found[i];
        work_.last = when;
        work_.mibs += c.haveMib;
        work_.sib1s += c.haveSib1;
        LteCellView* v = 0;
        for (std::size_t k = 0; k < work_.cells.size(); ++k)
            if (work_.cells[k].cell.id == c.id && std::fabs(work_.cells[k].hz - foundHz[i]) < kSameCarrierHz) v = &work_.cells[k];
        const bool newCell = !v;
        if (newCell) {
            if (work_.cells.size() >= LteView::kMaxCells) {  // the one not heard for the longest makes room
                std::size_t oldest = 0;
                for (std::size_t k = 1; k < work_.cells.size(); ++k)
                    if (work_.cells[k].last < work_.cells[oldest].last) oldest = k;
                work_.cells.erase(work_.cells.begin() + static_cast<long>(oldest));
            }
            work_.cells.push_back(LteCellView());
            v = &work_.cells.back();
            v->first = when;
            v->hz = foundHz[i];
        }
        const lte::Cell before = v->cell;
        v->cell = c;
        if (!c.haveMib && before.haveMib) {
            v->cell.haveMib = true;
            v->cell.prb = before.prb;
            v->cell.ports = before.ports;
        }
        const bool news = c.haveSib1 && !before.haveSib1;
        if (!c.haveSib1 && before.haveSib1) {
            v->cell.haveSib1 = true;
            v->cell.sib1 = before.sib1;
            v->cell.sib1Bytes = before.sib1Bytes;
        }
        v->last = when;
        v->hits++;
        v->levels.push_back(static_cast<float>(c.snrDb));
        if (v->levels.size() > LteView::kMaxLevels) v->levels.erase(v->levels.begin());
        if (c.haveSib1 && !c.sib1.networks.empty()) {
            const lte::Plmn& p = c.sib1.networks[0];
            const std::string name = mobileNetworkName(p.mcc, p.mnc), country = mobileCountry(p.mcc);
            v->network = p.mcc + "-" + p.mnc + (name.empty() ? country.empty() ? "" : " " + country : " " + name);
        }
        if (c.haveMib && c.snrDb > best && !c.points.empty()) {
            best = c.snrDb;
            work_.points = c.points;
        }
        if (newCell || news) {
            char b[200];
            std::snprintf(b, sizeof b, "LTE %.1f MHz cell %d %s, SNR %.0f dB, %+.1f kHz", foundHz[i] / 1e6, c.id, c.tdd ? "TDD" : "FDD", c.snrDb, c.offsetHz / 1e3);
            std::string line = b;
            if (c.haveMib) line += ", " + std::to_string(c.prb) + " blocks, " + std::to_string(c.ports) + " antennas";
            if (c.haveSib1) {
                const lte::Plmn p = c.sib1.networks[0];
                if (isDirectToCell(foundHz[i], p.mcc, p.mnc))
                    std::snprintf(b, sizeof b, ", %s, satellite %u beam %u", v->network.c_str(), c.sib1.cellIdentity >> 8, c.sib1.cellIdentity & 0xFF);
                else
                    std::snprintf(b, sizeof b, ", %s, area %d, station %u cell %u", v->network.c_str(), c.sib1.areaCode, c.sib1.cellIdentity >> 8, c.sib1.cellIdentity & 0xFF);
                line += b;
            }
            text_ += line + "\n";
        }
    }
    std::sort(work_.cells.begin(), work_.cells.end(), [hz, rate](const LteCellView& a, const LteCellView& b) {
        const bool here = std::fabs(a.hz - hz) < rate / 2, there = std::fabs(b.hz - hz) < rate / 2;
        return here != there ? here : a.cell.snrDb > b.cell.snrDb;
    });
    view_ = std::make_shared<LteView>(work_);
}

void LteDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

std::shared_ptr<const LteView> LteDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

Status LteDecoder::status() const {
    Status s;
    const std::shared_ptr<const LteView> v = view();
    s.mode = "LTE";
    int here = 0;
    const LteCellView* best = 0;
    for (std::size_t i = 0; i < v->cells.size(); ++i)
        if (std::fabs(v->cells[i].hz - dial_) < rate_ / 2 && timestamp_ - v->cells[i].last < kFreshSeconds) {
            ++here;
            if (!best) best = &v->cells[i];
        }
    s.signal = here > 0;
    if (best) {
        s.locked = best->cell.haveMib;
        s.snrDb = best->cell.snrDb;
        s.quality = best->cell.coherence;
        s.info = std::to_string(here) + (here == 1 ? " cell" : " cells") + (best->network.empty() ? "" : ", " + best->network);
    } else {
        s.info = v->searches ? "no cell here" : "listening";
    }
    return s;
}

}  // namespace dec
