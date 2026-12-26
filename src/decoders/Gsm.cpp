// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Gsm.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See Gsm.h.
// ============================================================================
#include "Gsm.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "Lte.h"  // mobileNetworkName

namespace dec {

namespace {

const double kFreshSeconds = 6;
const std::size_t kMaxText = 64 * 1024;  // not taken yet: more is not kept
const std::size_t kMaxKept = 24;         // messages of a cell
const int kWidths = 3;
const std::size_t kBlock = 16384;

std::string network(const gsm::Info& i) {
    const std::string name = mobileNetworkName(i.mcc, i.mnc);
    return i.mcc + "-" + i.mnc + (name.empty() ? "" : " " + name);
}

std::string line(const gsm::Cell& c) {
    char b[160];
    std::snprintf(b, sizeof b, "GSM %.1f MHz ARFCN %d BSIC %d%d, SNR %.0f dB, %+.1f kHz", c.hz / 1e6, c.channel, c.ncc, c.bcc, c.snrDb, c.offsetHz / 1e3);
    std::string s = b;
    if (c.haveInfo) {
        s += ", " + network(c.info) + ", area " + std::to_string(c.info.area);
        if (c.info.cell >= 0) s += ", cell " + std::to_string(c.info.cell);
        if (c.info.barred) s += ", barred";
    }
    return s + "\n";
}

bool sameArea(const gsm::Info& a, const gsm::Info& b) {
    return a.mcc == b.mcc && a.mnc == b.mnc && a.area == b.area && (a.cell < 0 || b.cell < 0 || a.cell == b.cell);
}

}  // namespace

const double GsmDecoder::kBlockSeconds = 1.2;

// The receiver's centre goes between two channels: its DC then hurts neither.
InputSpec GsmDecoder::inputAt(double dialHz, int width) {
    const double rate = 16 * gsm::kSymbolRate / (1 << width);
    const double centre = (std::floor(dialHz / gsm::kRasterHz + 0.5) + 0.5) * gsm::kRasterHz;
    return iqInput(centre, rate * gsm::kUsable, rate, kBlock, true);
}

bool GsmDecoder::narrower() {
    if (width_ + 1 >= kWidths) return false;
    ++width_;
    return true;
}

GsmDecoder::GsmDecoder()
    : timestamp_(0), rate_(0), center_(0), width_(0), synchronous_(false), cancel_(false), stop_(false), busy_(false), generation_(0), view_(std::make_shared<gsm::View>()) {
    job_.rate = job_.hz = job_.when = 0;
    job_.generation = 0;
    rx_.setCancel(&cancel_);
    thread_ = std::thread(&GsmDecoder::work, this);
}

GsmDecoder::~GsmDecoder() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
        cancel_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

void GsmDecoder::reset() {
    fill_.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    if (busy_) cancel_ = true;
    work_ = gsm::View();
    view_ = std::make_shared<gsm::View>();
    text_.clear();
}

void GsmDecoder::process(const float*, std::size_t, double) {}

void GsmDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double) {
    if (rate != rate_ || centerHz != center_) {
        std::lock_guard<std::mutex> lock(mutex_);  // (status() reads them)
        rate_ = rate;
        center_ = centerHz;
        fill_.clear();
    }
    if (!gsm::Receiver::rateOk(rate)) return;
    const std::size_t want = static_cast<std::size_t>(kBlockSeconds * rate);
    while (n) {
        if (fill_.empty() && !synchronous_) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (busy_) return;
        }
        const std::size_t take = std::min(n, want - fill_.size());
        fill_.insert(fill_.end(), iq, iq + take);
        iq += take;
        n -= take;
        if (fill_.size() < want) return;
        Job job;
        job.block.swap(fill_);
        job.rate = rate;
        job.hz = centerHz;
        job.when = timestamp_;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            job.generation = generation_;
            if (!synchronous_) {
                std::swap(job_, job);
                busy_ = true;
            }
        }
        if (synchronous_) search(job);
        else wake_.notify_all();
    }
}

void GsmDecoder::work() {
    for (;;) {
        Job job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            while (!stop_ && !busy_) wake_.wait(lock);
            if (stop_) return;
            std::swap(job, job_);
            cancel_ = job.generation != generation_;
        }
        search(job);
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
        cancel_ = stop_;
    }
}

void GsmDecoder::search(const Job& job) {
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    std::vector<gsm::Cell> found = rx_.search(job.block.data(), job.block.size(), job.rate, job.hz);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_ || job.generation != generation_) return;
    ++work_.serial;
    ++work_.searches;
    work_.searchMs = ms;
    std::sort(found.begin(), found.end(), [](const gsm::Cell& a, const gsm::Cell& b) { return a.snrDb > b.snrDb; });
    for (std::size_t i = found.size(); i-- > 0;) merge(found[i], job.when);
    if (!found.empty()) work_.last = job.when;
    view_ = std::make_shared<gsm::View>(work_);
}

// Puts the cell first in the list, with what was known of it.
void GsmDecoder::merge(const gsm::Cell& c, double when) {
    work_.blocks += static_cast<unsigned long long>(c.blocks);
    std::vector<gsm::CellView>& cells = work_.cells;
    std::size_t at = 0;
    while (at < cells.size() && !(cells[at].cell.ncc == c.ncc && cells[at].cell.bcc == c.bcc && std::fabs(cells[at].cell.hz - c.hz) < gsm::kRasterHz / 2)) ++at;
    gsm::CellView v;
    v.first = when;
    bool news = at == cells.size();
    if (!news) {
        v = cells[at];
        cells.erase(cells.begin() + static_cast<long>(at));
    } else if (cells.size() >= gsm::View::kMaxCells)
        cells.pop_back();  // (the one not heard for the longest)
    const gsm::Cell before = v.cell;
    v.cell = c;
    const bool other = c.haveInfo && before.haveInfo && !sameArea(c.info, before.info);
    news = news || other || (c.haveInfo && !before.haveInfo) || (c.info.cell >= 0 && before.info.cell < 0);
    if (!other) {  // (else another cell has taken the channel and the colour)
        if (before.haveInfo && !c.haveInfo) v.cell.info = before.info;
        else if (before.haveInfo && c.info.cell < 0) v.cell.info.cell = before.info.cell;
        v.cell.haveInfo = c.haveInfo || before.haveInfo;
        std::vector<gsm::Message> all;
        for (std::size_t i = 0; i < before.messages.size(); ++i) {
            bool again = false;
            for (std::size_t k = 0; k < c.messages.size(); ++k) again |= c.messages[k][2] == before.messages[i][2];
            if (!again) all.push_back(before.messages[i]);
        }
        all.insert(all.end(), c.messages.begin(), c.messages.end());
        std::sort(all.begin(), all.end(), [](const gsm::Message& a, const gsm::Message& b) { return std::string(gsm::messageName(a)) < gsm::messageName(b); });
        if (all.size() > kMaxKept) all.resize(kMaxKept);
        v.cell.messages.swap(all);
    }
    v.last = when;
    ++v.hits;
    if (news && text_.size() < kMaxText) text_ += line(v.cell);
    cells.insert(cells.begin(), v);
}

void GsmDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

std::shared_ptr<const gsm::View> GsmDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

Status GsmDecoder::status() const {
    Status s;
    s.mode = "GSM";
    std::shared_ptr<const gsm::View> v;
    double rate, center;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        v = view_;
        rate = rate_;
        center = center_;
    }
    if (rate > 0 && !gsm::Receiver::rateOk(rate)) {
        s.info = "needs 4.333, 2.167 or 1.083 MS/s";
        return s;
    }
    int here = 0;
    const gsm::Cell* best = 0;
    for (std::size_t i = 0; i < v->cells.size(); ++i) {
        const gsm::CellView& c = v->cells[i];
        if (std::fabs(c.cell.hz - center) > rate / 2 || timestamp_ - c.last > kFreshSeconds) continue;
        ++here;
        if (!best || c.cell.snrDb > best->snrDb) best = &c.cell;
    }
    if (!best) {
        s.info = v->searches ? "no cell here" : "listening";
        return s;
    }
    s.signal = true;
    s.locked = best->haveInfo;
    s.snrDb = best->snrDb;
    const int all = best->blocks + best->blocksBad;
    s.quality = all ? static_cast<double>(best->blocks) / all : 0;
    s.info = std::to_string(here) + (here == 1 ? " cell" : " cells");
    if (best->haveInfo) s.info += ", " + network(best->info);
    return s;
}

}  // namespace dec
