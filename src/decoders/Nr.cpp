// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Nr.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See Nr.h.
// ============================================================================
#include "Nr.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "Lte.h"  // mobileNetworkName

namespace dec {

namespace {

const double kFreshSeconds = 5;
const double kSameCellHz = 60e3;
const std::size_t kMaxText = 64 * 1024;  // not taken yet: more is not kept

std::string line(const nr::Cell& c) {
    char b[200];
    std::snprintf(b, sizeof b, "5G %.2f MHz %d kHz cell %d beam %d, SNR %.0f dB, %+.1f kHz", c.ssbHz / 1e6, c.scsKHz, c.id, c.blockIndex, c.snrDb, c.offsetHz / 1e3);
    std::string s = b;
    if (c.haveMib) s += std::string(c.mib.barred ? ", barred" : "") + ", " + nr::sib1StateText(c.sib1State);
    for (std::size_t i = 0; c.haveSib1 && i < c.sib1.access.size(); ++i) {
        const nr::Access& a = c.sib1.access[i];
        for (std::size_t p = 0; p < a.networks.size(); ++p) {
            const std::string name = mobileNetworkName(a.networks[p].mcc, a.networks[p].mnc);
            s += ", " + a.networks[p].mcc + "-" + a.networks[p].mnc + (name.empty() ? "" : " " + name);
        }
        if (a.haveArea) s += ", area " + std::to_string(a.areaCode);
        s += ", cell identity " + std::to_string(a.cellIdentity);
    }
    return s + "\n";
}

}  // namespace

const double NrDecoder::kBlockSeconds = 0.1;

NrDecoder::NrDecoder()
    : timestamp_(0), rate_(0), center_(0), synchronous_(false), cancel_(false), stop_(false), busy_(false), generation_(0), view_(std::make_shared<nr::View>()) {
    job_.hz = job_.when = 0;
    job_.generation = 0;
    rx_.setCancel(&cancel_);
    thread_ = std::thread(&NrDecoder::work, this);
}

NrDecoder::~NrDecoder() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
        cancel_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

void NrDecoder::reset() {
    fill_.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    if (busy_) cancel_ = true;
    work_ = nr::View();
    view_ = std::make_shared<nr::View>();
    text_.clear();
}

void NrDecoder::process(const float*, std::size_t, double) {}

void NrDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double) {
    if (rate != rate_ || centerHz != center_) {
        std::lock_guard<std::mutex> lock(mutex_);  // (status() reads them)
        rate_ = rate;
        center_ = centerHz;
        fill_.clear();
    }
    if (!(std::fabs(rate - nr::kRate) < 1)) return;
    const std::size_t want = static_cast<std::size_t>(kBlockSeconds * nr::kRate);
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

void NrDecoder::work() {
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

void NrDecoder::search(const Job& job) {
    const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    std::vector<nr::Cell> found = rx_.search(job.block.data(), job.block.size(), nr::kRate, job.hz);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_ || job.generation != generation_) return;
    ++work_.serial;
    ++work_.searches;
    work_.searchMs = ms;
    std::sort(found.begin(), found.end(), [](const nr::Cell& a, const nr::Cell& b) { return a.snrDb > b.snrDb; });
    for (std::size_t i = found.size(); i-- > 0;) merge(found[i], job.when);
    if (!found.empty()) work_.last = job.when;
    view_ = std::make_shared<nr::View>(work_);
}

// Puts the cell first in the list, with what was known of it.
void NrDecoder::merge(const nr::Cell& c, double when) {
    work_.mibs += c.haveMib;
    work_.sib1s += c.haveSib1;
    std::vector<nr::CellView>& cells = work_.cells;
    std::size_t at = 0;
    while (at < cells.size() && !(cells[at].cell.id == c.id && cells[at].cell.scsKHz == c.scsKHz && std::fabs(cells[at].cell.ssbHz - c.ssbHz) < kSameCellHz)) ++at;
    nr::CellView v;
    v.first = when;
    bool news = at == cells.size();
    if (!news) {
        v = cells[at];
        cells.erase(cells.begin() + static_cast<long>(at));
        news = (c.haveMib && !v.cell.haveMib) || (c.haveSib1 && !v.cell.haveSib1);
    } else if (cells.size() >= nr::View::kMaxCells)
        cells.pop_back();  // (the one not heard for the longest)
    const nr::Cell before = v.cell;
    v.cell = c;
    if (!c.haveMib && before.haveMib) {
        v.cell.haveMib = true;
        v.cell.mib = before.mib;
        v.cell.sib1State = before.sib1State;
    }
    if (!c.haveSib1 && before.haveSib1) {
        v.cell.haveSib1 = true;
        v.cell.sib1State = before.sib1State;
        v.cell.sib1 = before.sib1;
        v.cell.sib1Bytes = before.sib1Bytes;
    }
    v.last = when;
    ++v.hits;
    if (news && text_.size() < kMaxText) text_ += line(v.cell);
    cells.insert(cells.begin(), v);
}

void NrDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

std::shared_ptr<const nr::View> NrDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

Status NrDecoder::status() const {
    Status s;
    s.mode = "5G NR";
    std::shared_ptr<const nr::View> v;
    double rate, center;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        v = view_;
        rate = rate_;
        center = center_;
    }
    if (rate > 0 && !(std::fabs(rate - nr::kRate) < 1)) {
        s.info = "needs 15.36 MS/s";
        return s;
    }
    int here = 0;
    const nr::Cell* best = 0;
    for (std::size_t i = 0; i < v->cells.size(); ++i) {
        const nr::CellView& c = v->cells[i];
        if (std::fabs(c.cell.ssbHz - center) > nr::kRate / 2 || timestamp_ - c.last > kFreshSeconds) continue;
        ++here;
        if (!best || c.cell.snrDb > best->snrDb) best = &c.cell;
    }
    if (!best) {
        s.info = v->searches ? "no cell here" : "listening";
        return s;
    }
    s.signal = true;
    s.locked = best->haveMib;
    s.snrDb = best->snrDb;
    s.quality = std::max(0.0, std::min(1.0, best->coherence));
    s.info = std::to_string(here) + (here == 1 ? " cell" : " cells");
    if (best->haveSib1) {
        const nr::Plmn& p = best->sib1.networks[0];
        const std::string name = mobileNetworkName(p.mcc, p.mnc);
        s.info += ", " + p.mcc + "-" + p.mnc + (name.empty() ? "" : " " + name);
    }
    return s;
}

}  // namespace dec
