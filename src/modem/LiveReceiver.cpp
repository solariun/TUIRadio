// ============================================================================
//  VARA-Modem - a sound-card and SDR data modem for amateur radio, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/modem/LiveReceiver.cpp
//  Layer:  Modem (VARA HF live receive)
//
//  What this file does
//  -------------------
//  LiveReceiver.h: a worker that runs decodeAll() on a sliding window and
//  reports each event once on the stream's clock.
// ============================================================================
#include "LiveReceiver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "VaraTx.h"
#include "decoders/vara/Vara.h"
#include "decoders/vara/VaraDsp.h"
#include "decoders/vara/VaraFsk.h"

namespace modem {

using namespace dec::vara;

namespace {

double nowUnix() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string signatureOf(const Event& e) {
    if (!e.bytes.empty()) {
        std::string s;
        char buf[4];
        for (std::size_t i = 0; i < e.bytes.size(); ++i) {
            std::snprintf(buf, sizeof buf, "%02x", e.bytes[i]);
            s += buf;
        }
        return s;
    }
    return e.text.substr(0, e.text.find('\n'));
}

}  // namespace

LiveReceiver::Config::Config() : window(8), hop(2), hold(2) {
    options.haveSeeds = true;
    options.tableSeed = kTableSeed;
    options.whiteSeed = kWhiteSeed;
}

LiveReceiver::LiveReceiver()
    : quit_(false), running_(false), flushing_(false), busy_(false), wallClock0_(0), bufferStart_(0), sinceLook_(0), lastLearn_(-1e9),
      seedLevel_(0), table_(0), white_(0), seeds_(false) {}

LiveReceiver::~LiveReceiver() { stop(); }

bool LiveReceiver::configure(const Config& c, std::string& error) {
    if (!(c.window >= 6 && c.window <= 60)) {
        error = "the window is from 6 to 60 seconds (a VARA frame lasts up to 5.3 s)";
        return false;
    }
    if (!(c.hop >= 0.5 && c.hop <= c.window / 2)) {
        error = "the hop is from 0.5 s to half the window";
        return false;
    }
    if (!(c.hold >= 0 && c.hold <= c.window / 2)) {
        error = "the hold is from 0 to half the window";
        return false;
    }
    if (!checkOptions(c.options, error)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_) {
        error = "stop the receiver first";
        return false;
    }
    config_ = c;
    return true;
}

void LiveReceiver::setHandler(Handler h) {
    std::lock_guard<std::mutex> lock(mutex_);
    handler_ = h;
}

void LiveReceiver::setLookHandler(LookHandler h) {
    std::lock_guard<std::mutex> lock(mutex_);
    lookHandler_ = h;
}

void LiveReceiver::setPhrases(std::shared_ptr<const Phrases> p) {
    std::lock_guard<std::mutex> lock(mutex_);
    phrases_ = p;
}

void LiveReceiver::start(double wallClock) {
    stop();
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = false;
    running_ = true;
    flushing_ = false;
    wallClock0_ = wallClock > 0 ? wallClock : nowUnix();
    stats_ = LiveStats();
    incoming_.clear();
    buffer_.clear();
    bufferStart_ = 0;
    sinceLook_ = 0;
    lastLearn_ = -1e9;
    seedHits_.clear();
    seedLevel_ = 0;
    reported_.clear();
    seeds_ = config_.options.haveSeeds;
    table_ = config_.options.tableSeed;
    white_ = config_.options.whiteSeed;
    stats_.seedsKnown = seeds_;
    stats_.tableSeed = table_;
    stats_.whiteSeed = white_;
    thread_ = std::thread(&LiveReceiver::worker, this);
}

void LiveReceiver::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_ && !thread_.joinable()) return;
        quit_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
}

bool LiveReceiver::running() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return running_;
}

LiveStats LiveReceiver::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void LiveReceiver::push(const float* audio, std::size_t n, double rate) {
    if (!audio || n == 0 || !(rate > 0)) return;
    std::vector<float> in;
    if (std::fabs(rate - kRate) < 0.5) in.assign(audio, audio + n);
    else in = to48k(std::vector<float>(audio, audio + n), static_cast<int>(rate + 0.5));
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) return;
    incoming_.insert(incoming_.end(), in.begin(), in.end());
    // The worker more than two windows behind: the oldest audio goes (counted; the clock keeps time).
    const std::size_t limit = static_cast<std::size_t>(2 * config_.window * kRate);
    if (incoming_.size() > limit) {
        const std::size_t drop = incoming_.size() - limit;
        incoming_.erase(incoming_.begin(), incoming_.begin() + static_cast<long>(drop));
        ++stats_.dropped;
        stats_.heardSeconds += drop / kRate;  // (the stream's clock counts it)
        bufferStart_ = -1;                     // a gap: the worker starts its window again
    }
    if (incoming_.size() >= static_cast<std::size_t>(config_.hop * kRate)) wake_.notify_one();
}

void LiveReceiver::flush() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!running_) return;
    flushing_ = true;
    wake_.notify_one();
    done_.wait(lock, [this]() { return !flushing_ || quit_; });
}

void LiveReceiver::worker() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!quit_) {
        const std::size_t want = static_cast<std::size_t>(config_.hop * kRate);
        wake_.wait(lock, [this, want]() { return quit_ || flushing_ || incoming_.size() >= want; });
        if (quit_) break;
        const bool final = flushing_;
        std::vector<float> piece;
        piece.swap(incoming_);
        if (bufferStart_ < 0) {  // a gap (audio dropped): start the window again after it
            buffer_.clear();
            bufferStart_ = stats_.heardSeconds;
        }
        stats_.heardSeconds += piece.size() / kRate;
        busy_ = true;
        lock.unlock();
        buffer_.insert(buffer_.end(), piece.begin(), piece.end());
        sinceLook_ += piece.size() / kRate;
        try {
            look(final);
        } catch (const std::exception&) {
            // (out of memory, say): this look is lost, not the receiver
        }
        lock.lock();
        busy_ = false;
        if (final) {
            flushing_ = false;
            done_.notify_all();
        }
    }
    flushing_ = false;
    done_.notify_all();
}

bool LiveReceiver::seen(const Event& e) {
    const std::string sig = signatureOf(e);
    for (std::size_t i = 0; i < reported_.size(); ++i)
        if (reported_[i].kind == e.kind && reported_[i].signature == sig && std::fabs(reported_[i].at - e.when) < 1.5) return true;
    Reported r = {e.kind, sig, e.when};
    reported_.push_back(r);
    while (!reported_.empty() && reported_.front().at < e.when - 4 * config_.window) reported_.pop_front();
    return false;
}

void LiveReceiver::look(bool final) {
    const Config& c = config_;  // (configure() refuses while running)
    const double bufferEnd = bufferStart_ + buffer_.size() / kRate;
    std::shared_ptr<const Phrases> phrases;
    Handler handler;
    LookHandler lookHandler;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        phrases = phrases_;
        handler = handler_;
        lookHandler = lookHandler_;
    }
    if (!phrases && !c.settingsFolder.empty()) {
        phrases = phrasesFor(c.options, [](const std::string&) {}, c.settingsFolder);
        std::lock_guard<std::mutex> lock(mutex_);
        phrases_ = phrases;
    }
    if (!seeds_) {
        // Learning: keep up to a minute, try once there are two windows.
        const std::size_t keep = static_cast<std::size_t>(60 * kRate);
        if (buffer_.size() > keep) {
            const std::size_t drop = buffer_.size() - keep;
            buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(drop));
            bufferStart_ += drop / kRate;
        }
        if (buffer_.size() < static_cast<std::size_t>(2 * c.window * kRate) && !final) return;
        if (bufferEnd - lastLearn_ < std::max(6.0, c.hop) && !final) return;
        lastLearn_ = bufferEnd;
        std::uint32_t t = 0, w = 0;
        SeedSearch search;
        const auto l0 = std::chrono::steady_clock::now();
        const bool learned = learnSeeds(buffer_, [](const std::string&) {}, t, w, &search);
        seedHits_ = search.hits;
        seedLevel_ = search.level;
        if (!learned) {
            if (lookHandler) {
                Look lk;
                lk.window = &buffer_;
                lk.start = bufferStart_;
                lk.seedHits = seedHits_.empty() ? 0 : &seedHits_;
                lk.seedLevel = seedLevel_;
                lk.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - l0).count();
                lookHandler(lk);
            }
            return;
        }
        seeds_ = true;
        table_ = t;
        white_ = w;
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.seedsKnown = true;
        stats_.tableSeed = t;
        stats_.whiteSeed = w;
        // (falls through: the whole minute kept is decoded once)
    }
    if (sinceLook_ < c.hop && !final) return;
    sinceLook_ = 0;
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<Event> events = decodeAll(buffer_, c.options, table_, white_, phrases.get());
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::vector<Heard> out;
    for (std::size_t i = 0; i < events.size(); ++i) {
        Event e = events[i];
        e.when += bufferStart_;
        // control frames (and what is read from them) wait until `hold` seconds were heard after them
        const bool waits = e.kind == "control" || e.kind == "broadcast" || e.kind == "message";
        if (waits && !final && e.when + e.span > bufferEnd - c.hold) continue;
        // a frame still arriving (the code can fill in its end): reported from the look that has all of it
        if (!final && e.when + e.span > bufferEnd + 0.05) continue;
        if (seen(e)) continue;
        Heard h;
        h.event = e;
        h.at = e.when;
        h.wallClock = wallClock0_ + e.when;
        out.push_back(h);
    }
    // keep one window (what is older was examined in enough looks to be whole)
    const std::size_t keep = static_cast<std::size_t>(c.window * kRate);
    if (buffer_.size() > keep) {
        const std::size_t drop = buffer_.size() - keep;
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(drop));
        bufferStart_ += drop / kRate;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++stats_.looks;
        stats_.lastLookMs = ms;
        stats_.behind = ms > c.hop * 1000;
        stats_.reported += static_cast<unsigned>(out.size());
    }
    if (handler)
        for (std::size_t i = 0; i < out.size(); ++i) handler(out[i]);
    if (lookHandler) {
        Look lk;
        lk.window = &buffer_;
        lk.start = bufferStart_;
        lk.seedsKnown = true;
        lk.seedHits = seedHits_.empty() ? 0 : &seedHits_;
        lk.seedLevel = seedLevel_;
        lk.ms = ms;
        lk.events = static_cast<unsigned>(out.size());
        lookHandler(lk);
    }
}

}  // namespace modem
