// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/IcomSource.cpp
//  Layer:  Application
//
//  What this file does
//  -------------------
//  The ICOM receiver (IcomSource.h): one worker thread reads the serial port
//  (USB) and asks the radio for its frequency, mode and S-meter; the sound
//  arrives on the transport's own thread and goes into the sample queue in
//  20 ms blocks.
// ============================================================================
#include "IcomSource.h"

#include "../icom/AudioInput.h"
#include "../icom/Civ.h"
#include "../icom/IcomLan.h"
#include "../icom/Serial.h"
#include "SafeText.h"
#include "Store.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <sys/stat.h>
#include <thread>

namespace app {

std::string icomProfilesPath() { return Store::directory() + "/icom.ini"; }

std::string icomModeToName(unsigned char code) {
    switch (code) {
        case icom::ModeLsb: return "LSB";
        case icom::ModeUsb: return "USB";
        case icom::ModeAm: return "AM";
        case icom::ModeCw:
        case icom::ModeCwR: return "CW";
        case icom::ModeRtty:
        case icom::ModeRttyR: return "USB";  // (TUIRadio has no RTTY demodulator: the sound is the same)
        case icom::ModeFm: return "NFM";
        case icom::ModeWfm: return "WFM";
        default: return std::string();
    }
}

int icomModeFromName(const std::string& name) {
    if (name == "LSB") return icom::ModeLsb;
    if (name == "USB" || name == "DSB" || name == "RAW") return icom::ModeUsb;
    if (name == "AM" || name == "SAM") return icom::ModeAm;
    if (name == "CW") return icom::ModeCw;
    if (name == "NFM") return icom::ModeFm;
    if (name == "WFM") return icom::ModeWfm;
    return -1;
}

namespace {

double steadyNow() {
    using namespace std::chrono;
    return duration_cast<duration<double> >(steady_clock::now().time_since_epoch()).count();
}

class IcomSourceImpl : public Source {
public:
    explicit IcomSourceImpl(const icom::Profile& p)
        : profile_(p), running_(false), address_(p.address()), rate_(p.network ? p.rate : 48000), dial_(0), mode_(-1), meterDbm_(NAN),
          changedHz_(0), opened_(false), setAt_(-1e9), lastAudioAt_(0), heard_(false), tuner_(0), tuneAt_(-1e9), scopeAt_(-1e9), scopeNew_(false), scopeNext_(0) {
        if (rate_ != 8000 && rate_ != 16000 && rate_ != 24000) rate_ = 48000;
        queue_.setMaxBlocks(200);
    }
    ~IcomSourceImpl() { stop(); }

    bool start(std::string& error) {
        stop();
        parser_.clear();
        block_.clear();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            lastError_.clear();
            outgoing_.clear();
            changedHz_ = 0;
            changedMode_.clear();
        }
        meterDbm_ = NAN;
        address_ = profile_.address();
        heard_ = false;
        scopeAt_ = -1e9;
        scopeNext_ = 0;
        ref_ = NAN;
        origRef_ = NAN;
        stopping_ = false;
        spanSeen_ = 0;
        zeroFrac_ = 0;
        clipFrac_ = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            scopeNew_ = false;
        }
        if (profile_.network) {
            lan_.reset(new icom::IcomLan);
            lan_->onCiv = [this](const unsigned char* b, std::size_t n) { civIn(b, n); };
            lan_->onAudio = [this](const short* pcm, std::size_t n, int) { audioIn(pcm, n); };
            icom::IcomLan::Settings s;
            s.host = profile_.host;
            s.controlPort = profile_.port;
            s.user = profile_.user;
            s.password = profile_.password;
            s.sampleRate = rate_;
            // The first time, wait for the radio (the user hears why it failed);
            // a reconnect returns at once (Radio's watch holds its lock meanwhile,
            // and retries if no sound comes).
            if (!lan_->start(s, error) || (!opened_ && !lan_->waitStreaming(12000, error))) {
                lan_->stop();
                lan_.reset();
                return false;
            }
            // The radio says its own CI-V address: that one, unless the profile
            // sets one (the model's default can be another model's: an IC-7300
            // profile on an IC-7300MK2, 0x94 against its 0xB6).
            if (!profile_.civ && lan_->civAddress()) address_ = lan_->civAddress();
            std::lock_guard<std::mutex> lock(mutex_);
            radioName_ = lan_->radioName();
        } else {
            serial_.reset(new icom::Serial);
            if (!serial_->open(profile_.serial, profile_.baud, error)) {
                serial_.reset();
                error = "ICOM " + profile_.name + ": " + error;
                return false;
            }
            mic_.reset(new icom::AudioInput);
            mic_->onAudio = [this](const short* pcm, std::size_t n) { audioIn(pcm, n); };
            std::string audioId = profile_.audio;
            if (audioId.empty()) audioId = icom::guessRadioInput(icom::audioInputs());
            if (!mic_->open(audioId, rate_, error)) {
                mic_.reset();
                serial_.reset();
                error = "ICOM " + profile_.name + ": " + error;
                return false;
            }
            const icom::Model* m = icom::modelByName(profile_.model);
            std::lock_guard<std::mutex> lock(mutex_);
            radioName_ = m ? m->name : std::string();
        }
        lastAudioAt_ = steadyNow();
        opened_ = true;
        running_ = true;
        thread_ = std::thread(&IcomSourceImpl::work, this);
        // The radio's dial before the first block (so the display starts right).
        for (int i = 0; i < 30 && dial_ <= 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return true;
    }

    void stop() {
        // The scope's REF level as the radio had it (TUIRadio moved it to see
        // the noise floor); work() stops moving it first, or it would raise it
        // again from the restored level's empty sweeps.
        stopping_ = true;
        if (running_ && std::isfinite(origRef_.load()) && std::isfinite(ref_.load()) && std::fabs(origRef_ - ref_) > 0.1) {
            sendRef(origRef_);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        running_ = false;
        if (thread_.joinable()) thread_.join();
        if (lan_) lan_->stop();
        if (mic_) mic_->close();
        lan_.reset();
        mic_.reset();
        serial_.reset();
    }

    std::string name() const {
        const std::string radio = radioName();
        std::string n = "ICOM " + (radio.empty() ? profile_.name : radio) + " (" +
                        (profile_.network ? "network " + profile_.host : std::string("USB")) + ")";
        const double m = meterDbm_;
        if (std::isfinite(m)) n += " " + sUnits(m);
        return n;
    }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) { return hz == rate_; }
    double centerFrequency() const { return dial_; }
    bool setCenterFrequency(double hz) {
        if (!(hz > 0)) return false;
        dial_ = hz;
        setAt_ = steadyNow();
        send(icom::CmdSetFreq, icom::freqToBcd(hz));
        return true;
    }
    bool setGain(double) { return false; }
    std::vector<double> gains() const { return std::vector<double>(); }
    double maxFrequency() const {
        const std::string radio = radioName();
        const icom::Model* m = icom::modelByName(radio.empty() ? profile_.model : radio);
        return m ? m->maxHz : 3.0e9;
    }
    std::string lastError() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastError_;
    }
    std::string deviceId() const { return "icom:" + profile_.name; }

    bool audioSource() const { return true; }
    bool setRadioMode(const std::string& name) {
        const int code = icomModeFromName(name);
        if (code < 0) return false;
        mode_ = code;
        send(icom::CmdSetMode, std::vector<unsigned char>(1, static_cast<unsigned char>(code)));
        return true;
    }
    bool hasTuner() const { return true; }  // (a radio without an ATU answers NG: tunerState -1)
    bool startTuner() {
        if (!running_) return false;
        tuneAt_ = steadyNow();
        swrThisTune_ = false;
        tuner_ = 1;
        std::vector<unsigned char> d;
        d.push_back(0x01);
        d.push_back(0x02);
        send(icom::CmdTuner, d);
        return true;
    }
    int tunerState() const { return tuner_; }
    double swr() const { return swr_; }
    // The IC-7300's (and most ICOM scopes') centre-mode widths: +-2.5 kHz .. +-500 kHz.
    std::vector<double> scopeSpans() const {
        const double k[] = {5e3, 10e3, 20e3, 50e3, 100e3, 200e3, 500e3, 1e6};
        return std::vector<double>(k, k + sizeof k / sizeof k[0]);
    }
    double scopeSpan() const { return wantSpan_; }
    bool setScopeSpan(double hz) {
        const std::vector<double> ok = scopeSpans();
        bool listed = false;
        for (std::size_t i = 0; i < ok.size(); ++i) listed = listed || std::fabs(ok[i] - hz) < 1;
        if (!listed) return false;
        if (std::fabs(hz - wantSpan_) < 1) return true;
        wantSpan_ = hz;
        if (running_ && heard_) sendSpan();
        return true;
    }
    bool takeScope(ScopeFrame& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!scopeNew_) return false;
        scopeNew_ = false;
        out = scope_;
        return true;
    }
    bool takeRadioChange(double& hz, std::string& mode) {
        std::lock_guard<std::mutex> lock(mutex_);
        hz = changedHz_;
        mode = changedMode_;
        changedHz_ = 0;
        changedMode_.clear();
        return hz > 0 || !mode.empty();
    }

private:
    std::string radioName() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return radioName_;
    }
    static std::string sUnits(double dbm) {
        char b[32];
        if (dbm <= -73.5) std::snprintf(b, sizeof b, "S%d", static_cast<int>(std::max(0.0, std::floor((dbm + 127 + 3) / 6))));
        else std::snprintf(b, sizeof b, "S9+%d", static_cast<int>(std::floor((dbm + 73) / 10 + 0.5) * 10));
        return b;
    }

    void send(unsigned char cmd, const std::vector<unsigned char>& data = std::vector<unsigned char>()) {
        const std::vector<unsigned char> f = icom::civFrame(address_, icom::kController, cmd, data);
        if (lan_) {
            lan_->sendCiv(f);
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            if (outgoing_.size() < 64) outgoing_.push_back(f);
        }
    }

    // CI-V from the radio (the LAN's thread, or work()).
    void civIn(const unsigned char* b, std::size_t n) {
        std::vector<icom::CivFrame> frames;
        parser_.feed(b, n, frames);
        for (std::size_t i = 0; i < frames.size(); ++i) {
            const icom::CivFrame& f = frames[i];
            if (f.from == icom::kController) continue;  // (USB: our own frames echoed by the CI-V bus)
            if (f.to != icom::kController && f.to != 0x00) continue;
            if (!address_) address_ = f.from;  // (the first radio heard)
            if (f.from != address_) continue;
            heard_ = true;
            if ((f.cmd == icom::CmdFreqTransceive || f.cmd == icom::CmdReadFreq) && f.data.size() >= 4) {
                double hz = 0;
                if (!icom::bcdToFreq(&f.data[0], std::min<std::size_t>(5, f.data.size()), hz) || hz <= 0) continue;
                // A reply that crossed our own tuning on the way is not the radio's dial turning.
                if (steadyNow() - setAt_ < 0.8) continue;
                if (std::fabs(hz - dial_) >= 1) {  // (also the first report: the display follows the radio)
                    dial_ = hz;
                    std::lock_guard<std::mutex> lock(mutex_);
                    changedHz_ = hz;
                }
            } else if ((f.cmd == icom::CmdModeTransceive || f.cmd == icom::CmdReadMode) && !f.data.empty()) {
                const int m = f.data[0];
                if (m != mode_) {
                    mode_ = m;
                    const std::string name = icomModeToName(static_cast<unsigned char>(m));
                    if (!name.empty()) {
                        std::lock_guard<std::mutex> lock(mutex_);
                        changedMode_ = name;
                    }
                }
            } else if (f.cmd == icom::CmdMeter && f.data.size() >= 3 && f.data[0] == 0x02) {
                meterDbm_ = icom::meterToDbm(icom::bcdToInt(&f.data[1], 2));
            } else if (f.cmd == icom::CmdMeter && f.data.size() >= 3 && f.data[0] == 0x12) {
                const int r = icom::bcdToInt(&f.data[1], 2);
                // (only transmitting means anything: 0 is also what the radio says
                // before and after the carrier, so it never replaces a reading;
                // a reading above 0 counts even when it comes just after the
                // TUNE ended, since 15 12 is only asked while tuning)
                if (r > 0 || (r == 0 && tuner_ == 1 && !swrThisTune_)) {
                    swr_ = icom::meterToSwr(r);
                    swrThisTune_ = swrThisTune_ || r > 0;
                }
            } else if (f.cmd == icom::CmdTuner && f.data.size() >= 2 && f.data[0] == 0x01) {
                // (the first second after a start: the radio may still say "on" before it begins)
                if (f.data[1] == 0x02) tuner_ = 1;
                else if (tuner_ == 1 && steadyNow() - tuneAt_ > 1.0) tuner_ = 0;
            } else if (f.cmd == icom::CmdNg && tuner_ == 1 && steadyNow() - tuneAt_ < 1.0) {
                tuner_ = -1;  // (refused: no ATU, or it cannot tune here)
            } else if (f.cmd == icom::CmdScope && f.data.size() >= 4 && f.data[0] == 0x00) {
                scopeIn(f.data);
            } else if (f.cmd == icom::CmdScope && f.data.size() >= 5 && f.data[0] == 0x19) {
                // REF level: 27 19 00 <dB, 2 BCD digits> <hundredths, 2 BCD digits> <00 + / 01 ->
                const int whole = icom::bcdToInt(&f.data[2], 1), hundredths = icom::bcdToInt(&f.data[3], 1);
                if (whole >= 0 && hundredths >= 0) {
                    const double r = (whole + hundredths / 100.0) * (f.data[4] ? -1 : 1);
                    if (!std::isfinite(origRef_.load())) origRef_ = r;  // (the radio's own, put back at the end)
                    ref_ = r;
                }
            } else if (f.cmd == icom::CmdReadId && f.data.size() >= 2 && f.data[0] == 0x00) {
                if (!address_) address_ = f.data[1];
            }
        }
    }

    // The scope's REF level (-20 .. +20 dB, 0.5 dB steps): 27 19 00 <dB> <hundredths> <sign>.
    void sendRef(double dB) {
        dB = std::max(-20.0, std::min(20.0, std::floor(dB * 2 + 0.5) / 2));
        const double a = std::fabs(dB);
        const int whole = static_cast<int>(a), hundredths = static_cast<int>((a - whole) * 100 + 0.5);
        std::vector<unsigned char> d(1, 0x19);
        d.push_back(0x00);
        d.push_back(static_cast<unsigned char>(((whole / 10) << 4) | (whole % 10)));
        d.push_back(static_cast<unsigned char>(((hundredths / 10) << 4) | (hundredths % 10)));
        d.push_back(dB < 0 ? 0x01 : 0x00);
        send(icom::CmdScope, d);
        ref_ = dB;
    }

    // The scope's width: 27 15 00 and the half span (5 BCD bytes).
    void sendSpan() {
        std::vector<unsigned char> span(1, 0x15);
        span.push_back(0x00);  // (main)
        const std::vector<unsigned char> bcd = icom::freqToBcd(wantSpan_ / 2);
        span.insert(span.end(), bcd.begin(), bcd.end());
        send(icom::CmdScope, span);
    }

    // The band scope's waveform, CI-V 27 00: [main/sub] [piece] [of pieces]
    // (BCD), the first piece then [00 centre / 01 fixed] [frequency, 5 BCD]
    // [half span, or the upper edge: 5 BCD] [out of range], and the levels
    // (0 .. 0xA0) after it and in the pieces that follow.  USB sends a
    // sweep in 11 pieces (the first only the header), the network in one.
    void scopeIn(const std::vector<unsigned char>& d) {
        const int piece = icom::bcdToInt(&d[2], 1), pieces = icom::bcdToInt(&d[3], 1);
        std::size_t at = 4;
        if (piece == 1) {
            if (d.size() < 16) return;
            double f1 = 0, f2 = 0;
            if (!icom::bcdToFreq(&d[5], 5, f1) || !icom::bcdToFreq(&d[10], 5, f2)) return;
            if (d[4] == 0x00) {  // centre: f2 is the half span
                scopeCenter_ = f1;
                scopeSpan_ = 2 * f2;
            } else {  // fixed: the edges
                scopeCenter_ = (f1 + f2) / 2;
                scopeSpan_ = f2 - f1;
            }
            scopeLevels_.clear();
            scopeNext_ = 1;
            at = 16;
        } else if (piece != scopeNext_ + 1) {
            scopeNext_ = 0;  // (a piece lost: wait for the next sweep)
            return;
        } else {
            scopeNext_ = piece;
        }
        if (scopeNext_ == 0) return;
        for (std::size_t i = at; i < d.size(); ++i) scopeLevels_.push_back(std::min(160, static_cast<int>(d[i])));
        if (piece >= pieces && !scopeLevels_.empty() && scopeSpan_ > 0) {
            // 0 .. 160 is the radio's screen height (about 80 dB): dB down from its top.
            std::lock_guard<std::mutex> lock(mutex_);
            scope_.centerHz = scopeCenter_;
            scope_.spanHz = scopeSpan_;
            spanSeen_ = scopeSpan_;
            scope_.db.resize(scopeLevels_.size());
            // (about 2 levels a dB: the REF level taken out, so moving it leaves the signals where they are)
            const double ref = std::isfinite(ref_.load()) ? ref_.load() : 0.0;
            std::size_t zeros = 0, clipped = 0;
            for (std::size_t i = 0; i < scopeLevels_.size(); ++i) {
                scope_.db[i] = static_cast<float>(scopeLevels_[i] * 0.5 - 100 - ref);
                zeros += scopeLevels_[i] == 0;
                clipped += scopeLevels_[i] >= 160;
            }
            zeroFrac_ = static_cast<double>(zeros) / scopeLevels_.size();
            clipFrac_ = static_cast<double>(clipped) / scopeLevels_.size();
            scopeNew_ = true;
            scopeNext_ = 0;
            scopeAt_ = steadyNow();
        }
    }

    // Sound (the transport's thread): 20 ms blocks of 16-bit little-endian.
    void audioIn(const short* pcm, std::size_t n) {
        const std::size_t want = static_cast<std::size_t>(rate_ / 50) * 2;
        for (std::size_t i = 0; i < n; ++i) {
            block_.push_back(static_cast<std::uint8_t>(pcm[i] & 0xFF));
            block_.push_back(static_cast<std::uint8_t>((pcm[i] >> 8) & 0xFF));
            if (block_.size() >= want) {
                queue_.push(&block_[0], block_.size());
                block_.clear();
            }
        }
        lastAudioAt_ = steadyNow();
    }

    void work() {
        unsigned char buf[512];
        double lastMeter = 0, lastPoll = 0, askedAt = -1, lastTunerPoll = 0, scopeAskedAt = -1e9, lastRef = 0, lastFix = 0;
        std::size_t scan = 0;  // the next model address tried
        const double startedAt = steadyNow();
        const std::vector<icom::Model>& known = icom::models();
        while (running_) {
            if (serial_) {
                const int n = serial_->read(buf, sizeof buf, 25);
                if (n < 0) {
                    fail("the serial port went away (cable unplugged?)");
                    break;
                }
                if (n > 0) civIn(buf, static_cast<std::size_t>(n));
                std::vector<std::vector<unsigned char> > out;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    out.swap(outgoing_);
                }
                for (std::size_t i = 0; i < out.size(); ++i) serial_->write(out[i]);
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
                if (lan_ && lan_->state() == icom::IcomLan::State::Failed) {
                    fail(lan_->message());
                    break;
                }
            }
            const double now = steadyNow();
            if (lan_ && !profile_.civ && lan_->civAddress() && address_ != lan_->civAddress()) address_ = lan_->civAddress();
            if (lan_ && radioName_.empty()) {
                std::lock_guard<std::mutex> lock(mutex_);
                radioName_ = lan_->radioName();
            }
            if (serial_ && !profile_.civ && heard_) {  // (USB, AUTO: the model the address found says)
                const icom::Model* m = icom::modelByAddress(address_);
                std::lock_guard<std::mutex> lock(mutex_);
                if (m && radioName_ != m->name) radioName_ = m->name;
            }
            // AUTO (no CI-V address in the profile): the network says the
            // radio's address; on USB a model's usual one that stays silent
            // (the radio set to another, or another model) is dropped, and
            // the radio is found by asking everyone, then each known model's
            // address in turn, until one answers.
            if (serial_ && !profile_.civ && address_ && !heard_ && now - startedAt > 2.0) address_ = 0;
            if (!address_) {
                auto ask = [&](unsigned char to) {
                    const std::vector<unsigned char> f = icom::civFrame(to, icom::kController, icom::CmdReadId, std::vector<unsigned char>(1, 0x00));
                    if (lan_) lan_->sendCiv(f);
                    else serial_->write(f);
                };
                if (askedAt < 0) {
                    ask(0x00);
                    askedAt = now;
                } else if (now - askedAt >= 0.5 && !known.empty()) {
                    ask(known[scan % known.size()].address);
                    ++scan;
                    if (scan % known.size() == 0) askedAt = now;  // (a pause, then round again)
                }
            }
            if (!address_) continue;
            if (heard_ && now - scopeAskedAt >= 3 && now - scopeAt_ > 3) {
                // The band scope on, its data sent to us, centred on the dial,
                // the width chosen (+-500 kHz at first, the widest; radios
                // without a scope answer NG).
                // Asked again while no sweep comes (a radio still closing an
                // old session can drop it), at most every 3 s.
                scopeAskedAt = now;
                const unsigned char on[] = {0x10, 0x01}, out[] = {0x11, 0x01}, centre[] = {0x14, 0x00, 0x00};
                send(icom::CmdScope, std::vector<unsigned char>(on, on + 2));
                send(icom::CmdScope, std::vector<unsigned char>(centre, centre + 3));
                sendSpan();
                send(icom::CmdScope, std::vector<unsigned char>(out, out + 2));
                const unsigned char askRef[] = {0x19, 0x00};
                send(icom::CmdScope, std::vector<unsigned char>(askRef, askRef + 2));
            }
            // The scope's REF level kept where its noise floor shows: the radio
            // draws everything under its REF as 0, so a low one leaves a flat
            // line with weak signals flickering through (dashes in the
            // waterfall).  Up 2.5 dB while over a quarter of a sweep is 0,
            // down while its top clips (and little is 0); +-20 dB at most.
            // A radio just connected can ignore what it is sent (and keep
            // sweeping as the last session left it): the width and the REF
            // level asked again until the sweeps and an answer show them.
            if (!stopping_ && heard_ && now - scopeAt_ < 1 && now - lastFix >= 2) {
                if (std::fabs(spanSeen_ - wantSpan_) > 1) {
                    sendSpan();
                    lastFix = now;
                }
                if (!std::isfinite(ref_.load())) {
                    const unsigned char askRef[] = {0x19, 0x00};
                    send(icom::CmdScope, std::vector<unsigned char>(askRef, askRef + 2));
                    lastFix = now;
                }
            }
            if (!stopping_ && now - scopeAt_ < 1 && std::isfinite(ref_.load()) && now - lastRef >= 0.7) {
                lastRef = now;
                if (zeroFrac_ > 0.25 && ref_ < 20) sendRef(ref_ + 2.5);
                else if (clipFrac_ > 0.01 && zeroFrac_ < 0.05 && ref_ > -20) sendRef(ref_ - 2.5);
            }
            if (now - lastPoll >= 1.0) {  // the dial and mode (the radio may not announce them)
                lastPoll = now;
                send(icom::CmdReadFreq);
                send(icom::CmdReadMode);
            }
            if (tuner_ == 1 && now - tuneAt_ >= 0.5 && now - lastTunerPoll >= 0.5) {  // tuning: until the radio says done
                lastTunerPoll = now;
                send(icom::CmdTuner, std::vector<unsigned char>(1, 0x01));
                if (now - tuneAt_ > 30) tuner_ = 0;  // (no answer: not tuning any more, whatever it did)
            }
            if (now - lastMeter >= 0.25) {
                lastMeter = now;
                send(icom::CmdMeter, std::vector<unsigned char>(1, 0x02));
                if (tuner_ == 1) send(icom::CmdMeter, std::vector<unsigned char>(1, 0x12));  // SWR, while TUNE transmits
            }
            if (now - lastAudioAt_ > 5) {
                fail("no sound from the radio for 5 s");
                lastAudioAt_ = now;
            }
        }
    }

    void fail(const std::string& why) {
        std::lock_guard<std::mutex> lock(mutex_);
        lastError_ = "ICOM " + profile_.name + ": " + why;
    }

    icom::Profile profile_;
    std::unique_ptr<icom::IcomLan> lan_;
    std::unique_ptr<icom::Serial> serial_;
    std::unique_ptr<icom::AudioInput> mic_;
    std::thread thread_;
    std::atomic<bool> running_;
    std::atomic<unsigned char> address_;
    int rate_;
    std::atomic<double> dial_;
    std::atomic<int> mode_;
    std::atomic<double> meterDbm_;
    icom::CivParser parser_;  // (one thread feeds it: the LAN's, or work())
    std::vector<std::uint8_t> block_;
    mutable std::mutex mutex_;  // lastError_, outgoing_, changed*
    std::string lastError_, radioName_;
    std::vector<std::vector<unsigned char> > outgoing_;
    double changedHz_;
    std::string changedMode_;
    bool opened_;  // started once already (a reconnect does not wait)
    std::atomic<double> setAt_, lastAudioAt_;
    std::atomic<bool> heard_;  // a frame from address_ came in
    std::atomic<int> tuner_;   // tunerState()
    std::atomic<double> tuneAt_;
    std::atomic<double> scopeAt_;  // the last whole sweep (steadyNow)
    std::atomic<double> wantSpan_{1e6};  // the scope's width asked for (Hz, whole span)
    std::atomic<bool> stopping_{false};  // stop() is putting the radio back: work() leaves the scope alone
    std::atomic<double> ref_{NAN}, origRef_{NAN};  // the scope's REF level now / as the radio had it (dB)
    std::atomic<double> zeroFrac_{0}, clipFrac_{0};  // the last sweep: share at 0, share at the top
    std::atomic<double> spanSeen_{0};  // the last sweep's width (Hz)
    std::atomic<double> swr_{NAN};       // the SWR measured during the last TUNE
    std::atomic<bool> swrThisTune_{false};  // a reading above 0 in this TUNE
    // The sweep being assembled (civIn's thread), and the last whole one (mutex_).
    bool scopeNew_;
    int scopeNext_;  // the last piece taken (0: waiting for a first piece)
    double scopeCenter_ = 0, scopeSpan_ = 0;
    std::vector<int> scopeLevels_;
    ScopeFrame scope_;
};

}  // namespace

std::unique_ptr<Source> makeIcomSource(const icom::Profile& profile) { return std::unique_ptr<Source>(new IcomSourceImpl(profile)); }

}  // namespace app
