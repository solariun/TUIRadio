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
          changedHz_(0), opened_(false), setAt_(-1e9), lastAudioAt_(0) {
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
            if (!address_) address_ = lan_->civAddress();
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
            } else if (f.cmd == icom::CmdReadId && f.data.size() >= 2 && f.data[0] == 0x00) {
                if (!address_) address_ = f.data[1];
            }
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
        double lastMeter = 0, lastPoll = 0;
        bool asked = false;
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
            if (!address_ && lan_ && lan_->civAddress()) address_ = lan_->civAddress();
            if (lan_ && radioName_.empty()) {
                std::lock_guard<std::mutex> lock(mutex_);
                radioName_ = lan_->radioName();
            }
            if (!address_ && !asked) {  // no model, no address: who is there?
                const std::vector<unsigned char> f = icom::civFrame(0x00, icom::kController, icom::CmdReadId, std::vector<unsigned char>(1, 0x00));
                if (lan_) lan_->sendCiv(f);
                else serial_->write(f);
                asked = true;
            }
            if (!address_) continue;
            if (now - lastPoll >= 1.0) {  // the dial and mode (the radio may not announce them)
                lastPoll = now;
                send(icom::CmdReadFreq);
                send(icom::CmdReadMode);
            }
            if (now - lastMeter >= 0.25) {
                lastMeter = now;
                send(icom::CmdMeter, std::vector<unsigned char>(1, 0x02));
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
};

}  // namespace

std::unique_ptr<Source> makeIcomSource(const icom::Profile& profile) { return std::unique_ptr<Source>(new IcomSourceImpl(profile)); }

}  // namespace app
