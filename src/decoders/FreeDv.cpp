// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDv.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  FreeDvDecoder (FreeDv.h).  The audio is resampled to the modems' 8 kHz
//  and given, in 40 ms pieces, to each mode's receiver (Auto: all three;
//  once one is in sync, only that one until it has been out of sync 2 s).
//  Its Codec 2 frames become speech, played as freedv_api plays them: a
//  frame received with errors (700D/E: the LDPC did not converge) or during
//  trial sync, or below the mode's squelch SNR, is silence; 1600 plays its
//  frames as they come (its Golay only covers 12 of 52 bits).  The speech is
//  resampled to 48 kHz.
// ============================================================================
#include "FreeDv.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dec {

namespace {

const double kModemRate = 8000;
const std::size_t kChunk = 320;       // 40 ms at 8 kHz: the modems' pace
const double kUnlockSeconds = 2.0;    // out of sync this long: unlocked
// A modem's own sync flag is not enough to lock: 700D's and 700E's
// acquisition (and 1600's) also fire on the other modes' signals, so a
// receiver locks only once it gives this many clean frames in a row.
const int kConfirm = 3;

bool finite(float v) { return v == v && v - v == 0; }

std::string printable(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (c >= 32 && c < 127) o += static_cast<char>(c);
    }
    return o;
}

}  // namespace

FreeDvDecoder::FreeDvDecoder()
    : choice_(Auto), squelch_(true), locked_(-1), unsyncedFor_(0), inRate_(0), frames_(0), framesOk_(0), seconds_(0) {
    setMode(Auto);
}

void FreeDvDecoder::setMode(ModeChoice m) {
    choice_ = m;
    chans_.clear();
    const freedv::Mode all[3] = {freedv::Mode::Fdv700D, freedv::Mode::Fdv700E, freedv::Mode::Fdv1600};
    for (int i = 0; i < 3; ++i) {
        const freedv::Mode fm = all[i];
        const bool want = m == Auto || (m == Mode1600 && fm == freedv::Mode::Fdv1600) || (m == Mode700D && fm == freedv::Mode::Fdv700D) ||
                          (m == Mode700E && fm == freedv::Mode::Fdv700E);
        if (!want) continue;
        Chan c;
        c.mode = fm;
        c.cleanRun = 0;
        c.rx.reset(new freedv::Rx(fm));
        c.codec.reset(new codec::Codec2(fm == freedv::Mode::Fdv1600 ? codec::Codec2::Mode1300 : codec::Codec2::Mode700C));
        chans_.push_back(std::move(c));
    }
    locked_ = -1;
    unsyncedFor_ = 0;
}

void FreeDvDecoder::setSquelch(bool on) { squelch_ = on; }

void FreeDvDecoder::reset() {
    for (std::size_t i = 0; i < chans_.size(); ++i) {
        chans_[i].rx->reset();
        chans_[i].codec->reset();
    }
    locked_ = -1;
    unsyncedFor_ = 0;
    inRate_ = 0;
    in8k_.clear();
    audioOut_.clear();
    text_.clear();
    lastText_.clear();
    out_.clear();
    frames_ = framesOk_ = 0;
    seconds_ = 0;
}

void FreeDvDecoder::setRate(double rate) {
    inRate_ = rate;
    down_.setup(rate, kModemRate, 3600, 4000);
    up_.setup(kModemRate, 48000, 3600, 4000);
    in8k_.clear();
}

void FreeDvDecoder::process(const float* audio, std::size_t n, double rate) {
    if (!audio || n == 0 || !(rate >= 8000 && rate <= 384000)) return;
    if (rate != inRate_) setRate(rate);
    scratch_.assign(audio, audio + n);
    for (std::size_t i = 0; i < n; ++i)
        if (!finite(scratch_[i])) scratch_[i] = 0;
    std::vector<float> y(down_.maxOutput(n) + 1);
    const std::size_t m = down_.process(&scratch_[0], 0, n, &y[0], 0);
    in8k_.insert(in8k_.end(), y.begin(), y.begin() + static_cast<long>(m));
    seconds_ += n / rate;
    std::size_t at = 0;
    while (in8k_.size() - at >= kChunk) {
        runModems(&in8k_[at], kChunk);
        at += kChunk;
    }
    in8k_.erase(in8k_.begin(), in8k_.begin() + static_cast<long>(at));
}

float FreeDvDecoder::squelchSnr(freedv::Mode m) const {
    // (freedv-gui's defaults: about where each mode's speech becomes usable)
    switch (m) {
        case freedv::Mode::Fdv1600: return 2.0f;
        case freedv::Mode::Fdv700D: return -2.0f;
        case freedv::Mode::Fdv700E: return 1.0f;
    }
    return 0;
}

void FreeDvDecoder::runModems(const float* x, std::size_t n) {
    char b[160];
    // Auto, unlocked: every receiver; locked: that one only.
    for (std::size_t i = 0; i < chans_.size(); ++i)
        if (locked_ < 0 || static_cast<int>(i) == locked_) chans_[i].rx->process(x, n);
    if (locked_ < 0) {
        // each receiver's frames: clean ones in a row confirm it (and are not played: the lock comes after them)
        freedv::FrameInfo fi;
        for (std::size_t i = 0; i < chans_.size(); ++i) {
            Chan& k = chans_[i];
            while (k.rx->takeFrame(bits_, &fi)) {
                const bool clean = !fi.trialSync && (k.mode == freedv::Mode::Fdv1600 ? fi.ok : !fi.fdvBitErrors);
                k.cleanRun = clean ? k.cleanRun + 1 : 0;
            }
            if (!k.rx->sync()) k.cleanRun = 0;
            if (locked_ < 0 && k.cleanRun >= kConfirm) {
                locked_ = static_cast<int>(i);
                unsyncedFor_ = 0;
                std::snprintf(b, sizeof b, "[sync %s \xC2\xB7 SNR %.0f dB \xC2\xB7 %+.0f Hz]\n", freedv::modeName(k.mode),
                              static_cast<double>(k.rx->snrDb()), static_cast<double>(k.rx->freqOffsetHz()));
                out_ += b;
            }
        }
        for (std::size_t i = 0; i < chans_.size(); ++i)
            if (static_cast<int>(i) != locked_) chans_[i].rx->takeText();   // (not wanted)
        if (locked_ >= 0) {
            for (std::size_t i = 0; i < chans_.size(); ++i) chans_[i].cleanRun = 0;
            speech(0, n);   // (this piece's frames went to confirming it: silence keeps the time)
            return;
        }
    }
    if (locked_ < 0) {
        speech(squelch_ ? 0 : x, n);   // the band as it is (squelch off) or silence
        return;
    }
    Chan& c = chans_[static_cast<std::size_t>(locked_)];
    // the speech of the frames received
    const int spf = c.codec->samplesPerFrame();
    pcm8k_.resize(static_cast<std::size_t>(spf));
    freedv::FrameInfo info;
    bool any = false;
    while (c.rx->takeFrame(bits_, &info)) {
        any = true;
        ++frames_;
        const bool clean = c.mode == freedv::Mode::Fdv1600 ? info.ok : !info.fdvBitErrors;
        if (clean) ++framesOk_;
        const bool mute = squelch_ && (info.trialSync || (c.mode != freedv::Mode::Fdv1600 && info.fdvBitErrors) ||
                                       info.snrDb < squelchSnr(c.mode));
        if (mute || bits_.size() < static_cast<std::size_t>(c.codec->bytesPerFrame())) {
            std::fill(pcm8k_.begin(), pcm8k_.end(), 0.f);
        } else {
            c.codec->decode(&bits_[0], &pcm8k_[0]);
        }
        speech(&pcm8k_[0], pcm8k_.size());
    }
    // text: a line at a time
    const std::string t = c.rx->takeText();
    for (std::size_t i = 0; i < t.size(); ++i) {
        const char ch = t[i];
        if (ch == '\r' || ch == '\n' || text_.size() >= 64) {
            const std::string line = printable(text_);
            if (!line.empty() && line.find_first_not_of(' ') != std::string::npos) {
                out_ += "text: " + line + "\n";
                lastText_ = line;
            }
            text_.clear();
            if (ch == '\r' || ch == '\n') continue;
        }
        text_ += ch;
    }
    if (c.rx->sync()) {
        unsyncedFor_ = 0;
    } else {
        unsyncedFor_ += n / kModemRate;
        if (!any) speech(0, n);  // (out of sync a moment: silence keeps the time)
        if (unsyncedFor_ >= kUnlockSeconds) {
            std::snprintf(b, sizeof b, "[sync lost \xC2\xB7 %u frames, %.0f%% clean]\n", frames_,
                          frames_ ? 100.0 * framesOk_ / frames_ : 0.0);
            out_ += b;
            locked_ = -1;
            unsyncedFor_ = 0;
            for (std::size_t i = 0; i < chans_.size(); ++i) chans_[i].rx->reset();
            c.codec->reset();
            text_.clear();
        }
    }
}

// 8 kHz speech (0: silence) to the 48 kHz stereo output.
void FreeDvDecoder::speech(const float* pcm, std::size_t n) {
    scratch_.assign(n, 0.f);
    if (pcm) std::copy(pcm, pcm + n, scratch_.begin());
    out48k_.resize(up_.maxOutput(n) + 1);
    const std::size_t m = up_.process(&scratch_[0], 0, n, &out48k_[0], 0);
    const std::size_t cap = 48000 * 8;   // (8 s: nobody is taking it)
    if (audioOut_.size() > 2 * cap) audioOut_.erase(audioOut_.begin(), audioOut_.begin() + static_cast<long>(audioOut_.size() - 2 * cap));
    for (std::size_t i = 0; i < m; ++i) {
        audioOut_.push_back(out48k_[i]);
        audioOut_.push_back(out48k_[i]);
    }
}

void FreeDvDecoder::takeAudio(std::vector<float>& stereo) {
    stereo.swap(audioOut_);
    audioOut_.clear();
}

void FreeDvDecoder::takeText(std::string& out) {
    out.swap(out_);
    out_.clear();
}

const char* FreeDvDecoder::lockedMode() const {
    return locked_ >= 0 ? freedv::modeName(chans_[static_cast<std::size_t>(locked_)].mode) : "";
}

float FreeDvDecoder::snrDb() const { return locked_ >= 0 ? chans_[static_cast<std::size_t>(locked_)].rx->snrDb() : 0; }

float FreeDvDecoder::freqOffsetHz() const {
    return locked_ >= 0 ? chans_[static_cast<std::size_t>(locked_)].rx->freqOffsetHz() : 0;
}

Status FreeDvDecoder::status() const {
    Status s;
    s.mode = "FreeDV";
    s.locked = locked_ >= 0;
    s.signal = s.locked;
    s.snrDb = s.locked ? snrDb() : 0;
    s.quality = frames_ ? static_cast<double>(framesOk_) / frames_ : 0;
    s.characters = frames_;
    char b[128];
    const char* listening = choice_ == Auto ? "Auto (1600, 700D, 700E)" : choice_ == Mode1600 ? "1600" : choice_ == Mode700D ? "700D" : "700E";
    if (s.locked)
        std::snprintf(b, sizeof b, "%s \xC2\xB7 SNR %.0f dB \xC2\xB7 %+.1f Hz \xC2\xB7 %u frames, %.0f%% clean", lockedMode(), snrDb(),
                      freqOffsetHz(), frames_, frames_ ? 100.0 * framesOk_ / frames_ : 0.0);
    else
        std::snprintf(b, sizeof b, "listening: %s%s", listening, squelch_ ? "" : " \xC2\xB7 squelch off");
    s.info = b;
    if (!lastText_.empty()) s.info += " \xC2\xB7 " + lastText_;
    return s;
}

}  // namespace dec
