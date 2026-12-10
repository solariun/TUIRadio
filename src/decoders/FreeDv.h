// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDv.h
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  FreeDvDecoder: FreeDV digital voice, received.  USB audio from the radio
//  in, speech out: the modem (FreeDvModem.h: 1600, 700D, 700E) gives Codec 2
//  frames, Codec 2 (codecs/Codec2.h: 1300, 700C) turns them into speech.
//  Auto listens for the three modes at once and follows the one that locks.
//  The sound is the decoded speech while the modem is in sync (and above the
//  mode's squelch); otherwise silence, or the band as it is with the squelch
//  off.  Text: the sender's free text (its callsign, usually), the mode,
//  SNR and frequency offset when it locks and unlocks.
//
//      dec::FreeDvDecoder d;
//      d.setMode(dec::FreeDvDecoder::Auto);
//      d.process(audio, n, 48000);          // USB audio, the dial on the signal's frequency
//      d.takeAudio(stereo);                 // 48 kHz interleaved stereo
// ============================================================================
#ifndef TUIRADIO_DECODERS_FREEDV_H
#define TUIRADIO_DECODERS_FREEDV_H

#include <memory>
#include <string>
#include <vector>

#include "../codecs/Codec2.h"
#include "../dsp/Filters.h"
#include "Decoder.h"
#include "FreeDvModem.h"

namespace dec {

class FreeDvDecoder : public Decoder {
public:
    enum ModeChoice { Auto = 0, Mode1600 = 1, Mode700D = 2, Mode700E = 3 };
    FreeDvDecoder();
    Kind kind() const { return Kind::FreeDv; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 1500; }
    bool hasAudio() const { return true; }
    int audioRate() const { return 48000; }
    void takeAudio(std::vector<float>& stereo);

    void setMode(ModeChoice m);        // Auto (default): whichever locks
    ModeChoice modeChoice() const { return choice_; }
    void setSquelch(bool on);          // on (default): silence while not in sync / below the squelch SNR
    // What it hears now.
    bool inSync() const { return locked_ >= 0; }
    const char* lockedMode() const;    // "700D" ... ("" when not in sync)
    float snrDb() const;
    float freqOffsetHz() const;
    const std::string& lastText() const { return lastText_; }

private:
    struct Chan {
        freedv::Mode mode;
        std::unique_ptr<freedv::Rx> rx;
        std::unique_ptr<codec::Codec2> codec;
        int cleanRun;   // clean frames in a row while not locked (a lock needs kConfirm)
    };
    void setRate(double rate);
    void runModems(const float* x8k, std::size_t n);
    void speech(const float* pcm8k, std::size_t n);
    float squelchSnr(freedv::Mode m) const;

    ModeChoice choice_;
    bool squelch_;
    std::vector<Chan> chans_;
    int locked_;                 // index into chans_ (-1: none in sync)
    double unsyncedFor_;         // seconds the locked modem has been out of sync
    double inRate_;
    dsp::detail::Resampler down_, up_;
    std::vector<float> in8k_, out48k_, scratch_, pcm8k_, audioOut_;
    std::vector<unsigned char> bits_;
    std::string out_, text_, lastText_;
    unsigned frames_, framesOk_;
    double seconds_;             // audio heard (input clock)
};

}  // namespace dec

#endif
