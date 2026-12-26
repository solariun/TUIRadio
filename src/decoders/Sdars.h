// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Sdars.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  Satellite digital radio of North America (SiriusXM, 2320 to 2345 MHz,
//  Kind::Sdars): proves that its QPSK satellite carriers are there and
//  measures them.  THE PROGRAMMES ARE ENCRYPTED: nothing here decodes,
//  descrambles or stores them, and nothing here should.  What comes out:
//
//      dec::SdarsDecoder d;
//      d.processIq(iq, n, 7.68e6, 2333.465e6, 2333.465e6);
//      std::shared_ptr<const dec::sdars::View> v = d.view();
//      v->carriers[0].found, .symbolLine, .fourthLine, .merDb, .offsetHz, .points
//      std::string t; d.takeText(t);   // "SDARS found XM 1A 2333.465 MHz: ..."
//
//  How a carrier is proven
//  -----------------------
//    symbol line  the envelope of a QPSK signal has a line at exactly the
//                 symbol rate: its height over the rates beside it
//    fourth line  the fourth power takes the QPSK off and leaves a line at
//                 four times the carrier's offset: its height over the rest
//    control      the same spectrum with a random phase in every bin: the
//                 same levels, no signal.  Both lines must vanish
//  Heights are in standard deviations.  Found = both lines (over
//  kSymbolLimit and kFourthLimit) and nothing in the control.
//  The modulation error ratio is made with hard decisions: pure noise reads
//  +2.44 dB, 10 log10(2 / (pi - 2)), so it is no signal to noise ratio when
//  low (from about 8 dB on it is close to one).
//
//  The method, the control, the limits and the list of carriers are those of
//  esp32-space-observatory, decoders/siriusxm/sdars.py, Copyright (C) 2026
//  Keven Crick, GPL-3.0-only.  Added here: one symbol clock followed through
//  the whole block, cubic interpolation, a second look with the filter on
//  the carrier when it is far off.
//
//  Tuning (what the radio must deliver)
//  ------------------------------------
//  IQ at exactly 7.68 MS/s centred on the carrier (sdars::kBand of it
//  clean); every listed carrier that lies whole inside the band is looked
//  for.  The terrestrial repeaters (COFDM, in the middle of each half band)
//  are not QPSK and are not reported.
//
//  How it fits in
//  --------------
//  processIq() gathers kBlockSeconds and hands them to the decoder's own
//  thread; what arrives while it works is dropped.  view() may be read from
//  any thread.
// ============================================================================
#ifndef TUIRADIO_DECODERS_SDARS_H
#define TUIRADIO_DECODERS_SDARS_H

#include <complex>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Decoder.h"
#include "dsp/Fft.h"

namespace dec {
namespace sdars {

typedef std::complex<float> Cf;

const double kRate = 7.68e6;           // S/s, exactly
const double kBand = 6.6e6;            // Hz kept clean around the centre
const double kBlockSeconds = 0.05;
const double kSymbolLimit = 20, kFourthLimit = 10;

struct Carrier {
    const char* name;
    double hz, symbolRate, rolloff;
};
const std::vector<Carrier>& carriers();  // the six satellite carriers

struct Measurement {
    Measurement() : hz(0), symbolRate(0), found(false), symbolLine(0), fourthLine(0), controlSymbol(0), controlFourth(0), merDb(0), offsetHz(0), clockPpm(0) {}
    std::string name;
    double hz, symbolRate;                 // as listed
    bool found;
    double symbolLine, fourthLine;         // standard deviations
    double controlSymbol, controlFourth;   // the same with random phases (0: not run, no lines)
    // when found:
    double merDb;
    double offsetHz;                       // from the listed frequency (the receiver's error; Doppler is a few Hz)
    double clockPpm;                       // the symbol clock against the receiver's (positive: symbols come faster)
    std::vector<Cf> points;                // the constellation, amplitude 1 at 45 degrees
    // around the two lines, standard deviations, the line in the middle
    std::vector<float> symbolShape, fourthShape;
};

struct View {
    View() : serial(0), centerHz(0), analysisMs(0), time(0) {}
    unsigned long long serial;             // blocks analysed
    double centerHz, analysisMs;
    double time;                           // Unix seconds of the block
    std::vector<Measurement> carriers;     // those inside the band
};

// The analysis of one block, without threads (kRate; at least kMinSamples).
class Analyser {
public:
    Analyser();
    static const std::size_t kMinSamples;
    std::vector<Measurement> analyse(const Cf* iq, std::size_t n, double centerHz);
    // One carrier `offsetHz` from the centre in the block last analysed;
    // control: with random phases.
    Measurement measure(double offsetHz, double symbolRate, double rolloff, bool control);

private:
    struct Look;
    void look(double offsetHz, double symbolRate, double rolloff, const std::vector<Cf>& spectra, Measurement& m, double& offset);
    void baseband(const Cf* spectrum, double offsetHz, double symbolRate, double rolloff, bool matched, std::vector<Cf>& out, double& rest) const;
    void removeSteady();
    dsp::detail::Fft small_, large_;
    int snapshots_;
    std::vector<Cf> spectra_, control_;    // snapshots_ x kSnapshot
};

}  // namespace sdars

class SdarsDecoder : public Decoder {
public:
    SdarsDecoder();
    ~SdarsDecoder();
    Kind kind() const { return Kind::Sdars; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);  // a line when a carrier is found or lost
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }
    void setSynchronous(bool on) { synchronous_ = on; }  // tests: the analysis inside processIq

    std::shared_ptr<const sdars::View> view() const;     // any thread, never null

private:
    SdarsDecoder(const SdarsDecoder&);
    SdarsDecoder& operator=(const SdarsDecoder&);
    struct Known {
        std::string name;
        int misses;
    };
    void work();
    void analyse(const std::vector<sdars::Cf>& block, double centerHz, double when, unsigned generation);

    // processIq()'s thread
    double timestamp_, center_;
    std::size_t skip_;                     // samples left to drop: a look every kEverySeconds
    bool synchronous_;
    std::vector<sdars::Cf> fill_;
    sdars::Analyser analyser_;             // the worker's

    mutable std::mutex mutex_;             // all below
    std::condition_variable wake_;
    bool stop_, busy_, rateWrong_;
    std::vector<sdars::Cf> job_;
    double jobCenter_, jobWhen_;
    unsigned generation_, jobGeneration_;
    std::shared_ptr<const sdars::View> view_;
    std::vector<Known> known_;             // the carriers announced
    std::string text_;
    std::thread thread_;
};

}  // namespace dec

#endif
