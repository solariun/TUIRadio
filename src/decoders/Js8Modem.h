// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8Modem.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  The JS8 modem (JS8Call's on-air format): 79 symbols of 8-FSK, three 7x7
//  Costas sync blocks (symbols 0, 36, 72) around 58 data symbols, an
//  LDPC (174,87) codeword of 87 parity bits then 87 information bits (72
//  bits of a 12-character frame, 3 bits of transmission type, CRC-12), three
//  bits a symbol, no Gray code.  Four speeds (submodes):
//
//    A Normal  15 s  0.16 s symbols   6.25 Hz tones  50 Hz wide  FT8's Costas
//    B Fast    10 s  0.10 s          10    Hz        80 Hz       modified
//    C Turbo    6 s  0.05 s          20    Hz       160 Hz       modified
//    E Slow    30 s  0.32 s           3.125 Hz       25 Hz       modified
//
//  A transmission starts a fixed delay after its period's UTC boundary
//  (A, E 0.5 s; B 0.2 s; C 0.1 s).  Here: the tones of a frame (the encoder,
//  for tests and the demo band), and Engine::decode, which finds every JS8
//  signal of one submode in a stretch of audio: a spectrogram search on the
//  Costas blocks, each candidate lined up exactly, its tones measured,
//  belief propagation, the CRC.  What a frame means is Js8Message.h.
//
//  Credits: the numbers, sync arrays, LDPC tables and CRC come from JS8Call
//  (Jordan Sherer KN4CRD and contributors, GPL-3.0), JS8.cpp, JS8.hpp,
//  JS8Submode.cpp, commons.h; the LDPC code is WSJT-X's (174,87) (K1JT,
//  ldpc_174_87_params.f90).  The search and measurement are TUIRadio's own
//  (the same way as its FT8 engine, Ftx.cpp).
// ============================================================================
#ifndef TUIRADIO_DECODERS_JS8MODEM_H
#define TUIRADIO_DECODERS_JS8MODEM_H

#include <complex>
#include <cstddef>
#include <string>
#include <vector>

#include "../dsp/Fft.h"

namespace dec {
namespace js8 {

typedef unsigned char u8;

const int kSymbols = 79;
const int kN = 174;    // codeword bits
const int kK = 87;     // information bits: 72 frame + 3 type + 12 CRC
const int kFrameChars = 12;

enum class Submode { Normal = 0, Fast = 1, Turbo = 2, Slow = 3 };
const int kSubmodes = 4;

struct SubmodeInfo {
    const char* name;      // "Normal", "Fast", "Turbo", "Slow"
    char letter;           // 'A', 'B', 'C', 'E' (JS8Call's)
    double period;         // seconds between transmissions (UTC aligned)
    double startDelay;     // seconds after the period's start the signal begins
    double symbolSeconds;  // 0.16, 0.1, 0.05, 0.32
    double toneSpacing;    // Hz (1 / symbolSeconds)
    double sampleRate;     // the rate the engine decodes at (12800 or 10240)
    int symbolSamples;     // at that rate (a power of two)
    bool modifiedCostas;   // the three different arrays (all but Normal)
    int snrThreshold;      // JS8Call's weakest reported, dB
};
const SubmodeInfo& submodeInfo(Submode m);
// The sync tones of block 0..2.
const int* costas(Submode m, int block);

// 6-bit word of a frame character ("0-9A-Za-z-+"), -1 if none; and back.
int alphabetWord(char c);
char alphabetChar(int word);

// The augmented CRC-12 (polynomial 0xC06) of 11 bytes, XOR 42, as JS8Call.
unsigned crc12(const u8 bytes[11]);

// 87 information bits (MSB first in 11 bytes: the frame's 72, type, CRC).
bool packInfo(const std::string& frame, int bits3, u8 bytes[11]);
// The frame and type from 87 bits; false when the CRC fails.
bool unpackInfo(const u8 info[kK], std::string& frame, int& bits3);

// The 174-bit codeword (parity then information, one bit a byte).
void ldpcEncode(const u8 info[kK], u8 codeword[kN]);
// Unsatisfied parity checks of a codeword (0: valid).
int ldpcCheck(const u8 codeword[kN]);
// Belief propagation (log domain, tanh rule), JS8Call's bpdecode174;
// llr > 0 means 1.  True and the codeword when every check holds.
bool bpDecode(const float llr[kN], int iters, u8 codeword[kN]);

// Ordered-statistics decoding (after belief propagation fails): the most
// reliable independent bits taken as the information, re-encoded, then every
// single flip and every pair among the least reliable 16 of them; of the
// codewords whose information passes the CRC, the closest to the received
// likelihoods.  Accepted only within maxHard hard-decision disagreements,
// so a wrong codeword is all but impossible.  True and the codeword.
bool osdDecode(const float llr[kN], int maxHard, u8 codeword[kN], int& hard);

// The 79 tones of a frame (12 characters of the alphabet) and its type.
bool encodeTones(const std::string& frame, int bits3, Submode m, u8 tones[kSymbols]);
// Phase-continuous FSK audio of a frame: tone 0 at f0 Hz, `rate` samples a
// second, amplitude a; false when the frame does not encode.  Appends
// 79 symbols' worth of samples.
bool synthesize(const std::string& frame, int bits3, Submode m, double f0, double rate, double a, std::vector<float>& out);

// One decoded transmission.
struct Decode {
    Decode() : bits3(0), start(0), freq(0), snr(-30), sync(0), errors(0) {}
    std::string frame;   // 12 characters
    int bits3;           // transmission type (1 first, 2 last, 4 data)
    double start;        // the first symbol's start, samples (at the submode's rate) from the audio's start
    double freq;         // tone 0, Hz
    int snr;             // dB in 2500 Hz
    double sync;         // the search score
    int errors;          // hard-decision bits the LDPC corrected
};

struct DecodeOptions {
    DecodeOptions() : fLo(200), fHi(3000), maxCandidates(200), minSync(1.6), iters(40), passes(2) {}
    double fLo, fHi;    // tone 0 frequencies searched, Hz
    int maxCandidates;  // per pass
    double minSync;     // search score (Costas power over the other tones') for a candidate
    int iters;          // belief propagation
    int passes;         // decode, subtract what was decoded, decode again (1-3)
};

// Decodes every signal of one submode in audio at submodeInfo(m).sampleRate.
// The work buffers are kept between calls.  One object per thread.
class Engine {
public:
    Engine();
    void decode(Submode m, const float* x, std::size_t n, const DecodeOptions& opt, std::vector<Decode>& out);

private:
    struct Cand {
        float score;
        int frame, bin;
    };
    void spectrogram(int nfft, int hop, int b0, int nb, int frames);
    void pass(Submode m, const DecodeOptions& opt, std::vector<Decode>& out, std::vector<std::vector<u8> >& toneSets);
    // The whole audio's spectrum (for downsample).
    void wholeSpectrum();
    // The band of a signal with tone 0 near f0, mixed down and decimated to 32 samples a symbol into z_; off: tone
    // 0's frequency there (Hz).
    void downsample(const SubmodeInfo& I, double f0, double& off);
    // On z_: the 21 sync tones' power for the first symbol at sample i0 and tone 0 at f (Hz in z_).
    double syncPower(const SubmodeInfo& I, const int* cs[3], int i0, double f) const;
    // On z_: the 8 tones' power of every symbol (79 x 8).
    void tonePowers(const SubmodeInfo& I, int i0, double f, std::vector<float>& pw) const;
    void subtract(const SubmodeInfo& I, const u8* tones, double s0, double f);

    std::vector<float> y_;     // the audio worked on (decoded signals subtracted)
    std::vector<float> pw_;    // spectrogram power, frame x bin
    std::vector<float> win_;
    std::vector<std::complex<float> > buf_;
    dsp::detail::Fft fft_;
    int fftSize_;
    std::vector<std::complex<float> > spec_;   // wholeSpectrum
    dsp::detail::Fft bigFft_, smallFft_;
    std::vector<std::complex<float> > z_;      // downsample
};

}  // namespace js8
}  // namespace dec

#endif
