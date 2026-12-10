// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDvInternal.h
//  Layer:  Library libtuiradio-decoders (internal header, not installed)
//
//  What this file does
//  -------------------
//  The pieces behind FreeDvModem.h (namespace dec::freedv::detail):
//    - Cf, the float complex of codec2's COMP, with codec2's own arithmetic
//      (comp_prim.h) so the port computes in the same order and precision;
//    - Fdmdv: the FDMDV modem of FreeDV 1600 (FreeDvFdmdv.cpp, fdmdv.c);
//    - Ofdm: the OFDM modem of 700D and 700E (FreeDvOfdm.cpp, ofdm.c,
//      ofdm_mode.c, the band-pass of filter.c);
//    - Ldpc, Golay23, Varicode and the Golden Prime interleaver
//      (FreeDvCoding.cpp: mpdecode_core.c, phi0.c, interldpc.c, golay23.c,
//      varicode.c, gp_interleaver.c);
//    - the tables (FreeDvTables.cpp).
//
//  How it fits in
//  --------------
//  A port of codec2 (https://github.com/drowe67/codec2, David Rowe VK5DGR
//  and contributors, LGPL-2.1), clone 310777b1c6f1af0bc7c72f5b32f80f6fd9136962
//  (17 March 2026).  Every function names its codec2 counterpart; the
//  arithmetic follows the C (float where it is float, double where a double
//  constant makes it double) so a modulated frame matches the C modulator to
//  float rounding and the receivers decide the same bits.
//
//  Contributing
//  ------------
//  Keep each function in step with the codec2 function named in its comment;
//  mark departures "Departure from codec2" with the reason.  Strict C++11.
//  Run tests/test_freedv_modem.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_FREEDVINTERNAL_H
#define TUIRADIO_DECODERS_FREEDVINTERNAL_H

#include "dsp/Fft.h"

#include <cmath>
#include <vector>

namespace dec {
namespace freedv {
namespace detail {

// --- complex arithmetic as comp_prim.h writes it -----------------------------
struct Cf {
    float r, i;
};
inline Cf cf(float r, float i) {
    Cf c;
    c.r = r;
    c.i = i;
    return c;
}
inline Cf cmul(Cf a, Cf b) { return cf(a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r); }
inline Cf cadd(Cf a, Cf b) { return cf(a.r + b.r, a.i + b.i); }
inline Cf csub(Cf a, Cf b) { return cf(a.r - b.r, a.i - b.i); }
inline Cf cconj(Cf a) { return cf(a.r, -a.i); }
inline Cf cneg(Cf a) { return cf(-a.r, -a.i); }
inline Cf fcmul(float a, Cf b) { return cf(a * b.r, a * b.i); }
inline float cabsolute(Cf a) { return std::sqrt(a.r * a.r + a.i * a.i); }  // fdmdv.c's magnitude
inline float cabsC(Cf a) { return std::hypot(a.r, a.i); }                  // C99 cabsf (ofdm.c)
inline float cargC(Cf a) { return std::atan2(a.i, a.r); }                  // C99 cargf
inline float cnorm(Cf a) { return a.r * a.r + a.i * a.i; }
inline Cf cexpj(float phi) { return cf(std::cos(phi), std::sin(phi)); }        // ofdm_internal.h cmplx()
inline Cf cexpjConj(float phi) { return cf(std::cos(phi), -std::sin(phi)); }   // cmplxconj()

// --- tables (FreeDvTables.cpp; values from the codec2 clone named above) -----
extern const float kGtAlpha5Root[960];
extern const float kPilotCoeff[30];
extern const float kRxdecCoeff[31];
extern const float kHanning[640];
extern const float kFiltP650S900[100];
extern const float kFiltP900S1100[100];
extern const float kOfdmWval[400];
extern const unsigned short kHRA112112_Hrows[336];
extern const unsigned short kHRA112112_Hcols[336];
extern const unsigned short kHRA5656_Hrows[168];
extern const unsigned short kHRA5656_Hcols[168];
extern const unsigned char kVaricode[256];
extern const float kPhi0Hi[10];
extern const float kPhi0Mid[64];

// --- FDMDV (fdmdv.c, fdmdv_internal.h) -----------------------------------------
class Fdmdv {
public:
    enum {
        kFs = 8000,
        kRs = 50,
        kNcMax = 20,
        kNb = 2,
        kM = 160,         // M_FAC: samples a symbol
        kNsym = 6,
        kNfilter = 960,
        kNt = 5,
        kP = 4,
        kQ = 40,
        kNrxdec = 31,
        kNpilotLut = 640,
        kNpilotCoeff = 30,
        kNpilotBaseband = 230,
        kNpilotLpf = 640,
        kMpilotFft = 256,
        kNsyncMem = 6,
        kNrxFdmMem = 1160,
        kNrxdecMem = 231,
        kMaxNin = 200,
        kScale = 825      // FDMDV_SCALE
    };

    explicit Fdmdv(int nc);          // fdmdv_create
    int bitsPerFrame() const { return nc_ * kNb; }
    // fdmdv_mod: one frame (kM complex samples, unscaled) from bitsPerFrame() bits.
    void mod(Cf* txFdm, const int* txBits, int* syncBit);
    // fdmdv_demod: *nin samples in, bitsPerFrame() bits out; *nin is the next count.
    void demod(int* rxBits, int* reliableSyncBit, const Cf* rxFdm, int* nin);
    float snrDb() const;             // calc_snr
    bool sync() const { return sync_ != 0; }
    float foff() const { return foff_; }

private:
    void bitsToDqpsk(Cf* txSymbols, const int* txBits);
    void txFilterAndUpconvert(Cf* txFdm, const Cf* txSymbols);
    void generatePilotFdm(Cf* pilotFdm, int* bit, float* symbol, float* filterMem, Cf* phase, const Cf* freq) const;
    float rxEstFreqOffset(const Cf* rxFdm, int nin, bool doFft);
    void lpfPeakPick(float* foff, float* max, const Cf* pilotBaseband, Cf* pilotLpf, int nin, bool doFft);
    void freqShift(Cf* out, const Cf* in, float foff, Cf* phaseRect, int nin) const;
    void rxdecFilter(Cf* out, const Cf* in, int nin);
    void downConvertAndRxFilter(Cf rxFilt[][kP + 1], const Cf* rxFdm, int nin);
    float rxEstTiming(Cf* rxSymbols, Cf rxFilt[][kP + 1], int nin);
    float qpskToBits(int* rxBits, int* syncBit, const Cf* rxSymbols);
    void snrUpdate();
    int freqState(int* reliableSyncBit, int syncBit);

    int nc_;
    float fsep_;
    // modulator
    int txPilotBit_;
    Cf prevTxSymbols_[kNcMax + 1];
    Cf txFilterMemory_[kNcMax + 1][kNsym];
    Cf phaseTx_[kNcMax + 1];
    Cf freq_[kNcMax + 1];
    float freqPol_[kNcMax + 1];
    // pilot generation at the demodulator
    Cf pilotLut_[kNpilotLut];
    int pilotLutIndex_, prevPilotLutIndex_;
    // frequency offset estimation
    dsp::detail::Fft fft_;
    Cf pilotBaseband1_[kNpilotBaseband], pilotBaseband2_[kNpilotBaseband];
    Cf pilotLpf1_[kNpilotLpf], pilotLpf2_[kNpilotLpf];
    // baseband to low IF
    Cf fbbRect_;
    Cf fbbPhaseTx_, fbbPhaseRx_;
    // frequency offset correction
    float foff_;
    Cf foffPhaseRect_;
    // demodulator
    Cf rxdecLpfMem_[kNrxdecMem];
    Cf rxFdmMem_[kNrxFdmMem];
    Cf phaseRx_[kNcMax + 1];
    Cf rxFilterMemTiming_[kNcMax + 1][kNt * kP];
    float rxTiming_;
    Cf phaseDifference_[kNcMax + 1];
    Cf prevRxSymbols_[kNcMax + 1];
    // sync state machine
    int syncMem_[kNsyncMem];
    int festState_, sync_, timer_;
    // SNR estimation
    float sigEst_[kNcMax + 1], noiseEst_[kNcMax + 1];
};

// --- OFDM (ofdm.c, ofdm_mode.c) ---------------------------------------------------
class Ofdm {
public:
    enum State { kSearch, kTrial, kSynced };

    explicit Ofdm(bool mode700E);    // ofdm_init_mode + ofdm_create

    // ofdm_txframe: one packet (np*ns symbols) of complex samples, scaled to
    // about OFDM_PEAK, clipped and band-pass filtered as configured.
    void txFrame(Cf* tx, const Cf* txSymLin);
    // ofdm_sync_search_shorts / ofdm_demod_shorts: nin() samples (already /32767).
    int syncSearch(const float* in);
    void demod(int* rxBits, const float* in);
    void syncStateMachine(const unsigned char* rxUw);    // voice1 / voice2
    void extractUw(const Cf* rxSyms, unsigned char* rxUw) const;
    void assemblePacketSymbols(Cf* packet, const Cf* payload, const unsigned char* txtBits) const;
    void disassemblePacket(const Cf* rxSyms, const float* rxAmps, Cf* cw, float* cwAmps, short* txtBits) const;
    float esnoEst(const Cf* rxSym, int nsym) const;      // ofdm_esno_est_calc
    float snrFromEsno(float esnoDb) const;

    // configuration (ofdm_mode.c) and derived sizes (ofdm_create)
    bool is700E;
    int nc, ns, np, bps, m, ncp, ntxtbits, nuwbits, badUwErrors, ftwindowwidth, edgePilots;
    bool voice2;                     // state machine "voice2" (700E) or "voice1" (700D)
    float fs, rs, ts, tcp, timingMxThresh, txCentre, rxCentre, ampScale, clipGain1, clipGain2;
    bool foffLimiter, clipEn, txBpfEn;
    int bitsPerFrame, bitsPerPacket, rowsPerFrame, samplesPerSymbol, samplesPerFrame, maxSamplesPerFrame;
    int nrxbuf, nrxbufmin, rxbufst, nuwframes;
    float invM, txNlower, rxNlower, doc, timingNorm;
    std::vector<int> uwIndSym;
    std::vector<Cf> txUwSyms;
    std::vector<unsigned char> txUw;
    std::vector<Cf> pilots, pilotSamples;

    // receiver state
    std::vector<Cf> rxbuf;
    std::vector<std::vector<Cf> > rxSym;
    std::vector<Cf> rxNp;
    std::vector<float> rxAmp;
    State syncState, lastSyncState;
    bool lowBw;                      // phase_est_bandwidth == low_bw
    float foffEstGain, foffEstHz, timingMx, coarseFoffEstHz, meanAmp;
    int sampleClockOffsetCounter, samplePoint, timingEst, timingValid, nin;
    int uwErrors, syncCounter, frameCount, modemFrame;

private:
    void idft(Cf* result, const Cf* vector) const;
    void dft(Cf* result, const Cf* vector) const;
    int estTiming(const Cf* rx, int length, int fcoarse, float* timingMx, int* timingValid, int step) const;
    float estFreqOffsetPilotCorr(const Cf* rx, int timingEst, int fcoarse) const;
    void wvecPilot(Cf* w, int fcoarse) const;
    void shiftIn(const float* in);
    void demodCore(int* rxBits);
    // the transmit band-pass (filter.c quisk_cfFilter, tuned with quisk_cfTune)
    std::vector<Cf> bpfCoefs_, bpfSamples_;
    int bpfPos_;
};

// --- LDPC (mpdecode_core.c, ldpc_codes.c, interldpc.c, phi0.c) -------------------
float phi0(float x);

class Ldpc {
public:
    explicit Ldpc(bool hra56);       // HRA_112_112 (700D) or HRA_56_56 (700E)
    int codeLength() const { return codeLength_; }
    int parityBits() const { return parityBits_; }
    int dataBits() const { return codeLength_ - parityBits_; }
    // encode (systematic: data then parity)
    void encode(const unsigned char* data, unsigned char* parity) const;
    // run_ldpc_decoder: out gets codeLength() hard bits; returns iterations;
    // *parityCheckCount is the decoder's last count of satisfied checks.
    int decode(unsigned char* out, const float* llr, int* parityCheckCount);
    int satisfiedChecks(const unsigned char* codeword) const;

private:
    struct CSub {
        unsigned short index, socket;
        float message;
    };
    struct VSub {
        unsigned short index, socket;
        float message;
        unsigned char sign;
    };
    int codeLength_, parityBits_, rowsHcols_, maxRowWeight_, maxColWeight_, maxIter_;
    const unsigned short* hRows_;
    const unsigned short* hCols_;
    std::vector<std::vector<CSub> > c_;
    std::vector<std::vector<VSub> > v_;
    std::vector<float> initial_;
};

// mpdecode_core.c symbols_to_llrs (Demod2D + Somap, QPSK)
void symbolsToLlrs(float* llr, const Cf* syms, const float* amps, float esNo, float meanAmp, int nsyms);

// gp_interleaver.c
void gpInterleave(Cf* out, const Cf* in, int n);
void gpDeinterleave(Cf* out, const Cf* in, int n);
void gpDeinterleave(float* out, const float* in, int n);

// QPSK as ofdm.c maps it (Gray coded)
Cf qpskMod(int b0, int b1);              // qpsk_mod(bits) with bits[0] = b0, bits[1] = b1
void qpskDemod(Cf symbol, int* bits);    // qpsk_demod

// --- Golay (23,12) (golay23.c) --------------------------------------------------------
class Golay23 {
public:
    Golay23();
    int encode(int data) const;          // 12 bits in, 23-bit codeword (data in the top 12)
    int decode(int received) const;      // corrected 23-bit codeword
    static int syndrome(int c);
    static int popcount(unsigned v);

private:
    std::vector<int> decodingTable_;     // syndrome -> error pattern (up to 3 errors)
};

// --- Varicode, code 1 (varicode.c) ---------------------------------------------------
class VaricodeDecoder {
public:
    VaricodeDecoder() { reset(); }
    void reset();
    bool bit(int b, char* out);          // decode_one_bit: true when a character ends
private:
    int state_, nZeros_, vLen_;
    unsigned short packed_;
};
// varicode_encode1 for one character: appends its bits (code then "00").
int varicodeEncode(char c, short* out, int maxOut);

}  // namespace detail
}  // namespace freedv
}  // namespace dec

#endif
