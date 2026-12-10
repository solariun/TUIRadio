// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDvFdmdv.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The FDMDV modem of FreeDV 1600, ported from codec2's fdmdv.c (David
//  Rowe, LGPL-2.1; clone named in FreeDvInternal.h): Nc DQPSK carriers 75 Hz
//  apart at 50 baud around 1500 Hz, plus a DBPSK pilot in the middle that
//  carries the +1 -1 sync pattern and gives the frequency estimate.
//
//  Transmit (fdmdv_mod): bits to DQPSK symbols, root-raised-cosine filter
//  (alpha 0.5, 6 symbols), each carrier up-converted by its own oscillator,
//  the whole moved to 1500 Hz.
//
//  Receive (fdmdv_demod):
//    1. shift 1500 Hz to baseband; coarse frequency from the pilot (mixed
//       with a local copy at two time shifts, low-passed, 256-point FFT)
//       while out of sync, fine tracking from the pilot's phase once in;
//    2. +/-1 kHz low-pass, then each carrier down-converted and filtered at
//       4 samples a symbol;
//    3. timing from the phase of the symbol-rate line in the summed
//       envelopes; the symbol interpolated; nin (120/160/200) moves the
//       window so sample-clock offsets are followed;
//    4. differential QPSK decisions; the pilot's sign gives the sync bit;
//       the sync state machine wants six alternating bits (freq_state).
//  The arithmetic follows the C, float where it is float and double where a
//  double constant (PI, 0.9, 1.0) makes it double, so the two agree to float
//  rounding.
// ============================================================================
#include "FreeDvInternal.h"

#include <complex>
#include <cstdlib>
#include <cstring>

namespace dec {
namespace freedv {
namespace detail {

namespace {

const double kPi = 3.141592654;      // fdmdv_internal.h PI (as written there)
const double kTrackCoeff = 0.5;
const double kSnrCoeff = 0.9;
const int kFcentre = 1500;           // FDMDV_FCENTRE
const int kFsep = 75;
const int kSyncUw[6] = {1, -1, 1, -1, 1, -1};
const Cf kPiOn4 = {0.70710678118654752439f, 0.70710678118654752439f};

inline float fcos(double x) { return std::cos(static_cast<float>(x)); }
inline float fsin(double x) { return std::sin(static_cast<float>(x)); }

}  // namespace

// fdmdv_create
Fdmdv::Fdmdv(int nc) : nc_(nc), fsep_(static_cast<float>(kFsep)), txPilotBit_(0), fft_(kMpilotFft) {
    for (int c = 0; c < kNcMax + 1; c++) {
        prevTxSymbols_[c] = cf(1.0f, 0.0f);
        prevRxSymbols_[c] = cf(1.0f, 0.0f);
        for (int k = 0; k < kNsym; k++) txFilterMemory_[c][k] = cf(0.0f, 0.0f);
        // spread the initial carrier phases to keep the peak-to-average down
        phaseTx_[c] = cf(fcos(2.0 * kPi * c / (nc_ + 1)), fsin(2.0 * kPi * c / (nc_ + 1)));
        phaseRx_[c] = cf(1.0f, 0.0f);
        for (int k = 0; k < kNt * kP; k++) rxFilterMemTiming_[c][k] = cf(0.0f, 0.0f);
        phaseDifference_[c] = cf(0.0f, 0.0f);
        freq_[c] = cf(1.0f, 0.0f);
        freqPol_[c] = 0.0f;
        sigEst_[c] = noiseEst_[c] = 0.0f;
    }
    prevTxSymbols_[nc_].r = 2.0f;

    // fdmdv_set_fsep: Nc/2 carriers below the pilot, Nc/2 above
    for (int c = 0; c < nc_ / 2; c++) {
        float carrierFreq = static_cast<float>((-nc_ / 2 + c) * fsep_);
        freq_[c] = cf(fcos(2.0 * kPi * carrierFreq / kFs), fsin(2.0 * kPi * carrierFreq / kFs));
        freqPol_[c] = static_cast<float>(2.0 * kPi * carrierFreq / kFs);
    }
    for (int c = nc_ / 2; c < nc_; c++) {
        float carrierFreq = static_cast<float>((-nc_ / 2 + c + 1) * fsep_);
        freq_[c] = cf(fcos(2.0 * kPi * carrierFreq / kFs), fsin(2.0 * kPi * carrierFreq / kFs));
        freqPol_[c] = static_cast<float>(2.0 * kPi * carrierFreq / kFs);
    }
    freq_[nc_] = cf(fcos(2.0 * kPi * 0.0 / kFs), fsin(2.0 * kPi * 0.0 / kFs));
    freqPol_[nc_] = static_cast<float>(2.0 * kPi * 0.0 / kFs);

    fbbRect_ = cf(fcos(2.0 * kPi * kFcentre / kFs), fsin(2.0 * kPi * kFcentre / kFs));
    fbbPhaseTx_ = cf(1.0f, 0.0f);
    fbbPhaseRx_ = cf(1.0f, 0.0f);

    // generate_pilot_lut: the pilot repeats every 4 symbols; keep the last
    // four of eight (the filter has filled by then), conjugated.
    {
        int pilotRxBit = 0;
        float pilotSymbol = std::sqrt(2.0f);
        Cf pilotPhase = cf(1.0f, 0.0f);
        float pilotFilterMem[kNfilter];
        Cf pilot[kM];
        for (int i = 0; i < kNfilter; i++) pilotFilterMem[i] = 0.0f;
        for (int f = 0; f < 8; f++) {
            generatePilotFdm(pilot, &pilotRxBit, &pilotSymbol, pilotFilterMem, &pilotPhase, &freq_[nc_]);
            if (f >= 4) std::memcpy(&pilotLut_[kM * (f - 4)], pilot, kM * sizeof(Cf));
        }
        for (int f = 0; f < 4 * kM; f++) pilotLut_[f] = cconj(pilotLut_[f]);
    }

    for (int i = 0; i < kNpilotBaseband; i++) pilotBaseband1_[i] = pilotBaseband2_[i] = cf(0.0f, 0.0f);
    pilotLutIndex_ = 0;
    prevPilotLutIndex_ = 3 * kM;
    for (int i = 0; i < kNrxdecMem; i++) rxdecLpfMem_[i] = cf(0.0f, 0.0f);
    for (int i = 0; i < kNpilotLpf; i++) pilotLpf1_[i] = pilotLpf2_[i] = cf(0.0f, 0.0f);
    foff_ = 0.0f;
    foffPhaseRect_ = cf(1.0f, 0.0f);
    for (int i = 0; i < kNrxFdmMem; i++) rxFdmMem_[i] = cf(0.0f, 0.0f);
    festState_ = 0;
    sync_ = 0;
    timer_ = 0;
    rxTiming_ = 0.0f;
    for (int i = 0; i < kNsyncMem; i++) syncMem_[i] = 0;
}

// bits_to_dqpsk_symbols (current mapping, not the V0.91 one)
void Fdmdv::bitsToDqpsk(Cf* txSymbols, const int* txBits) {
    const Cf j = cf(0.0f, 1.0f);
    for (int c = 0; c < nc_; c++) {
        int msb = txBits[2 * c], lsb = txBits[2 * c + 1];
        if (msb == 0 && lsb == 0) txSymbols[c] = prevTxSymbols_[c];
        if (msb == 0 && lsb == 1) txSymbols[c] = cmul(j, prevTxSymbols_[c]);
        if (msb == 1 && lsb == 0) txSymbols[c] = cmul(cneg(j), prevTxSymbols_[c]);
        if (msb == 1 && lsb == 1) txSymbols[c] = cneg(prevTxSymbols_[c]);
    }
    // +1 -1 +1 -1 BPSK pilot: two lines at +/- Rs/2 once filtered
    txSymbols[nc_] = txPilotBit_ ? cneg(prevTxSymbols_[nc_]) : prevTxSymbols_[nc_];
    txPilotBit_ = txPilotBit_ ? 0 : 1;
}

// tx_filter_and_upconvert
void Fdmdv::txFilterAndUpconvert(Cf* txFdm, const Cf* txSymbols) {
    Cf gain = cf(static_cast<float>(std::sqrt(2.0f) / 2.0), 0.0f);
    const Cf two = cf(2.0f, 0.0f);
    for (int i = 0; i < kM; i++) txFdm[i] = cf(0.0f, 0.0f);
    for (int c = 0; c < nc_ + 1; c++) txFilterMemory_[c][kNsym - 1] = cmul(txSymbols[c], gain);

    // polyphase: the filter memory holds one non-zero sample a symbol
    for (int c = 0; c < nc_ + 1; c++) {
        for (int i = 0; i < kM; i++) {
            float acc = 0.0f;
            for (int j = 0, k = kM - i - 1; j < kNsym; j++, k += kM)
                acc += kM * txFilterMemory_[c][j].r * kGtAlpha5Root[k];
            Cf txBaseband;
            txBaseband.r = acc;
            acc = 0.0f;
            for (int j = 0, k = kM - i - 1; j < kNsym; j++, k += kM)
                acc += kM * txFilterMemory_[c][j].i * kGtAlpha5Root[k];
            txBaseband.i = acc;
            phaseTx_[c] = cmul(phaseTx_[c], freq_[c]);
            txFdm[i] = cadd(txFdm[i], cmul(txBaseband, phaseTx_[c]));
        }
    }
    for (int i = 0; i < kM; i++) {
        fbbPhaseTx_ = cmul(fbbPhaseTx_, fbbRect_);
        txFdm[i] = cmul(txFdm[i], fbbPhaseTx_);
    }
    // carrier power of the real part = Nc (pilot excluded)
    for (int i = 0; i < kM; i++) txFdm[i] = cmul(two, txFdm[i]);
    // the oscillators' magnitudes drift; renormalise
    for (int c = 0; c < nc_ + 1; c++) {
        float mag = cabsolute(phaseTx_[c]);
        phaseTx_[c].r /= mag;
        phaseTx_[c].i /= mag;
    }
    float mag = cabsolute(fbbPhaseTx_);
    fbbPhaseTx_.r /= mag;
    fbbPhaseTx_.i /= mag;
    for (int i = 0; i < kNsym - 1; i++)
        for (int c = 0; c < nc_ + 1; c++) txFilterMemory_[c][i] = txFilterMemory_[c][i + 1];
    for (int c = 0; c < nc_ + 1; c++) txFilterMemory_[c][kNsym - 1] = cf(0.0f, 0.0f);
}

// fdmdv_mod
void Fdmdv::mod(Cf* txFdm, const int* txBits, int* syncBit) {
    Cf txSymbols[kNcMax + 1];
    bitsToDqpsk(txSymbols, txBits);
    std::memcpy(prevTxSymbols_, txSymbols, sizeof(Cf) * (nc_ + 1));
    txFilterAndUpconvert(txFdm, txSymbols);
    *syncBit = txPilotBit_;
}

// generate_pilot_fdm
void Fdmdv::generatePilotFdm(Cf* pilotFdm, int* bit, float* symbol, float* filterMem, Cf* phase,
                             const Cf* freq) const {
    float txBaseband[kM];
    if (*bit) *symbol = -*symbol;
    *bit = *bit ? 0 : 1;
    filterMem[kNfilter - 1] = (std::sqrt(2.0f) / 2) * *symbol;
    for (int i = 0; i < kM; i++) {
        txBaseband[i] = 0.0f;
        for (int j = kM - 1, k = kM - i - 1; j < kNfilter; j += kM, k += kM)
            txBaseband[i] += kM * filterMem[j] * kGtAlpha5Root[k];
    }
    for (int i = 0; i < kNfilter - kM; i++) filterMem[i] = filterMem[i + kM];
    for (int i = kNfilter - kM; i < kNfilter; i++) filterMem[i] = 0.0f;
    for (int i = 0; i < kM; i++) {
        *phase = cmul(*phase, *freq);
        pilotFdm[i].r = std::sqrt(2.0f) * 2 * txBaseband[i] * phase->r;
        pilotFdm[i].i = std::sqrt(2.0f) * 2 * txBaseband[i] * phase->i;
    }
}

// lpf_peak_pick
void Fdmdv::lpfPeakPick(float* foff, float* max, const Cf* pilotBaseband, Cf* pilotLpf, int nin, bool doFft) {
    // 200 Hz low-pass: offsets up to +/- 200 Hz
    for (int i = 0; i < kNpilotLpf - nin; i++) pilotLpf[i] = pilotLpf[nin + i];
    for (int i = kNpilotLpf - nin, j = kNpilotBaseband - nin; i < kNpilotLpf; i++, j++) {
        pilotLpf[i] = cf(0.0f, 0.0f);
        // codec2 unrolls by five (NPILOTCOEFF % 5 == 0); same order of sums
        for (int k = 0; k < kNpilotCoeff; k += 5) {
            Cf i0 = fcmul(kPilotCoeff[k], pilotBaseband[j - kNpilotCoeff + 1 + k]);
            Cf i1 = fcmul(kPilotCoeff[k + 1], pilotBaseband[j - kNpilotCoeff + 1 + k + 1]);
            Cf i2 = fcmul(kPilotCoeff[k + 2], pilotBaseband[j - kNpilotCoeff + 1 + k + 2]);
            Cf i3 = fcmul(kPilotCoeff[k + 3], pilotBaseband[j - kNpilotCoeff + 1 + k + 3]);
            Cf i4 = fcmul(kPilotCoeff[k + 4], pilotBaseband[j - kNpilotCoeff + 1 + k + 4]);
            pilotLpf[i] = cadd(cadd(cadd(cadd(cadd(pilotLpf[i], i0), i1), i2), i3), i4);
        }
    }
    float imax = 0.0f;
    *foff = 0.0f;
    if (doFft) {
        // decimate to 400 Hz, window, FFT, peak
        const int mpilot = kFs / (2 * 200);
        std::complex<float> s[kMpilotFft];
        for (int i = 0; i < kMpilotFft; i++) s[i] = std::complex<float>(0.0f, 0.0f);
        for (int i = 0, j = 0; i < kNpilotLpf; i += mpilot, j++) {
            Cf v = fcmul(kHanning[i], pilotLpf[i]);
            s[j] = std::complex<float>(v.r, v.i);
        }
        fft_.forward(s);
        int ix = 0;
        for (int i = 0; i < kMpilotFft; i++) {
            float mag = s[i].real() * s[i].real() + s[i].imag() * s[i].imag();
            if (mag > imax) {
                imax = mag;
                ix = i;
            }
        }
        float r = static_cast<float>(2.0 * 200.0 / kMpilotFft);
        if (ix >= kMpilotFft / 2)
            *foff = (ix - kMpilotFft) * r;
        else
            *foff = ix * r;
    }
    *max = imax;
}

// rx_est_freq_offset
float Fdmdv::rxEstFreqOffset(const Cf* rxFdm, int nin, bool doFft) {
    Cf pilot[kM + kM / kP], prevPilot[kM + kM / kP];
    for (int i = 0; i < nin; i++) {
        pilot[i] = pilotLut_[pilotLutIndex_];
        if (++pilotLutIndex_ >= 4 * kM) pilotLutIndex_ = 0;
        prevPilot[i] = pilotLut_[prevPilotLutIndex_];
        if (++prevPilotLutIndex_ >= 4 * kM) prevPilotLutIndex_ = 0;
    }
    // mix the pilot down with the local copy at two time shifts, keep the stronger
    for (int i = 0; i < kNpilotBaseband - nin; i++) {
        pilotBaseband1_[i] = pilotBaseband1_[i + nin];
        pilotBaseband2_[i] = pilotBaseband2_[i + nin];
    }
    for (int i = 0, j = kNpilotBaseband - nin; i < nin; i++, j++) {
        pilotBaseband1_[j] = cmul(rxFdm[i], pilot[i]);
        pilotBaseband2_[j] = cmul(rxFdm[i], prevPilot[i]);
    }
    float foff1, foff2, max1, max2;
    lpfPeakPick(&foff1, &max1, pilotBaseband1_, pilotLpf1_, nin, doFft);
    lpfPeakPick(&foff2, &max2, pilotBaseband2_, pilotLpf2_, nin, doFft);
    return max1 > max2 ? foff1 : foff2;
}

// fdmdv_freq_shift
void Fdmdv::freqShift(Cf* out, const Cf* in, float foff, Cf* phaseRect, int nin) const {
    Cf foffRect = cf(fcos(2.0 * kPi * foff / kFs), fsin(2.0 * kPi * foff / kFs));
    for (int i = 0; i < nin; i++) {
        *phaseRect = cmul(*phaseRect, foffRect);
        out[i] = cmul(in[i], *phaseRect);
    }
    float mag = cabsolute(*phaseRect);
    phaseRect->r /= mag;
    phaseRect->i /= mag;
}

// rxdec_filter: +/- 1 kHz low-pass
void Fdmdv::rxdecFilter(Cf* out, const Cf* in, int nin) {
    for (int i = 0; i < kNrxdecMem - nin; i++) rxdecLpfMem_[i] = rxdecLpfMem_[i + nin];
    for (int i = 0, j = kNrxdecMem - nin; i < nin; i++, j++) rxdecLpfMem_[j] = in[i];
    int st = kNrxdecMem - nin - kNrxdec + 1;
    for (int i = 0; i < nin; i++) {
        out[i].r = 0.0f;
        for (int k = 0; k < kNrxdec; k++) out[i].r += rxdecLpfMem_[st + i + k].r * kRxdecCoeff[k];
        out[i].i = 0.0f;
        for (int k = 0; k < kNrxdec; k++) out[i].i += rxdecLpfMem_[st + i + k].i * kRxdecCoeff[k];
    }
}

namespace {

// fir_filter2 (Danilo Beuche's unrolled filter, kept for its order of sums)
void firFilter2(float acc[2], const Cf* mem, const float* coeff, int decRate) {
    acc[0] = 0.0f;
    acc[1] = 0.0f;
    const Cf* in = mem;
    const float* cp = coeff;
    for (int m = 0; m < Fdmdv::kNfilter; m += decRate * 5) {
        float c1 = *cp;
        float m1 = in[0].r, m2 = in[0].i;
        in += decRate;
        cp += decRate;
        float c2 = *cp;
        float m3 = in[0].r, m4 = in[0].i;
        in += decRate;
        cp += decRate;
        float c3 = *cp;
        float m5 = in[0].r, m6 = in[0].i;
        in += decRate;
        cp += decRate;
        float c4 = *cp;
        float m7 = in[0].r, m8 = in[0].i;
        in += decRate;
        cp += decRate;
        float c5 = *cp;
        float m9 = in[0].r, m10 = in[0].i;
        in += decRate;
        cp += decRate;
        float a1 = c1 * m1 + c2 * m3 + c3 * m5 + c4 * m7 + c5 * m9;
        float a2 = c1 * m2 + c2 * m4 + c3 * m6 + c4 * m8 + c5 * m10;
        acc[0] += a1;
        acc[1] += a2;
    }
    acc[0] *= decRate;
    acc[1] *= decRate;
}

}  // namespace

// down_convert_and_rx_filter
void Fdmdv::downConvertAndRxFilter(Cf rxFilt[][kP + 1], const Cf* rxFdm, int nin) {
    const int decRate = kM / kQ;
    static_assert(kNfilter % ((kM / kQ) * 5) == 0, "fir_filter2 unrolled path");
    Cf rxBaseband[kNrxFdmMem];
    std::memmove(&rxFdmMem_[0], &rxFdmMem_[nin], (kNrxFdmMem - nin) * sizeof(Cf));
    std::memcpy(&rxFdmMem_[kNrxFdmMem - nin], rxFdm, nin * sizeof(Cf));
    for (int c = 0; c < nc_ + 1; c++) {
        // wind the oscillator back to the start of the filter memory
        float windbackPhase = -freqPol_[c] * kNfilter;
        Cf windbackRect = cf(std::cos(windbackPhase), std::sin(windbackPhase));
        phaseRx_[c] = cmul(phaseRx_[c], windbackRect);
        int st = kNrxFdmMem - 1;
        st -= nin - 1;
        st -= kNfilter;
        // only every decRate-th sample is needed by the filter
        Cf fRect = freq_[c];
        for (int i = 0; i < decRate - 1; i++) fRect = cmul(fRect, freq_[c]);
        for (int i = st; i < kNrxFdmMem; i += decRate) {
            phaseRx_[c] = cmul(phaseRx_[c], fRect);
            rxBaseband[i] = cmul(rxFdmMem_[i], cconj(phaseRx_[c]));
        }
        const int nval = kM / kP;
        for (int i = 0, k = 0; i < nin; i += nval, k++) {
            float acc[2];
            firFilter2(acc, &rxBaseband[st + i], kGtAlpha5Root, decRate);
            rxFilt[c][k] = cf(acc[0], acc[1]);
        }
        float mag = cabsolute(phaseRx_[c]);
        phaseRx_[c].r /= mag;
        phaseRx_[c].i /= mag;
    }
}

// rx_est_timing
float Fdmdv::rxEstTiming(Cf* rxSymbols, Cf rxFilt[][kP + 1], int nin) {
    const int m = kM;
    int adjust = kP - nin * kP / m;
    for (int c = 0; c < nc_ + 1; c++)
        for (int i = 0, j = kP - adjust; i < (kNt - 1) * kP + adjust; i++, j++)
            rxFilterMemTiming_[c][i] = rxFilterMemTiming_[c][j];
    for (int c = 0; c < nc_ + 1; c++)
        for (int i = (kNt - 1) * kP + adjust, j = 0; i < kNt * kP; i++, j++) rxFilterMemTiming_[c][i] = rxFilt[c][j];

    // the summed envelopes have a line at the symbol rate whose phase is the timing
    float env[kNt * kP];
    for (int i = 0; i < kNt * kP; i++) {
        env[i] = 0.0f;
        for (int c = 0; c < nc_ + 1; c++) env[i] += cabsolute(rxFilterMemTiming_[c][i]);
    }
    Cf x = cf(0.0f, 0.0f);
    Cf freq = cf(fcos(2 * kPi / kP), fsin(2 * kPi / kP));
    Cf phase = cf(1.0f, 0.0f);
    for (int i = 0; i < kNt * kP; i++) {
        x = cadd(x, fcmul(env[i], phase));
        phase = cmul(phase, freq);
    }
    float normRxTiming = static_cast<float>(std::atan2(x.i, x.r) / (2 * kPi));
    float rxTiming = normRxTiming * kP + kP / 4;
    if (rxTiming > kP) rxTiming -= kP;
    if (rxTiming < -kP) rxTiming += kP;
    // linear interpolation in the middle of the window
    rxTiming += std::floor(kNt / 2.0f) * kP;
    int lowSample = static_cast<int>(std::floor(rxTiming));
    float fract = rxTiming - lowSample;
    int highSample = static_cast<int>(std::ceil(rxTiming));
    // Departure from codec2: a NaN timing (NaN input) would index outside the
    // window; keep it inside (the input is sanitised upstream as well).
    if (lowSample < 1 || highSample > kNt * kP || !(fract == fract)) {
        lowSample = highSample = kNt * kP / 2;
        fract = 0.0f;
    }
    for (int c = 0; c < nc_ + 1; c++)
        rxSymbols[c] = cadd(fcmul(static_cast<float>(1.0 - fract), rxFilterMemTiming_[c][lowSample - 1]),
                            fcmul(fract, rxFilterMemTiming_[c][highSample - 1]));
    return normRxTiming * m;
}

// qpsk_to_bits
float Fdmdv::qpskToBits(int* rxBits, int* syncBit, const Cf* rxSymbols) {
    // an extra 45 degrees puts the decision boundaries on the axes
    for (int c = 0; c < nc_; c++) {
        float norm = static_cast<float>(1.0 / (cabsolute(prevRxSymbols_[c]) + 1E-6));
        phaseDifference_[c] = cmul(cmul(rxSymbols[c], fcmul(norm, cconj(prevRxSymbols_[c]))), kPiOn4);
    }
    for (int c = 0; c < nc_; c++) {
        Cf d = phaseDifference_[c];
        int msb = 0, lsb = 0;
        if (d.r >= 0 && d.i >= 0) {
            msb = 0;
            lsb = 0;
        }
        if (d.r < 0 && d.i >= 0) {
            msb = 0;
            lsb = 1;
        }
        if (d.r < 0 && d.i < 0) {
            msb = 1;
            lsb = 1;
        }
        if (d.r >= 0 && d.i < 0) {
            msb = 1;
            lsb = 0;
        }
        rxBits[2 * c] = msb;
        rxBits[2 * c + 1] = lsb;
    }
    // DBPSK sync bit and fine frequency error from the pilot
    float norm = static_cast<float>(1.0 / (cabsolute(prevRxSymbols_[nc_]) + 1E-6));
    phaseDifference_[nc_] = cmul(rxSymbols[nc_], fcmul(norm, cconj(prevRxSymbols_[nc_])));
    float ferr;
    if (phaseDifference_[nc_].r < 0) {
        *syncBit = 1;
        ferr = phaseDifference_[nc_].i * norm;
    } else {
        *syncBit = 0;
        ferr = -phaseDifference_[nc_].i * norm;
    }
    phaseDifference_[nc_] = cmul(phaseDifference_[nc_], kPiOn4);
    return ferr;
}

// snr_update
void Fdmdv::snrUpdate() {
    float s[kNcMax + 1], n[kNcMax + 1];
    for (int c = 0; c < nc_ + 1; c++) s[c] = cabsolute(phaseDifference_[c]);
    for (int c = 0; c < nc_ + 1; c++) sigEst_[c] = static_cast<float>(kSnrCoeff * sigEst_[c] + (1.0 - kSnrCoeff) * s[c]);
    // noise: distance from the average symbol position, all folded into the first quadrant
    for (int c = 0; c < nc_ + 1; c++) {
        Cf refl = cf(std::fabs(phaseDifference_[c].r), std::fabs(phaseDifference_[c].i));
        n[c] = cabsolute(cadd(fcmul(sigEst_[c], kPiOn4), cneg(refl)));
    }
    for (int c = 0; c < nc_ + 1; c++) noiseEst_[c] = static_cast<float>(kSnrCoeff * noiseEst_[c] + (1 - kSnrCoeff) * n[c]);
}

// freq_state: coarse frequency until the 101010 pattern is seen, then fine tracking
int Fdmdv::freqState(int* reliableSyncBit, int syncBit) {
    int i;
    for (i = 0; i < kNsyncMem - 1; i++) syncMem_[i] = syncMem_[i + 1];
    syncMem_[i] = 1 - 2 * syncBit;
    int corr = 0;
    for (i = 0; i < kNsyncMem; i++) corr += syncMem_[i] * kSyncUw[i];
    int uniqueWord = std::abs(corr) == kNsyncMem ? 1 : 0;
    *reliableSyncBit = corr == kNsyncMem ? 1 : 0;

    int next = festState_;
    switch (festState_) {
        case 0:
            if (uniqueWord) {
                next = 1;
                timer_ = 0;
            }
            break;
        case 1:  // tentative sync
            if (uniqueWord) {
                timer_++;
                if (timer_ == 25) next = 2;  // good for 500 ms
            } else
                next = 0;
            break;
        case 2:  // good sync
            if (uniqueWord == 0) {
                timer_ = 0;
                next = 3;
            }
            break;
        case 3:  // could be a fade: wait a second
            if (uniqueWord)
                next = 2;
            else {
                timer_++;
                if (timer_ == 50) next = 0;
            }
            break;
    }
    festState_ = next;
    return festState_ ? 1 : 0;
}

// fdmdv_demod
void Fdmdv::demod(int* rxBits, int* reliableSyncBit, const Cf* rxFdm, int* nin) {
    Cf rxFdmFcorr[kMaxNin], rxFdmFilter[kMaxNin], rxFdmBb[kMaxNin];
    Cf rxFilt[kNcMax + 1][kP + 1];
    Cf rxSymbols[kNcMax + 1];
    int syncBit;

    freqShift(rxFdmBb, rxFdm, -static_cast<float>(kFcentre), &fbbPhaseRx_, *nin);
    float foffCoarse = rxEstFreqOffset(rxFdmBb, *nin, !sync_);
    if (sync_ == 0) foff_ = foffCoarse;
    freqShift(rxFdmFcorr, rxFdmBb, -foff_, &foffPhaseRect_, *nin);

    rxdecFilter(rxFdmFilter, rxFdmFcorr, *nin);
    downConvertAndRxFilter(rxFilt, rxFdmFilter, *nin);
    rxTiming_ = rxEstTiming(rxSymbols, rxFilt, *nin);

    // keep the timing inside the window by taking a quarter symbol more or less
    *nin = kM;
    if (rxTiming_ > kM / kP) *nin += kM / kP;
    if (rxTiming_ < -kM / kP) *nin -= kM / kP;

    float foffFine = qpskToBits(rxBits, &syncBit, rxSymbols);
    std::memcpy(prevRxSymbols_, rxSymbols, sizeof(Cf) * (nc_ + 1));
    snrUpdate();
    sync_ = freqState(reliableSyncBit, syncBit);
    foff_ = static_cast<float>(foff_ - kTrackCoeff * foffFine);
}

// calc_snr: Es/N0 per carrier to SNR in 3 kHz
float Fdmdv::snrDb() const {
    float s = 0.0f;
    for (int c = 0; c < nc_ + 1; c++) s += sigEst_[c] * sigEst_[c];
    float sdB = static_cast<float>(10.0 * std::log10(static_cast<float>(s + 1E-12)));
    float mean = 0.0f;
    for (int c = 0; c < nc_ + 1; c++) mean += noiseEst_[c];
    mean /= (nc_ + 1);
    float n50 = mean * mean;
    float n50dB = static_cast<float>(10.0 * std::log10(static_cast<float>(n50 + 1E-12)));
    float n3000dB = static_cast<float>(n50dB + 10.0 * std::log10(3000.0f / kRs));
    return sdB - n3000dB;
}

}  // namespace detail
}  // namespace freedv
}  // namespace dec
