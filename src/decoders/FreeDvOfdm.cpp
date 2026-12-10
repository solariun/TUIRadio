// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDvOfdm.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The OFDM modem of FreeDV 700D and 700E, ported from codec2's ofdm.c and
//  ofdm_mode.c (David Rowe and Steve Sampson, LGPL-2.1; the band-pass from
//  filter.c by Jim Ahlstrom; clone named in FreeDvInternal.h).
//
//              700D                      700E
//    carriers  17 QPSK + 2 edge pilots   21 QPSK (no edge pilots)
//    symbol    18 ms + 2 ms prefix       14 ms + 6 ms prefix (8 kHz: 144+16, 112+48)
//    frame     1 pilot + 7 data symbols  1 pilot + 3 data symbols
//    UW / txt  10 / 4 bits               12 / 2 bits
//    sync      "voice1"                  "voice2", frequency updates limited to 1 Hz
//
//  The carriers are a direct DFT (Nc+2 bins of an M-point transform; M is
//  not a power of two), so no FFT.  Transmit: idft, cyclic prefix, scaled to
//  about 16384 peak, Hilbert clipper, complex band-pass, clipped again.
//  Receive:
//    1. acquisition (ofdm_sync_search_stream): the pilot symbols of two
//       consecutive frames correlated at -40, 0, +40 Hz, then the frequency
//       refined in 1 Hz steps over +/- 20 Hz;
//    2. per frame (ofdm_demod_core): fine timing on the pilots, the DFT of
//       the previous, this, next and future pilot rows and this frame's data
//       rows, frequency tracking from the phase between pilot rows, phase
//       (and amplitude) per carrier from 2 pilots (high bandwidth) or 12
//       (low bandwidth, 700D once synced), QPSK decisions, nin moved a
//       quarter symbol when the timing drifts (sample-clock offset);
//    3. the unique word decides sync (voice1 / voice2 state machines).
//  Arithmetic follows the C, so this modem's samples match codec2's to float
//  rounding.
// ============================================================================
#include "FreeDvInternal.h"

#include <algorithm>
#include <cstring>

namespace dec {
namespace freedv {
namespace detail {

namespace {

const double kMPi = 3.14159265358979323846;   // math.h M_PI (a double)
const double kTau = 2.0f * kMPi;               // ofdm_internal.h TAU = 2.0f * M_PI
const double kRot45 = kMPi / 4.0f;
const float kOfdmPeak = 16384.0f;              // OFDM_PEAK

// ofdm.c pilotvalues
const signed char kPilotValues[64] = {
    -1, -1, 1,  1,  -1, -1, -1, 1,  -1, 1,  -1, 1,  1,  1,  1,  1,  1,  1,  1,  -1, -1, 1,
    -1, 1,  -1, 1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  -1, 1,  1,  1,  1,  1,  -1, -1, -1,
    -1, -1, -1, 1,  -1, 1,  -1, 1,  -1, -1, 1,  -1, 1,  1,  1,  1,  -1, 1,  -1, 1};

// ofdm_complex_dot_product, with the two-lane partial sums codec2's vector
// path uses (so the correlations round the same way)
Cf dotProduct(const Cf* left, const Cf* right, int n) {
    float aPos[4] = {0, 0, 0, 0}, aNeg[4] = {0, 0, 0, 0}, aIm[4] = {0, 0, 0, 0};
    int blocks = n >> 1;
    for (int b = 0; b < blocks; b++) {
        const Cf& l0 = left[2 * b];
        const Cf& l1 = left[2 * b + 1];
        const Cf& r0 = right[2 * b];
        const Cf& r1 = right[2 * b + 1];
        float p0 = l0.r * r0.r, p1 = l0.i * r0.i, p2 = l1.r * r1.r, p3 = l1.i * r1.i;
        aPos[0] += p0;
        aPos[1] += p1;
        aPos[2] += p2;
        aPos[3] += p3;
        aNeg[0] -= p0;
        aNeg[1] -= p1;
        aNeg[2] -= p2;
        aNeg[3] -= p3;
        aIm[0] += l0.i * r0.r;
        aIm[1] += l0.r * r0.i;
        aIm[2] += l1.i * r1.r;
        aIm[3] += l1.r * r1.i;
    }
    Cf result = cf(aPos[0] + aNeg[1] + aPos[2] + aNeg[3], aIm[0] + aIm[1] + aIm[2] + aIm[3]);
    for (int i = blocks << 1; i < n; i++) result = cadd(result, cmul(left[i], right[i]));
    return result;
}

Cf vectorSum(const Cf* a, int n) {
    Cf s = cf(0.0f, 0.0f);
    for (int i = 0; i < n; i++) s = cadd(s, a[i]);
    return s;
}

// ofdm_clip: Hilbert clipper
void clip(Cf* tx, float thresh, int n) {
    for (int i = 0; i < n; i++) {
        float mag = cabsC(tx[i]);
        if (mag > thresh) tx[i] = fcmul(thresh / mag, tx[i]);
    }
}

}  // namespace

// qpsk_mod: Gray coded, bits[1] << 1 | bits[0]
Cf qpskMod(int b0, int b1) {
    static const float kRe[4] = {1.0f, 0.0f, 0.0f, -1.0f};
    static const float kIm[4] = {0.0f, 1.0f, -1.0f, 0.0f};
    int k = ((b1 & 1) << 1) | (b0 & 1);
    return cf(kRe[k], kIm[k]);
}

// qpsk_demod
void qpskDemod(Cf symbol, int* bits) {
    Cf rotate = cmul(symbol, cexpj(static_cast<float>(kRot45)));
    bits[0] = rotate.r <= 0.0f;
    bits[1] = rotate.i <= 0.0f;
}

// ofdm_init_mode ("700D" / "700E") and ofdm_create
Ofdm::Ofdm(bool mode700E) : is700E(mode700E) {
    nc = 17;
    np = 1;
    ns = 8;
    ts = 0.018f;
    tcp = 0.002f;
    txCentre = 1500.0f;
    rxCentre = 1500.0f;
    fs = 8000.0f;
    ntxtbits = 4;
    bps = 2;
    nuwbits = 5 * bps;
    badUwErrors = 3;
    ftwindowwidth = 32;
    timingMxThresh = 0.30f;
    edgePilots = 1;
    voice2 = false;
    clipGain1 = 2.5f;
    clipGain2 = 0.8f;
    clipEn = true;
    txBpfEn = true;
    ampScale = 245E3f;
    foffLimiter = false;
    const float* bpfProto = kFiltP650S900;
    int bpfTaps = 100;
    if (mode700E) {
        ts = 0.014f;
        tcp = 0.006f;
        nc = 21;
        ns = 4;
        edgePilots = 0;
        nuwbits = 12;
        badUwErrors = 3;
        ntxtbits = 2;
        voice2 = true;
        ftwindowwidth = 80;
        foffLimiter = true;
        ampScale = 155E3f;
        clipGain1 = 3.0f;
        clipGain2 = 0.8f;
        bpfProto = kFiltP900S1100;
    }
    rs = 1.0f / ts;
    m = static_cast<int>(fs / rs);
    ncp = static_cast<int>(tcp * fs);
    invM = 1.0f / static_cast<float>(m);

    bitsPerFrame = (ns - 1) * (nc * bps);
    bitsPerPacket = np * bitsPerFrame;
    rowsPerFrame = bitsPerFrame / (nc * bps);
    samplesPerSymbol = m + ncp;
    samplesPerFrame = ns * samplesPerSymbol;
    maxSamplesPerFrame = samplesPerFrame + samplesPerSymbol / 4;
    rxbufst = 0;   // voice modes keep no history
    nrxbufmin = 3 * samplesPerFrame + 3 * samplesPerSymbol;
    nrxbuf = nrxbufmin;
    rxbuf.assign(nrxbuf, cf(0.0f, 0.0f));
    rxSym.assign(ns + 3, std::vector<Cf>(nc + 2, cf(0.0f, 0.0f)));
    rxNp.assign(rowsPerFrame * nc, cf(0.0f, 0.0f));
    rxAmp.assign(rowsPerFrame * nc, 0.0f);

    pilots.resize(nc + 2);
    for (int i = 0; i < nc + 2; i++) pilots[i] = cf(static_cast<float>(kPilotValues[i]), 0.0f);
    if (edgePilots == 0) pilots[0] = pilots[nc + 1] = cf(0.0f, 0.0f);

    doc = static_cast<float>(kTau / (fs / rs));
    float tval = static_cast<float>(nc) / 2.0f;
    txNlower = std::round((txCentre / rs) - tval) - 1.0f;
    rxNlower = std::round((rxCentre / rs) - tval) - 1.0f;

    // transmit band-pass: quisk_filt_cfInit + quisk_cfTune(tx_centre / fs)
    bpfCoefs_.resize(bpfTaps);
    bpfSamples_.assign(bpfTaps, cf(0.0f, 0.0f));
    bpfPos_ = 0;
    {
        float tune = static_cast<float>(2.0 * kMPi * (txCentre / fs));
        float d = static_cast<float>((bpfTaps - 1.0) / 2.0);
        for (int i = 0; i < bpfTaps; i++) {
            float t = tune * (i - d);
            bpfCoefs_[i] = fcmul(bpfProto[i], cexpj(t));
        }
    }

    foffEstGain = 0.1f;
    foffEstHz = 0.0f;
    coarseFoffEstHz = 0.0f;
    samplePoint = 0;
    timingEst = 0;
    timingValid = 0;
    timingMx = 0.0f;
    nin = samplesPerFrame;
    meanAmp = 0.0f;
    lowBw = false;   // phase_est_bandwidth = high_bw

    // unique word: bits grouped into whole symbols spread through the frame
    int nuwsyms = nuwbits / bps;
    int ndatasymsperframe = (ns - 1) * nc;
    int uwStep = nc + 1;
    int lastSym = nuwsyms * uwStep / bps;
    if (lastSym >= np * ndatasymsperframe) uwStep = nc - 1;
    uwIndSym.resize(nuwsyms);
    for (int i = 0; i < nuwsyms; i++) uwIndSym[i] = (i + 1) * uwStep / bps;
    int symsperframe = bitsPerFrame / bps;
    nuwframes = static_cast<int>(std::ceil(static_cast<float>(uwIndSym[nuwsyms - 1] + 1) / symsperframe));
    txUw.assign(nuwbits, 0);   // voice modes: the all-zero unique word
    txUwSyms.resize(nuwsyms);
    for (int s = 0; s < nuwsyms; s++) txUwSyms[s] = qpskMod(txUw[2 * s + 1], txUw[2 * s]);

    syncState = lastSyncState = kSearch;
    uwErrors = 0;
    syncCounter = 0;
    frameCount = 0;
    modemFrame = 0;
    sampleClockOffsetCounter = 0;

    // the pilot symbol in time, with zeros where the cyclic prefix would be
    // (timing and frequency estimates work better without it)
    std::vector<Cf> temp(m);
    idft(&temp[0], &pilots[0]);
    pilotSamples.assign(samplesPerSymbol, cf(0.0f, 0.0f));
    for (int i = ncp, j = 0; j < m; i++, j++) pilotSamples[i] = temp[j];
    float acc = 0.0f;
    for (int i = 0; i < samplesPerSymbol; i++) acc += cnorm(pilotSamples[i]);
    timingNorm = samplesPerSymbol * acc;
}

// idft: Nc+2 carriers to M samples
void Ofdm::idft(Cf* result, const Cf* vector) const {
    result[0] = cf(0.0f, 0.0f);
    for (int col = 0; col < nc + 2; col++) result[0] = cadd(result[0], vector[col]);
    result[0] = fcmul(invM, result[0]);
    for (int row = 1; row < m; row++) {
        Cf c = cexpj(txNlower * doc * row);
        Cf delta = cexpj(doc * row);
        result[row] = cf(0.0f, 0.0f);
        for (int col = 0; col < nc + 2; col++) {
            result[row] = cadd(result[row], cmul(vector[col], c));
            c = cmul(c, delta);
        }
        result[row] = fcmul(invM, result[row]);
    }
}

// dft: M samples to Nc+2 carriers
void Ofdm::dft(Cf* result, const Cf* vector) const {
    for (int col = 0; col < nc + 2; col++) result[col] = vector[0];
    for (int col = 0; col < nc + 2; col++) {
        float tval = (rxNlower + col) * doc;
        Cf c = cexpjConj(tval);
        Cf delta = c;
        for (int row = 1; row < m; row++) {
            result[col] = cadd(result[col], cmul(vector[row], c));
            c = cmul(c, delta);
        }
    }
}

// the pilot samples, conjugated and shifted by fcoarse (-40, 0, +40 Hz)
void Ofdm::wvecPilot(Cf* w, int fcoarse) const {
    for (int j = 0; j < samplesPerSymbol; j++) {
        Cf wv = cf(kOfdmWval[2 * j], kOfdmWval[2 * j + 1]);
        if (fcoarse == -40)
            w[j] = cconj(cmul(wv, pilotSamples[j]));
        else if (fcoarse == 40)
            w[j] = cmul(wv, cconj(pilotSamples[j]));
        else
            w[j] = cconj(pilotSamples[j]);
    }
}

// est_timing: correlate the pilots of two consecutive frames
int Ofdm::estTiming(const Cf* rx, int length, int fcoarse, float* timingMxOut, int* timingValidOut,
                    int step) const {
    int ncorr = length - (samplesPerFrame + samplesPerSymbol);
    std::vector<float> corr(ncorr > 0 ? ncorr : 1, 0.0f);
    float acc = 0.0f;
    for (int i = 0; i < length; i++) acc += cnorm(rx[i]);
    float avLevel = 1.0f / (2.0f * std::sqrt(timingNorm * acc / length) + 1E-12f);
    std::vector<Cf> wvec(samplesPerSymbol);
    wvecPilot(&wvec[0], fcoarse);
    for (int i = 0; i < ncorr; i += step) {
        Cf corrSt = dotProduct(&rx[i], &wvec[0], samplesPerSymbol);
        Cf corrEn = dotProduct(&rx[i + samplesPerFrame], &wvec[0], samplesPerSymbol);
        corr[i] = (cabsC(corrSt) + cabsC(corrEn)) * avLevel;
    }
    int est = 0;
    *timingMxOut = 0.0f;
    for (int i = 0; i < ncorr; i += step) {
        if (corr[i] > *timingMxOut) {
            *timingMxOut = corr[i];
            est = i;
        }
    }
    *timingValidOut = (cabsC(rx[est]) > 0.0) && (*timingMxOut > timingMxThresh);
    return est;
}

// est_freq_offset_pilot_corr: 1 Hz steps over -20..19 Hz
float Ofdm::estFreqOffsetPilotCorr(const Cf* rx, int timingEstIn, int fcoarse) const {
    float foffEst = 0.0f, cabsMax = 0.0f;
    std::vector<Cf> wvec(samplesPerSymbol);
    wvecPilot(&wvec[0], fcoarse);
    for (int f = -20; f < 20; f++) {
        Cf corrSt = cf(0.0f, 0.0f), corrEn = cf(0.0f, 0.0f);
        float tmp = static_cast<float>(kTau * f / fs);
        Cf delta = cexpjConj(tmp);
        Cf w = cexpjConj(0.0f);
        for (int i = 0; i < samplesPerSymbol; i++) {
            Cf csam = cmul(wvec[i], w);
            int est = timingEstIn + i;
            corrSt = cadd(corrSt, cmul(rx[est], csam));
            corrEn = cadd(corrEn, cmul(rx[est + samplesPerFrame], csam));
            w = cmul(w, delta);
        }
        float c = cabsC(corrSt) + cabsC(corrEn);
        if (c > cabsMax) {
            cabsMax = c;
            foffEst = static_cast<float>(f);
        }
    }
    return foffEst;
}

// ofdm_txframe + ofdm_hilbert_clipper
void Ofdm::txFrame(Cf* tx, const Cf* txSymLin) {
    const int rows = np * ns;
    std::vector<Cf> aframe(rows * (nc + 2), cf(0.0f, 0.0f));
    int s = 0;
    for (int r = 0; r < rows; r++) {
        if (r % ns == 0) {
            for (int i = 0; i < nc + 2; i++) aframe[r * (nc + 2) + i] = pilots[i];
        } else {
            for (int j = 1; j < nc + 1; j++) aframe[r * (nc + 2) + j] = txSymLin[s++];
        }
    }
    std::vector<Cf> asymbol(m);
    for (int i = 0, k0 = 0; i < rows; i++, k0 += samplesPerSymbol) {
        idft(&asymbol[0], &aframe[i * (nc + 2)]);
        for (int j = m - ncp, k = 0; j < m; j++, k++) tx[k0 + k] = asymbol[j];
        for (int j = ncp, k = 0; k < m; j++, k++) tx[k0 + j] = asymbol[k];
    }
    const int n = np * samplesPerFrame;
    for (int i = 0; i < n; i++) tx[i] = fcmul(ampScale, tx[i]);
    if (clipEn) {
        for (int i = 0; i < n; i++) tx[i] = fcmul(clipGain1, tx[i]);
        clip(tx, kOfdmPeak, n);
    }
    if (txBpfEn) {
        // quisk_ccfFilter: forward over the taps, backwards over the samples
        const int taps = static_cast<int>(bpfCoefs_.size());
        for (int i = 0; i < n; i++) {
            bpfSamples_[bpfPos_] = tx[i];
            Cf accum = cf(0.0f, 0.0f);
            int p = bpfPos_;
            for (int k = 0; k < taps; k++) {
                accum = cadd(accum, cmul(bpfSamples_[p], bpfCoefs_[k]));
                if (--p < 0) p = taps - 1;
            }
            tx[i] = accum;
            if (++bpfPos_ >= taps) bpfPos_ = 0;
        }
    }
    if (txBpfEn && clipEn)
        for (int i = 0; i < n; i++) tx[i] = fcmul(clipGain2, tx[i]);
    clip(tx, kOfdmPeak, n);
}

void Ofdm::shiftIn(const float* in) {
    std::memmove(&rxbuf[0], &rxbuf[nin], (nrxbuf - nin) * sizeof(Cf));
    for (int j = 0, i = nrxbuf - nin; i < nrxbuf; j++, i++) rxbuf[i] = cf(in[j], 0.0f);
}

// ofdm_sync_search_shorts -> ofdm_sync_search_stream
int Ofdm::syncSearch(const float* in) {
    shiftIn(in);
    int st = rxbufst + samplesPerFrame + samplesPerSymbol;
    int en = st + 2 * samplesPerFrame + samplesPerSymbol;
    int fcoarse = 0, ctEst = 0, tValid = 0;
    float tMx = 0.0f;
    for (int afcoarse = -40; afcoarse <= 40; afcoarse += 40) {
        float aMx;
        int aValid;
        int actEst = estTiming(&rxbuf[st], en - st, afcoarse, &aMx, &aValid, 2);
        if (aMx > tMx) {
            ctEst = actEst;
            tMx = aMx;
            fcoarse = afcoarse;
            tValid = aValid;
        }
    }
    coarseFoffEstHz = estFreqOffsetPilotCorr(&rxbuf[st], ctEst, fcoarse);
    coarseFoffEstHz += fcoarse;
    timingValid = tValid;
    if (timingValid) {
        nin = ctEst;   // samples to the start of the frame
        samplePoint = timingEst = 0;
        foffEstHz = coarseFoffEstHz;
    } else {
        nin = samplesPerFrame;
    }
    timingMx = tMx;
    return timingValid;
}

// ofdm_demod_shorts -> ofdm_demod_core
void Ofdm::demod(int* rxBits, const float* in) {
    shiftIn(in);
    demodCore(rxBits);
}

void Ofdm::demodCore(int* rxBits) {
    const int prevTimingEst = timingEst;
    const float woffEst = static_cast<float>(kTau * foffEstHz / fs);

    // fine timing at the start of every frame
    {
        int st = rxbufst + samplesPerSymbol + samplesPerFrame -
                 static_cast<int>(std::floor(static_cast<float>(ftwindowwidth) / 2)) + timingEst;
        int en = st + samplesPerFrame - 1 + samplesPerSymbol + ftwindowwidth;
        std::vector<Cf> work(en - st);
        for (int j = 0, i = st; i < en; j++, i++) work[j] = cmul(rxbuf[i], cexpjConj(woffEst * i));
        int ftEst = estTiming(&work[0], en - st, 0, &timingMx, &timingValid, 1);
        timingEst += ftEst - static_cast<int>(std::ceil(static_cast<float>(ftwindowwidth) / 2)) + 1;
        // keep the sample point inside the cyclic prefix
        samplePoint = std::max(timingEst + 4, samplePoint);
        samplePoint = std::min(timingEst + ncp - 4, samplePoint);
    }

    for (int i = 0; i < ns + 3; i++)
        for (int j = 0; j < nc + 2; j++) rxSym[i][j] = cf(0.0f, 0.0f);

    std::vector<Cf> work(m);
    // rows: previous pilot, this pilot, the data, next pilot, future pilot
    int st = rxbufst + samplesPerSymbol + 1 + samplePoint;
    for (int k = 0, j = st; k < m; k++, j++) work[k] = cmul(rxbuf[j], cexpjConj(woffEst * j));
    dft(&rxSym[0][0], &work[0]);
    for (int rr = 0; rr < ns + 1; rr++) {
        st = rxbufst + samplesPerSymbol + samplesPerFrame + rr * samplesPerSymbol + 1 + samplePoint;
        for (int k = 0, j = st; k < m; k++, j++) work[k] = cmul(rxbuf[j], cexpjConj(woffEst * j));
        dft(&rxSym[rr + 1][0], &work[0]);
    }
    st = rxbufst + samplesPerSymbol + 3 * samplesPerFrame + 1 + samplePoint;
    for (int k = 0, j = st; k < m; k++, j++) work[k] = cmul(rxbuf[j], cexpjConj(woffEst * j));
    dft(&rxSym[ns + 2][0], &work[0]);

    // frequency error from the phase between this and the next pilot row
    {
        Cf freqErrRect = cmul(cconj(vectorSum(&rxSym[1][0], nc + 2)), vectorSum(&rxSym[ns + 1][0], nc + 2));
        freqErrRect.r += 1E-6f;   // avoids atan2 instability near 0
        float freqErrHz = static_cast<float>(cargC(freqErrRect) * rs / (kTau * ns));
        if (foffLimiter) {
            if (freqErrHz > 1.0) freqErrHz = 1.0f;
            if (freqErrHz < -1.0) freqErrHz = -1.0f;
        }
        foffEstHz += foffEstGain * freqErrHz;
    }

    // phase and amplitude per carrier from the pilots
    std::vector<float> aphase(nc + 2, 10.0f), aamp(nc + 2, 0.0f);
    for (int i = 1; i < nc + 1; i++) {
        Cf rect;
        if (lowBw) {
            // 12 pilots: three carriers of the previous, this, next and future rows
            Cf sym[3];
            for (int k = 0, j = i - 1; k < 3; k++, j++) sym[k] = cmul(rxSym[1][j], cconj(pilots[j]));
            rect = vectorSum(sym, 3);
            for (int k = 0, j = i - 1; k < 3; k++, j++) sym[k] = cmul(rxSym[ns + 1][j], cconj(pilots[j]));
            rect = cadd(rect, vectorSum(sym, 3));
            for (int k = 0, j = i - 1; k < 3; k++, j++) sym[k] = cmul(rxSym[0][j], cconj(pilots[j]));
            rect = cadd(rect, vectorSum(sym, 3));
            for (int k = 0, j = i - 1; k < 3; k++, j++) sym[k] = cmul(rxSym[ns + 2][j], cconj(pilots[j]));
            rect = cadd(rect, vectorSum(sym, 3));
            rect = cf(rect.r / 12.0f, rect.i / 12.0f);
        } else {
            // this and next pilot only: follows fast phase changes
            rect = cmul(rxSym[1][i], cconj(pilots[i]));
            rect = cadd(rect, cmul(rxSym[ns + 1][i], cconj(pilots[i])));
            rect = cf(rect.r / 2.0f, rect.i / 2.0f);
        }
        // codec2 computes amp_est_mode 1 for 700E here and then overwrites it
        // with the pilot magnitude for every mode; so does this port.
        aphase[i] = cargC(rect);
        aamp[i] = cabsC(rect);
    }

    // correct the phase and decide, row by row across the carriers
    int bitIndex = 0;
    float sumAmp = 0.0f;
    for (int rr = 0; rr < rowsPerFrame; rr++) {
        for (int i = 1; i < nc + 1; i++) {
            Cf rxCorr = cmul(rxSym[rr + 2][i], cexpjConj(aphase[i]));
            rxNp[rr * nc + (i - 1)] = rxCorr;
            rxAmp[rr * nc + (i - 1)] = aamp[i];
            sumAmp += aamp[i];
            int abit[2];
            qpskDemod(rxCorr, abit);
            rxBits[bitIndex++] = abit[1];
            rxBits[bitIndex++] = abit[0];
        }
    }
    meanAmp = 0.9f * meanAmp + 0.1f * sumAmp / (rowsPerFrame * nc);

    // follow the sample clock: a quarter symbol more or less
    nin = samplesPerFrame;
    sampleClockOffsetCounter += prevTimingEst - timingEst;
    int thresh = samplesPerSymbol / 8;
    int tshift = samplesPerSymbol / 4;
    if (timingEst > thresh) {
        nin = samplesPerFrame + tshift;
        timingEst -= tshift;
        samplePoint -= tshift;
    } else if (timingEst < -thresh) {
        nin = samplesPerFrame - tshift;
        timingEst += tshift;
        samplePoint += tshift;
    }
}

// ofdm_sync_state_machine_voice1 (700D) / _voice2 (700E)
void Ofdm::syncStateMachine(const unsigned char* rxUw) {
    State next = syncState;
    if (syncState == kSearch && timingValid) {
        frameCount = 0;
        syncCounter = 0;
        sampleClockOffsetCounter = 0;
        next = kTrial;
    }
    if (syncState == kSynced || syncState == kTrial) {
        frameCount++;
        uwErrors = 0;
        for (int i = 0; i < nuwbits; i++) uwErrors += txUw[i] ^ rxUw[i];
        if (!voice2) {
            if (syncState == kTrial) {
                // trial: look for three good frames, two bad ones end it
                if (uwErrors > 2) {
                    syncCounter++;
                    frameCount = 0;
                }
                if (syncCounter == 2) {
                    next = kSearch;
                    lowBw = false;
                }
                if (frameCount == 4) {
                    next = kSynced;
                    lowBw = true;   // more accurate phase once synced (AUTO_PHASE_EST)
                }
            }
            if (syncState == kSynced) {
                // synced: wait out fades
                if (uwErrors > 2)
                    syncCounter++;
                else
                    syncCounter = 0;
                if (syncCounter > 6) {
                    next = kSearch;
                    lowBw = false;
                }
            }
        } else {
            if (syncState == kTrial) next = uwErrors <= badUwErrors ? kSynced : kSearch;
            if (syncState == kSynced) {
                if (uwErrors > badUwErrors)
                    syncCounter++;
                else
                    syncCounter = 0;
                if (syncCounter == 6) next = kSearch;
            }
        }
    }
    lastSyncState = syncState;
    syncState = next;
}

// ofdm_extract_uw
void Ofdm::extractUw(const Cf* rxSyms, unsigned char* rxUw) const {
    int nsymsperframe = bitsPerFrame / bps;
    int nuwsyms = nuwbits / bps;
    for (int s = 0, u = 0; s < nsymsperframe * nuwframes; s++) {
        if (u < nuwsyms && s == uwIndSym[u]) {
            int dibit[2];
            qpskDemod(rxSyms[s], dibit);
            rxUw[2 * u] = static_cast<unsigned char>(dibit[1]);
            rxUw[2 * u + 1] = static_cast<unsigned char>(dibit[0]);
            u++;
        }
    }
}

// ofdm_assemble_qpsk_modem_packet_symbols
void Ofdm::assemblePacketSymbols(Cf* packet, const Cf* payload, const unsigned char* txtBits) const {
    int nsymsperpacket = bitsPerPacket / bps;
    int nuwsyms = nuwbits / bps;
    int ntxtsyms = ntxtbits / bps;
    int s, p = 0, u = 0;
    for (s = 0; s < nsymsperpacket - ntxtsyms; s++) {
        if (u < nuwsyms && s == uwIndSym[u])
            packet[s] = txUwSyms[u++];
        else
            packet[s] = payload[p++];
    }
    for (int t = 0; s < nsymsperpacket; s++, t += 2) packet[s] = qpskMod(txtBits[t + 1], txtBits[t]);
}

// ofdm_disassemble_qpsk_modem_packet_with_text_amps
void Ofdm::disassemblePacket(const Cf* rxSyms, const float* rxAmps, Cf* cw, float* cwAmps, short* txtBits) const {
    int nsymsperpacket = bitsPerPacket / bps;
    int nuwsyms = nuwbits / bps;
    int ntxtsyms = ntxtbits / bps;
    int s, p = 0, u = 0;
    for (s = 0; s < nsymsperpacket - ntxtsyms; s++) {
        if (u < nuwsyms && s == uwIndSym[u]) {
            u++;
        } else {
            cw[p] = rxSyms[s];
            cwAmps[p] = rxAmps[s];
            p++;
        }
    }
    for (int t = 0; s < nsymsperpacket; s++, t += 2) {
        int dibit[2];
        qpskDemod(rxSyms[s], dibit);
        txtBits[t] = static_cast<short>(dibit[1]);
        txtBits[t + 1] = static_cast<short>(dibit[0]);
    }
}

// ofdm_esno_est_calc
float Ofdm::esnoEst(const Cf* rxSymIn, int nsym) const {
    float sigVar = 0.0f;
    float step = 1.0f / nsym;
    for (int i = 0; i < nsym; i++) sigVar += cnorm(rxSymIn[i]) * step;
    float sigRms = std::sqrt(sigVar);
    float sumX = 0.0f, sumXx = 0.0f;
    int n = 0;
    for (int i = 0; i < nsym; i++) {
        Cf s = rxSymIn[i];
        if (cabsC(s) > sigRms) {
            if (std::fabs(s.r) > std::fabs(s.i)) {
                sumX += s.i;
                sumXx += s.i * s.i;
            } else {
                sumX += s.r;
                sumXx += s.r * s.r;
            }
            n++;
        }
    }
    float noiseVar;
    if (n > 1)
        noiseVar = (n * sumXx - sumX * sumX) / (n * (n - 1));
    else
        noiseVar = sigVar;
    noiseVar *= 2.0f;
    return 10.0f * std::log10((1E-12f + sigVar) / (1E-12f + noiseVar));
}

// ofdm_snr_from_esno: SNR in 3 kHz
float Ofdm::snrFromEsno(float esnoDb) const {
    float cyclicPower = 10.0f * std::log10(static_cast<float>(ncp + m) / m);
    return esnoDb + 10.0f * std::log10(static_cast<float>(nc * rs) / 3000.0f) + cyclicPower;
}

}  // namespace detail
}  // namespace freedv
}  // namespace dec
