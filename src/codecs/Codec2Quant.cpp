// ============================================================================
//  tuiradio-codecs - Codec 2 quantisers and bit packing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
//  Ported to C++11 from codec2 (LGPL-2.1, Copyright (C) 2009-2017 David
//  Rowe; joint Wo/energy VQ by Jean-Marc Valin & David Rowe;
//  github.com/drowe67/codec2, see licenses/codec2).  codec2's notice, below,
//  applies to the code taken from it.
// ----------------------------------------------------------------------------
//  File:   src/codecs/Codec2Quant.cpp
//  Layer:  Library libtuiradio-codecs (internal: the Codec 2 port)
//
//  What this file does
//  -------------------
//  What turns the sinusoidal model into bits and back:
//    - quantise.c: LPC power spectrum to harmonic amplitudes (aks_to_M2 with
//      the LPC post filter), scalar LSP and LSP-difference quantisers, Wo and
//      energy quantisers, the joint Wo/energy VQ, LSP bandwidth expansion;
//    - newamp1.c and mbest.c: the 700C rate K VQ (mel-spaced amplitude
//      vectors, two stage mbest search, post filter, interpolation, phase
//      from the magnitude spectrum);
//    - pack.c: the bit packer, natural or Gray coded.
//
//  What changed from codec2
//  ------------------------
//  VLAs are fixed arrays; mbest's heap lists are on the stack; quantise()'s
//  squared-error accumulators, which codec2 leaves uninitialised where the
//  sum is never read, start at zero (no value changes).  The modes this
//  port does not have (1200's LSP VQ, 450) and the user rate-K hook are left
//  out.  The arithmetic is codec2's, expression for expression.
//
//  How it fits in
//  --------------
//  Called by Codec2.cpp; see Codec2Dsp.h.
//
//  Contributing
//  ------------
//  Keep codec2's names and arithmetic; the tests compare with the original
//  bit for bit.  Every table index here comes from a field whose width
//  matches its table's size (codec2 relies on that; Codec2.cpp checks the
//  codebooks are power-of-two sized at construction).
// ============================================================================
/*
  Copyright (C) 2009 David Rowe

  All rights reserved.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU Lesser General Public License version 2.1, as
  published by the Free Software Foundation.  This program is
  distributed in the hope that it will be useful, but WITHOUT ANY
  WARRANTY; without even the implied warranty of MERCHANTABILITY or
  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public
  License for more details.

  You should have received a copy of the GNU Lesser General Public License
  along with this program; if not, see <http://www.gnu.org/licenses/>.
*/
#include "Codec2Dsp.h"

#include <cstring>

namespace codec {
namespace c2 {

// ============================================================================
//  quantise.c
// ============================================================================

namespace {
const double LSP_DELTA1 = 0.01; // grid spacing for LSP root searches
} // namespace

/*---------------------------------------------------------------------------*\
  quantise(): index of the nearest (weighted) vector in codebook cb; the
  squared error is added to *se.
\*---------------------------------------------------------------------------*/
long quantise(const float *cb, float vec[], float w[], int k, int m, float *se) {
    float e;     // current error
    long besti;  // best index so far
    float beste; // best error so far
    long j;
    int i;
    float diff;

    besti = 0;
    beste = 1E32;
    for (j = 0; j < m; j++) {
        e = 0.0;
        for (i = 0; i < k; i++) {
            diff = cb[j * k + i] - vec[i];
            e += (diff * w[i] * diff * w[i]);
        }
        if (e < beste) {
            beste = e;
            besti = j;
        }
    }

    *se += beste;

    return (besti);
}

void encode_lspds_scalar(int indexes[], float lsp[], int order) {
    int i, k, m;
    float lsp_hz[LPC_ORD];
    float lsp__hz[LPC_ORD];
    float dlsp[LPC_ORD];
    float dlsp_[LPC_ORD];
    float wt[LPC_ORD];
    const float *cb;
    float se = 0;

    for (i = 0; i < order; i++) {
        wt[i] = 1.0;
    }

    // convert from radians to Hz so we can use human readable frequencies
    for (i = 0; i < order; i++) lsp_hz[i] = (4000.0 / PI) * lsp[i];

    wt[0] = 1.0;
    for (i = 0; i < order; i++) {
        // find difference from previous quantised lsp
        if (i)
            dlsp[i] = lsp_hz[i] - lsp__hz[i - 1];
        else
            dlsp[0] = lsp_hz[0];

        k = kLspCbd[i].k;
        m = kLspCbd[i].m;
        cb = kLspCbd[i].cb;
        indexes[i] = quantise(cb, &dlsp[i], wt, k, m, &se);
        dlsp_[i] = cb[indexes[i] * k];

        if (i)
            lsp__hz[i] = lsp__hz[i - 1] + dlsp_[i];
        else
            lsp__hz[0] = dlsp_[0];
    }
}

void decode_lspds_scalar(float lsp_[], int indexes[], int order) {
    int i, k;
    float lsp__hz[LPC_ORD];
    float dlsp_[LPC_ORD];
    const float *cb;

    for (i = 0; i < order; i++) {
        k = kLspCbd[i].k;
        cb = kLspCbd[i].cb;
        dlsp_[i] = cb[indexes[i] * k];

        if (i)
            lsp__hz[i] = lsp__hz[i - 1] + dlsp_[i];
        else
            lsp__hz[0] = dlsp_[0];

        lsp_[i] = (PI / 4000.0) * lsp__hz[i];
    }
}

int check_lsp_order(float lsp[], int order) {
    int i;
    float tmp;
    int swaps = 0;

    for (i = 1; i < order; i++)
        if (lsp[i] < lsp[i - 1]) {
            swaps++;
            tmp = lsp[i - 1];
            lsp[i - 1] = lsp[i] - 0.1;
            lsp[i] = tmp + 0.1;
            i = 1; // start check again, as swap may have caused out of order
        }

    return swaps;
}

namespace {

/*---------------------------------------------------------------------------*\
  lpc_post_filter(): suppresses the inter-formant energy of the LPC power
  spectrum Pw (Kondoz, "Digital Speech", 1994, section 8.6, adapted to the
  frequency domain).
\*---------------------------------------------------------------------------*/
void lpc_post_filter(KissFftr &fftr_fwd_cfg, float Pw[], float ak[], int order, int dump, float beta, float gamma,
                     int bass_boost, float E) {
    int i;
    float x[FFT_ENC];          // input to FFTs
    COMP Ww[FFT_ENC / 2 + 1];  // weighting spectrum
    float Rw[FFT_ENC / 2 + 1]; // R = WA
    float e_before, e_after, gain;
    float Pfw;
    float max_Rw, min_Rw;
    float coeff;
    (void)dump;

    // Determine weighting filter spectrum W(exp(jw))
    for (i = 0; i < FFT_ENC; i++) {
        x[i] = 0.0;
    }

    x[0] = ak[0];
    coeff = gamma;
    for (i = 1; i <= order; i++) {
        x[i] = ak[i] * coeff;
        coeff *= gamma;
    }
    fftr_fwd_cfg.forward(x, Ww);

    for (i = 0; i < FFT_ENC / 2; i++) {
        Ww[i].real = Ww[i].real * Ww[i].real + Ww[i].imag * Ww[i].imag;
    }

    // Determined combined filter R = WA
    max_Rw = 0.0;
    min_Rw = 1E32;
    for (i = 0; i < FFT_ENC / 2; i++) {
        Rw[i] = sqrtf(Ww[i].real * Pw[i]);
        if (Rw[i] > max_Rw) max_Rw = Rw[i];
        if (Rw[i] < min_Rw) min_Rw = Rw[i];
    }

    // measure energy before post filtering
    e_before = 1E-4;
    for (i = 0; i < FFT_ENC / 2; i++) e_before += Pw[i];

    // apply post filter and measure energy
    e_after = 1E-4;
    for (i = 0; i < FFT_ENC / 2; i++) {
        Pfw = powf(Rw[i], beta);
        Pw[i] *= Pfw * Pfw;
        e_after += Pw[i];
    }
    gain = e_before / e_after;

    // apply gain factor to normalise energy, and LPC Energy
    gain *= E;
    for (i = 0; i < FFT_ENC / 2; i++) {
        Pw[i] *= gain;
    }

    if (bass_boost) {
        // add 3dB to first 1 kHz to account for LP effect of PF
        for (i = 0; i < FFT_ENC / 8; i++) {
            Pw[i] *= 1.4 * 1.4;
        }
    }
}

} // namespace

/*---------------------------------------------------------------------------*\
  aks_to_M2(): harmonic amplitudes from the LPC model, as the average energy
  of the LPC power spectrum E/|A(exp(jw))|^2 in each harmonic's band.
\*---------------------------------------------------------------------------*/
void aks_to_M2(KissFftr &fftr_fwd_cfg, float ak[], int order, MODEL *model, float E, float *snr, int dump, int sim_pf,
               int pf, int bass_boost, float beta, float gamma, COMP Aw[]) {
    int i, m;   // loop variables
    int am, bm; // limits of current band
    float r;    // no. rads/bin
    float Em;   // energy in band
    float Am;   // spectral amplitude sample
    float signal, noise;

    r = TWO_PI / (FFT_ENC);

    // Determine DFT of A(exp(jw))
    {
        float a[FFT_ENC]; // input to FFT for power spectrum

        for (i = 0; i < FFT_ENC; i++) {
            a[i] = 0.0;
        }

        for (i = 0; i <= order; i++) a[i] = ak[i];
        fftr_fwd_cfg.forward(a, Aw);
    }

    // Determine power spectrum P(w) = E/(A(exp(jw))^2
    float Pw[FFT_ENC / 2];

    for (i = 0; i < FFT_ENC / 2; i++) {
        Pw[i] = 1.0 / (Aw[i].real * Aw[i].real + Aw[i].imag * Aw[i].imag + 1E-6);
    }

    if (pf)
        lpc_post_filter(fftr_fwd_cfg, Pw, ak, order, dump, beta, gamma, bass_boost, E);
    else {
        for (i = 0; i < FFT_ENC / 2; i++) {
            Pw[i] *= E;
        }
    }

    // Determine magnitudes from P(w); {A} may be all zeroes when used just by
    // the decoder, hence the small signal and noise starting values
    signal = 1E-30;
    noise = 1E-32;

    for (m = 1; m <= model->L; m++) {
        am = (int)((m - 0.5) * model->Wo / r + 0.5);
        bm = (int)((m + 0.5) * model->Wo / r + 0.5);

        // codec2 caps bm (needed with the ARM FFT, harmless here)
        if (bm > FFT_ENC / 2) {
            bm = FFT_ENC / 2;
        }

        Em = 0.0;

        for (i = am; i < bm; i++) Em += Pw[i];
        Am = sqrtf(Em);

        signal += model->A[m] * model->A[m];
        noise += (model->A[m] - Am) * (model->A[m] - Am);

        // simulated post filter: raise the formant peaks, lower the nulls
        if (sim_pf) {
            if (Am > model->A[m]) Am *= 0.7;
            if (Am < model->A[m]) Am *= 1.4;
        }
        model->A[m] = Am;
    }
    *snr = 10.0 * log10f(signal / noise);
}

// codec2 converts floorf(levels * norm + 0.5) straight to int and clamps
// the int; for silence (energy 0: log10f gives -inf) or NaN that
// conversion is undefined behaviour.  Clamping in float first gives what
// codec2's arm64 and x86 builds produce for it in practice (index 0 for
// -inf and NaN), without the undefined step.
static int quantIndex(float x, int levels) {
    if (!(x >= 0.0f)) return 0;
    if (x > (float)(levels - 1)) return levels - 1;
    return (int)x;
}

int encode_Wo(const C2CONST *c2const, float Wo, int bits) {
    int index, Wo_levels = 1 << bits;
    float Wo_min = c2const->Wo_min;
    float Wo_max = c2const->Wo_max;
    float norm;

    norm = (Wo - Wo_min) / (Wo_max - Wo_min);
    index = quantIndex(floorf(Wo_levels * norm + 0.5), Wo_levels);
    if (index < 0) index = 0;
    if (index > (Wo_levels - 1)) index = Wo_levels - 1;

    return index;
}

float decode_Wo(const C2CONST *c2const, int index, int bits) {
    float Wo_min = c2const->Wo_min;
    float Wo_max = c2const->Wo_max;
    float step;
    float Wo;
    int Wo_levels = 1 << bits;

    step = (Wo_max - Wo_min) / Wo_levels;
    Wo = Wo_min + step * (index);

    return Wo;
}

int encode_log_Wo(const C2CONST *c2const, float Wo, int bits) {
    int index, Wo_levels = 1 << bits;
    float Wo_min = c2const->Wo_min;
    float Wo_max = c2const->Wo_max;
    float norm;

    norm = (log10f(Wo) - log10f(Wo_min)) / (log10f(Wo_max) - log10f(Wo_min));
    index = quantIndex(floorf(Wo_levels * norm + 0.5), Wo_levels);
    if (index < 0) index = 0;
    if (index > (Wo_levels - 1)) index = Wo_levels - 1;

    return index;
}

float decode_log_Wo(const C2CONST *c2const, int index, int bits) {
    float Wo_min = c2const->Wo_min;
    float Wo_max = c2const->Wo_max;
    float step;
    float Wo;
    int Wo_levels = 1 << bits;

    step = (log10f(Wo_max) - log10f(Wo_min)) / Wo_levels;
    Wo = log10f(Wo_min) + step * (index);

    return POW10F(Wo);
}

/*---------------------------------------------------------------------------*\
  speech_to_uq_lsps(): LPC analysis of the windowed frame, converted to
  (unquantised) LSPs; returns the LPC energy.
\*---------------------------------------------------------------------------*/
float speech_to_uq_lsps(float lsp[], float ak[], float Sn[], float w[], int m_pitch, int order) {
    int i, roots;
    float Wn[M_PITCH];
    float R[LPC_ORD + 1];
    float e, E;

    e = 0.0;
    for (i = 0; i < m_pitch; i++) {
        Wn[i] = Sn[i] * w[i];
        e += Wn[i] * Wn[i];
    }

    // trap 0 energy case as LPC analysis will fail
    if (e == 0.0) {
        for (i = 0; i < order; i++) lsp[i] = (PI / order) * (float)i;
        return 0.0;
    }

    autocorrelate(Wn, R, m_pitch, order);
    levinson_durbin(R, ak, order);

    E = 0.0;
    for (i = 0; i <= order; i++) E += ak[i] * R[i];

    // 15 Hz BW expansion; after the energy calculation, to avoid -ve energy
    for (i = 0; i <= order; i++) ak[i] *= powf(0.994, (float)i);

    roots = lpc_to_lsp(ak, order, lsp, 5, LSP_DELTA1);
    if (roots != order) {
        // if root finding fails use some benign LSP values instead
        for (i = 0; i < order; i++) lsp[i] = (PI / order) * (float)i;
    }

    return E;
}

void encode_lsps_scalar(int indexes[], float lsp[], int order) {
    int i, k, m;
    float wt[1];
    float lsp_hz[LPC_ORD];
    const float *cb;
    float se = 0;

    // convert from radians to Hz so we can use human readable frequencies
    for (i = 0; i < order; i++) lsp_hz[i] = (4000.0 / PI) * lsp[i];

    // scalar quantisers
    wt[0] = 1.0;
    for (i = 0; i < order; i++) {
        k = kLspCb[i].k;
        m = kLspCb[i].m;
        cb = kLspCb[i].cb;
        indexes[i] = quantise(cb, &lsp_hz[i], wt, k, m, &se);
    }
}

void decode_lsps_scalar(float lsp[], int indexes[], int order) {
    int i, k;
    float lsp_hz[LPC_ORD];
    const float *cb;

    for (i = 0; i < order; i++) {
        k = kLspCb[i].k;
        cb = kLspCb[i].cb;
        lsp_hz[i] = cb[indexes[i] * k];
    }

    // convert back to radians
    for (i = 0; i < order; i++) lsp[i] = (PI / 4000.0) * lsp_hz[i];
}

/*---------------------------------------------------------------------------*\
  bw_expand_lsps(): keeps neighbouring LSPs at least min_sep_low Hz (first
  four) / min_sep_high Hz (the rest) apart after quantisation.
\*---------------------------------------------------------------------------*/
void bw_expand_lsps(float lsp[], int order, float min_sep_low, float min_sep_high) {
    int i;

    for (i = 1; i < 4; i++) {
        if ((lsp[i] - lsp[i - 1]) < min_sep_low * (PI / 4000.0)) lsp[i] = lsp[i - 1] + min_sep_low * (PI / 4000.0);
    }

    // larger quantiser gaps needed larger expansion against twinkly noises
    for (i = 4; i < order; i++) {
        if (lsp[i] - lsp[i - 1] < min_sep_high * (PI / 4000.0)) lsp[i] = lsp[i - 1] + min_sep_high * (PI / 4000.0);
    }
}

// First harmonic LPC correction at the decoder: helps low pitched males.
void apply_lpc_correction(MODEL *model) {
    if (model->Wo < (PI * 150.0 / 4000)) {
        model->A[1] *= 0.032;
    }
}

int encode_energy(float e, int bits) {
    int index, e_levels = 1 << bits;
    float e_min = E_MIN_DB;
    float e_max = E_MAX_DB;
    float norm;

    e = 10.0 * log10f(e);
    norm = (e - e_min) / (e_max - e_min);
    index = quantIndex(floorf(e_levels * norm + 0.5), e_levels);
    if (index < 0) index = 0;
    if (index > (e_levels - 1)) index = e_levels - 1;

    return index;
}

float decode_energy(int index, int bits) {
    float e_min = E_MIN_DB;
    float e_max = E_MAX_DB;
    float step;
    float e;
    int e_levels = 1 << bits;

    step = (e_max - e_min) / e_levels;
    e = e_min + step * (index);
    e = POW10F(e / 10.0);

    return e;
}

namespace {

const float ge_coeff[2] = {0.8, 0.9};

void compute_weights2(const float *x, const float *xp, float *w) {
    w[0] = 30;
    w[1] = 1;
    if (x[1] < 0) {
        w[0] *= .6;
        w[1] *= .3;
    }
    if (x[1] < -10) {
        w[0] *= .3;
        w[1] *= .3;
    }
    // Higher weight if pitch is stable
    if (fabsf(x[0] - xp[0]) < .2) {
        w[0] *= 2;
        w[1] *= 1.5;
    } else if (fabsf(x[0] - xp[0]) > .5) { // Lower if not stable
        w[0] *= .5;
    }

    // Lower weight for low energy
    if (x[1] < xp[1] - 10) {
        w[1] *= .5;
    }
    if (x[1] < xp[1] - 20) {
        w[1] *= .5;
    }

    // Square the weights because it's applied on the squared error
    w[0] *= w[0];
    w[1] *= w[1];
}

int find_nearest_weighted(const float *codebook, int nb_entries, float *x, const float *w, int ndim) {
    int i, j;
    float min_dist = 1e15;
    int nearest = 0;

    for (i = 0; i < nb_entries; i++) {
        float dist = 0;
        for (j = 0; j < ndim; j++)
            dist += w[j] * (x[j] - codebook[i * ndim + j]) * (x[j] - codebook[i * ndim + j]);
        if (dist < min_dist) {
            min_dist = dist;
            nearest = i;
        }
    }
    return nearest;
}

} // namespace

/*---------------------------------------------------------------------------*\
  encode_WoE() / decode_WoE(): Jean-Marc Valin's joint Wo and LPC energy VQ,
  predictive in log pitch and log energy (xq[] is the predictor state).
  See http://jmspeex.livejournal.com/10446.html
\*---------------------------------------------------------------------------*/
int encode_WoE(MODEL *model, float e, float xq[]) {
    int i, n1;
    float x[2];
    float err[2];
    float w[2];
    const float *codebook1 = kGeCb[0].cb;
    int nb_entries = kGeCb[0].m;
    int ndim = kGeCb[0].k;

    if (e < 0.0) e = 0; // occasional small negative energies due LPC round off

    x[0] = log10f((model->Wo / PI) * 4000.0 / 50.0) / log10f(2);
    x[1] = 10.0 * log10f(1e-4 + e);

    compute_weights2(x, xq, w);
    for (i = 0; i < ndim; i++) err[i] = x[i] - ge_coeff[i] * xq[i];
    n1 = find_nearest_weighted(codebook1, nb_entries, err, w, ndim);

    for (i = 0; i < ndim; i++) {
        xq[i] = ge_coeff[i] * xq[i] + codebook1[ndim * n1 + i];
        err[i] -= codebook1[ndim * n1 + i];
    }

    return n1;
}

void decode_WoE(const C2CONST *c2const, MODEL *model, float *e, float xq[], int n1) {
    int i;
    const float *codebook1 = kGeCb[0].cb;
    int ndim = kGeCb[0].k;
    float Wo_min = c2const->Wo_min;
    float Wo_max = c2const->Wo_max;

    for (i = 0; i < ndim; i++) {
        xq[i] = ge_coeff[i] * xq[i] + codebook1[ndim * n1 + i];
    }

    model->Wo = powf(2.0, xq[0]) * (PI * 50.0) / 4000.0;

    // bit errors can make us go out of range
    if (model->Wo > Wo_max) model->Wo = Wo_max;
    if (model->Wo < Wo_min) model->Wo = Wo_min;

    model->L = PI / model->Wo; // if we quantise Wo re-compute L

    *e = POW10F(xq[1] / 10.0);
}

// ============================================================================
//  mbest.c
// ============================================================================

namespace {

struct MBEST_LIST {
    int index[MBEST_STAGES]; // index of each stage that lead us to this error
    float error;
};

struct MBEST {
    int entries; // number of entries in mbest list
    MBEST_LIST list[NEWAMP1_VQ_MBEST_DEPTH];
};

void mbest_create(MBEST *mbest, int entries) {
    int i, j;
    mbest->entries = entries;
    for (i = 0; i < mbest->entries; i++) {
        for (j = 0; j < MBEST_STAGES; j++) mbest->list[i].index[j] = 0;
        mbest->list[i].error = 1E32;
    }
}

// Insert in order of error, smallest first.
void mbest_insert(MBEST *mbest, int index[], float error) {
    int i, found;
    MBEST_LIST *list = mbest->list;
    int entries = mbest->entries;

    found = 0;
    for (i = 0; i < entries && !found; i++)
        if (error < list[i].error) {
            found = 1;
            std::memmove(&list[i + 1], &list[i], sizeof(MBEST_LIST) * (std::size_t)(entries - i - 1));
            std::memcpy(&list[i].index[0], &index[0], sizeof(int) * MBEST_STAGES);
            list[i].error = error;
        }
}

void mbest_search(const float *cb, float vec[], int k, int m, MBEST *mbest, int index[]) {
    int j;

    for (j = 0; j < m; j++) {
        float e = 0.0;
        for (int i = 0; i < k; i++) {
            float diff = *cb++ - vec[i];
            e += diff * diff;
        }

        index[0] = j;
        if (e < mbest->list[mbest->entries - 1].error) mbest_insert(mbest, index, e);
    }
}

} // namespace

// ============================================================================
//  newamp1.c
// ============================================================================

namespace {

// General 2nd order parabolic interpolator: y at points x, from (xp, yp).
void interp_para(float y[], float xp[], float yp[], int np, float x[], int n) {
    int k, i;
    float xi, x1, y1, x2, y2, x3, y3, a, b;

    k = 0;
    for (i = 0; i < n; i++) {
        xi = x[i];

        // k is index into xp of where we start 3 points used to form parabola
        while ((xp[k + 1] < xi) && (k < (np - 3))) k++;

        x1 = xp[k];
        y1 = yp[k];
        x2 = xp[k + 1];
        y2 = yp[k + 1];
        x3 = xp[k + 2];
        y3 = yp[k + 2];

        a = ((y3 - y2) / (x3 - x2) - (y2 - y1) / (x2 - x1)) / (x3 - x1);
        b = ((y3 - y2) / (x3 - x2) * (x2 - x1) + (y2 - y1) / (x2 - x1) * (x3 - x2)) / (x3 - x1);

        y[i] = a * (xi - x2) * (xi - x2) + b * (xi - x2) + y2;
    }
}

// Resample Am from time-varying rate L=floor(pi/Wo) to fixed rate K.
void resample_const_rate_f(const C2CONST *c2const, MODEL *model, float rate_K_vec[], float rate_K_sample_freqs_kHz[],
                           int K) {
    int m;
    float AmdB[MAX_AMP + 1], rate_L_sample_freqs_kHz[MAX_AMP + 1], AmdB_peak;

    // convert rate L=pi/Wo amplitude samples to fixed rate K
    AmdB_peak = -100.0;
    for (m = 1; m <= model->L; m++) {
        AmdB[m] = 20.0 * log10f(model->A[m] + 1E-16);
        if (AmdB[m] > AmdB_peak) {
            AmdB_peak = AmdB[m];
        }
        rate_L_sample_freqs_kHz[m] = m * model->Wo * (c2const->Fs / 2000.0) / M_PI_;
    }

    // clip between peak and peak -50dB, to reduce dynamic range
    for (m = 1; m <= model->L; m++) {
        if (AmdB[m] < (AmdB_peak - 50.0)) {
            AmdB[m] = AmdB_peak - 50.0;
        }
    }

    interp_para(rate_K_vec, &rate_L_sample_freqs_kHz[1], &AmdB[1], model->L, rate_K_sample_freqs_kHz, K);
}

// Two stage rate K newamp1 VQ quantiser using mbest search.
float rate_K_mbest_encode(int *indexes, float *x, float *xq, int ndim, int mbest_entries) {
    int i, j, n1, n2;
    const float *codebook1 = kNewamp1VqCb[0].cb;
    const float *codebook2 = kNewamp1VqCb[1].cb;
    MBEST mbest_stage1, mbest_stage2;
    float target[NEWAMP1_K];
    int index[MBEST_STAGES];
    float mse, tmp;

    mbest_create(&mbest_stage1, mbest_entries);
    mbest_create(&mbest_stage2, mbest_entries);
    for (i = 0; i < MBEST_STAGES; i++) index[i] = 0;

    // Stage 1
    mbest_search(codebook1, x, ndim, kNewamp1VqCb[0].m, &mbest_stage1, index);

    // Stage 2
    for (j = 0; j < mbest_entries; j++) {
        index[1] = n1 = mbest_stage1.list[j].index[0];
        for (i = 0; i < ndim; i++) target[i] = x[i] - codebook1[ndim * n1 + i];
        mbest_search(codebook2, target, ndim, kNewamp1VqCb[1].m, &mbest_stage2, index);
    }

    n1 = mbest_stage2.list[0].index[1];
    n2 = mbest_stage2.list[0].index[0];
    mse = 0.0;
    for (i = 0; i < ndim; i++) {
        tmp = codebook1[ndim * n1 + i] + codebook2[ndim * n2 + i];
        mse += (x[i] - tmp) * (x[i] - tmp);
        xq[i] = tmp;
    }

    indexes[0] = n1;
    indexes[1] = n2;

    return mse;
}

/*---------------------------------------------------------------------------*\
  post_filter_newamp1(): raises formants and suppresses anti-formants of a
  mean-removed rate K vector (pre-emphasised 20 dB/dec over 300 Hz), with
  the energy normalised afterwards.
\*---------------------------------------------------------------------------*/
void post_filter_newamp1(float vec[], float sample_freq_kHz[], int K, float pf_gain) {
    int k;
    float pre[NEWAMP1_K];
    float e_before = 0.0;
    float e_after = 0.0;
    for (k = 0; k < K; k++) {
        pre[k] = 20.0 * log10f(sample_freq_kHz[k] / 0.3);
        vec[k] += pre[k];
        e_before += POW10F(vec[k] / 10.0);
        vec[k] *= pf_gain;
        e_after += POW10F(vec[k] / 10.0);
    }

    float gain = e_after / e_before;
    float gaindB = 10 * log10f(gain);

    for (k = 0; k < K; k++) {
        vec[k] -= gaindB;
        vec[k] -= pre[k];
    }
}

// Decoder side interpolation of Wo and voicing, from the 25 Hz channel rate
// to Codec 2's internal 100 Hz.
void interp_Wo_v(float Wo_[], int L_[], int voicing_[], float Wo1, float Wo2, int voicing1, int voicing2) {
    int i;
    int M = 4; // interpolation rate

    for (i = 0; i < M; i++) voicing_[i] = 0;

    if (!voicing1 && !voicing2) {
        for (i = 0; i < M; i++) Wo_[i] = 2.0 * M_PI_ / 100.0;
    }

    if (voicing1 && !voicing2) {
        Wo_[0] = Wo_[1] = Wo1;
        Wo_[2] = Wo_[3] = 2.0 * M_PI_ / 100.0;
        voicing_[0] = voicing_[1] = 1;
    }

    if (!voicing1 && voicing2) {
        Wo_[0] = Wo_[1] = 2.0 * M_PI_ / 100.0;
        Wo_[2] = Wo_[3] = Wo2;
        voicing_[2] = voicing_[3] = 1;
    }

    if (voicing1 && voicing2) {
        float c;
        for (i = 0, c = 1.0; i < M; i++, c -= 1.0 / M) {
            Wo_[i] = Wo1 * c + Wo2 * (1.0 - c);
            voicing_[i] = 1;
        }
    }

    for (i = 0; i < M; i++) {
        L_[i] = floorf(M_PI_ / Wo_[i]);
    }
}

// Decoder side conversion of rate K vector back to rate L.
void resample_rate_L(const C2CONST *c2const, MODEL *model, float rate_K_vec[], float rate_K_sample_freqs_kHz[],
                     int K) {
    float rate_K_vec_term[NEWAMP1_K + 2], rate_K_sample_freqs_kHz_term[NEWAMP1_K + 2];
    float AmdB[MAX_AMP + 1], rate_L_sample_freqs_kHz[MAX_AMP + 1];
    int m, k;

    // terminate either end of the rate K vecs with 0dB points
    rate_K_vec_term[0] = rate_K_vec_term[K + 1] = 0.0;
    rate_K_sample_freqs_kHz_term[0] = 0.0;
    rate_K_sample_freqs_kHz_term[K + 1] = 4.0;

    for (k = 0; k < K; k++) {
        rate_K_vec_term[k + 1] = rate_K_vec[k];
        rate_K_sample_freqs_kHz_term[k + 1] = rate_K_sample_freqs_kHz[k];
    }

    for (m = 1; m <= model->L; m++) {
        rate_L_sample_freqs_kHz[m] = m * model->Wo * (c2const->Fs / 2000.0) / M_PI_;
    }

    interp_para(&AmdB[1], rate_K_sample_freqs_kHz_term, rate_K_vec_term, K + 2, &rate_L_sample_freqs_kHz[1], model->L);
    for (m = 1; m <= model->L; m++) {
        model->A[m] = POW10F(AmdB[m] / 20.0);
    }
}

// The phase spectrum of a magnitude spectrum, for newamp1's phase synthesis.
void determine_phase(const C2CONST *c2const, COMP H[], MODEL *model, int Nfft, const KissFft &fwd_cfg,
                     const KissFft &inv_cfg) {
    int i, m, b;
    int Ns = Nfft / 2 + 1;
    float Gdbfk[NEWAMP1_PHASE_NFFT / 2 + 1], sample_freqs_kHz[NEWAMP1_PHASE_NFFT / 2 + 1],
        phase[NEWAMP1_PHASE_NFFT / 2 + 1];
    float AmdB[MAX_AMP + 1], rate_L_sample_freqs_kHz[MAX_AMP + 1];

    for (m = 1; m <= model->L; m++) {
        AmdB[m] = 20.0 * log10f(model->A[m]);
        rate_L_sample_freqs_kHz[m] = (float)m * model->Wo * (c2const->Fs / 2000.0) / M_PI_;
    }

    for (i = 0; i < Ns; i++) {
        sample_freqs_kHz[i] = (c2const->Fs / 1000.0) * (float)i / Nfft;
    }

    interp_para(Gdbfk, &rate_L_sample_freqs_kHz[1], &AmdB[1], model->L, sample_freqs_kHz, Ns);
    mag_to_phase(phase, Gdbfk, Nfft, fwd_cfg, inv_cfg);

    for (m = 1; m <= model->L; m++) {
        b = floorf(0.5 + m * model->Wo * Nfft / (2.0 * M_PI_));
        H[m].real = cosf(phase[b]);
        H[m].imag = sinf(phase[b]);
    }
}

// "Front eq" equaliser, updated always, applied when eq_en.
void newamp1_eq(float rate_K_vec_no_mean[], float eq[], int K, int eq_en) {
    static const float ideal[] = {8, 10, 12, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, -20};
    float gain = 0.02;
    float update;

    for (int k = 0; k < K; k++) {
        update = rate_K_vec_no_mean[k] - ideal[k];
        eq[k] = (1.0 - gain) * eq[k] + gain * update;
        if (eq[k] < 0.0) eq[k] = 0.0;
        if (eq_en) rate_K_vec_no_mean[k] -= eq[k];
    }
}

// (linearly) interpolate 25Hz amplitude vectors back to 100Hz
void newamp1_interpolate(float interpolated_surface_[], float left_vec[], float right_vec[], int K) {
    int i, k;
    int M = 4;
    float c;

    for (i = 0, c = 1.0; i < M; i++, c -= 1.0 / M) {
        for (k = 0; k < K; k++) {
            interpolated_surface_[i * K + k] = left_vec[k] * c + right_vec[k] * (1.0 - c);
        }
    }
}

void newamp1_indexes_to_rate_K_vec(float rate_K_vec_[], float rate_K_vec_no_mean_[], float rate_K_sample_freqs_kHz[],
                                   int K, float *mean_, int indexes[], int post_filter_en) {
    int k;
    const float *codebook1 = kNewamp1VqCb[0].cb;
    const float *codebook2 = kNewamp1VqCb[1].cb;
    int n1 = indexes[0];
    int n2 = indexes[1];

    for (k = 0; k < K; k++) {
        rate_K_vec_no_mean_[k] = codebook1[K * n1 + k] + codebook2[K * n2 + k];
    }

    if (post_filter_en) post_filter_newamp1(rate_K_vec_no_mean_, rate_K_sample_freqs_kHz, K, 1.5);

    *mean_ = kNewamp1EnergyCb[0].cb[indexes[2]];

    for (k = 0; k < K; k++) {
        rate_K_vec_[k] = rate_K_vec_no_mean_[k] + *mean_;
    }
}

} // namespace

float ftomel(float fHz) {
    float mel = floorf(2595.0 * log10f(1.0 + fHz / 700.0) + 0.5);
    return mel;
}

void mel_sample_freqs_kHz(float rate_K_sample_freqs_kHz[], int K, float mel_start, float mel_end) {
    float step = (mel_end - mel_start) / (K - 1);
    float mel;
    int k;

    mel = mel_start;
    for (k = 0; k < K; k++) {
        rate_K_sample_freqs_kHz[k] = 0.7 * (POW10F(mel / 2595.0) - 1.0);
        mel += step;
    }
}

/*---------------------------------------------------------------------------*\
  newamp1_model_to_indexes(): the 700C encoder for one 40 ms frame - rate K
  vector, mean removed, (eq), two stage VQ, mean (energy) and log Wo
  quantised; Wo index 0 signals an unvoiced frame.
\*---------------------------------------------------------------------------*/
void newamp1_model_to_indexes(const C2CONST *c2const, int indexes[], MODEL *model, float rate_K_vec[],
                              float rate_K_sample_freqs_kHz[], int K, float *mean, float rate_K_vec_no_mean[],
                              float rate_K_vec_no_mean_[], float *se, float *eq, int eq_en) {
    int k;

    // convert variable rate L to fixed rate K
    resample_const_rate_f(c2const, model, rate_K_vec, rate_K_sample_freqs_kHz, K);

    // remove mean
    float sum = 0.0;
    for (k = 0; k < K; k++) sum += rate_K_vec[k];
    *mean = sum / K;
    for (k = 0; k < K; k++) rate_K_vec_no_mean[k] = rate_K_vec[k] - *mean;

    // update and optionally run "front eq" equaliser on before VQ
    newamp1_eq(rate_K_vec_no_mean, eq, K, eq_en);

    // two stage VQ
    rate_K_mbest_encode(indexes, rate_K_vec_no_mean, rate_K_vec_no_mean_, K, NEWAMP1_VQ_MBEST_DEPTH);

    // running sum of squared error for variance calculation
    for (k = 0; k < K; k++) *se += (float)pow(rate_K_vec_no_mean[k] - rate_K_vec_no_mean_[k], 2.0);

    // scalar quantise mean (effectively the frame energy)
    float w[1] = {1.0};
    float se_mean = 0;
    indexes[2] = quantise(kNewamp1EnergyCb[0].cb, mean, w, kNewamp1EnergyCb[0].k, kNewamp1EnergyCb[0].m, &se_mean);

    // scalar quantise Wo; the smallest index is stolen to signal unvoiced
    if (model->voiced) {
        int index = encode_log_Wo(c2const, model->Wo, 6);
        if (index == 0) {
            index = 1;
        }
        indexes[3] = index;
    } else {
        indexes[3] = 0;
    }
}

/*---------------------------------------------------------------------------*\
  newamp1_indexes_to_model(): the 700C decoder - four 10 ms models (and
  their synthesis filter phases H) from one frame's indexes, interpolated
  from the previous frame's.
\*---------------------------------------------------------------------------*/
void newamp1_indexes_to_model(const C2CONST *c2const, MODEL model_[], COMP H[], float *interpolated_surface_,
                              float prev_rate_K_vec_[], float *Wo_left, int *voicing_left,
                              float rate_K_sample_freqs_kHz[], int K, const KissFft &fwd_cfg,
                              const KissFft &inv_cfg, int indexes[], int post_filter_en) {
    float rate_K_vec_[NEWAMP1_K], rate_K_vec_no_mean_[NEWAMP1_K], mean_, Wo_right;
    int voicing_right, k;
    const int M = 4;

    // extract latest rate K vector
    newamp1_indexes_to_rate_K_vec(rate_K_vec_, rate_K_vec_no_mean_, rate_K_sample_freqs_kHz, K, &mean_, indexes,
                                  post_filter_en);

    // decode latest Wo and voicing
    if (indexes[3]) {
        Wo_right = decode_log_Wo(c2const, indexes[3], 6);
        voicing_right = 1;
    } else {
        Wo_right = 2.0 * M_PI_ / 100.0;
        voicing_right = 0;
    }

    // interpolate 25Hz rate K vec back to 100Hz
    float *left_vec = prev_rate_K_vec_;
    float *right_vec = rate_K_vec_;
    newamp1_interpolate(interpolated_surface_, left_vec, right_vec, K);

    // interpolate 25Hz v and Wo back to 100Hz
    float aWo_[M];
    int avoicing_[M], aL_[M], i;

    interp_Wo_v(aWo_, aL_, avoicing_, *Wo_left, Wo_right, *voicing_left, voicing_right);

    // back to rate L amplitudes, synthesise phase for each frame
    for (i = 0; i < M; i++) {
        model_[i].Wo = aWo_[i];
        model_[i].L = aL_[i];
        model_[i].voiced = avoicing_[i];

        resample_rate_L(c2const, &model_[i], &interpolated_surface_[K * i], rate_K_sample_freqs_kHz, K);
        determine_phase(c2const, &H[(MAX_AMP + 1) * i], &model_[i], NEWAMP1_PHASE_NFFT, fwd_cfg, inv_cfg);
    }

    // update memories for next time
    for (k = 0; k < K; k++) {
        prev_rate_K_vec_[k] = rate_K_vec_[k];
    }
    *Wo_left = Wo_right;
    *voicing_left = voicing_right;
}

// ============================================================================
//  pack.c - bit fields into a byte string, MSB first, optionally Gray coded
// ============================================================================

namespace {
const unsigned int WordSize = 8;
const unsigned int IndexMask = 0x7;
const unsigned int ShiftRight = 3;
} // namespace

void pack(unsigned char *bitArray, unsigned int *bitIndex, int field, unsigned int fieldWidth) {
    pack_natural_or_gray(bitArray, bitIndex, field, fieldWidth, 1);
}

void pack_natural_or_gray(unsigned char *bitArray, unsigned int *bitIndex, int field, unsigned int fieldWidth,
                          unsigned int gray) {
    if (gray) {
        // Convert the field to Gray code
        field = (field >> 1) ^ field;
    }

    do {
        unsigned int bI = *bitIndex;
        unsigned int bitsLeft = WordSize - (bI & IndexMask);
        unsigned int sliceWidth = bitsLeft < fieldWidth ? bitsLeft : fieldWidth;
        unsigned int wordIndex = bI >> ShiftRight;

        bitArray[wordIndex] |= ((unsigned char)((field >> (fieldWidth - sliceWidth)) << (bitsLeft - sliceWidth)));

        *bitIndex = bI + sliceWidth;
        fieldWidth -= sliceWidth;
    } while (fieldWidth != 0);
}

int unpack(const unsigned char *bitArray, unsigned int *bitIndex, unsigned int fieldWidth) {
    return unpack_natural_or_gray(bitArray, bitIndex, fieldWidth, 1);
}

int unpack_natural_or_gray(const unsigned char *bitArray, unsigned int *bitIndex, unsigned int fieldWidth,
                           unsigned int gray) {
    unsigned int field = 0;
    unsigned int t;

    do {
        unsigned int bI = *bitIndex;
        unsigned int bitsLeft = WordSize - (bI & IndexMask);
        unsigned int sliceWidth = bitsLeft < fieldWidth ? bitsLeft : fieldWidth;

        field |= (((bitArray[bI >> ShiftRight] >> (bitsLeft - sliceWidth)) & ((1u << sliceWidth) - 1))
                  << (fieldWidth - sliceWidth));

        *bitIndex = bI + sliceWidth;
        fieldWidth -= sliceWidth;
    } while (fieldWidth != 0);

    if (gray) {
        // Convert from Gray code to binary. Works for maximum 8-bit fields.
        t = field ^ (field >> 8);
        t ^= (t >> 4);
        t ^= (t >> 2);
        t ^= (t >> 1);
    } else {
        t = field;
    }

    return (int)t;
}

} // namespace c2
} // namespace codec
