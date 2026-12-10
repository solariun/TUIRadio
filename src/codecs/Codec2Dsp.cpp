// ============================================================================
//  tuiradio-codecs - Codec 2 signal processing (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
//  Ported to C++11 from codec2 (LGPL-2.1, Copyright (C) 2009-2017 David
//  Rowe; github.com/drowe67/codec2, see licenses/codec2) and its KISS FFT
//  (BSD-3-Clause, Mark Borgerding; notice below).  codec2's notice, below,
//  applies to the code taken from it.
// ----------------------------------------------------------------------------
//  File:   src/codecs/Codec2Dsp.cpp
//  Layer:  Library libtuiradio-codecs (internal: the Codec 2 port)
//
//  What this file does
//  -------------------
//  The sinusoidal model under every Codec 2 mode:
//    - KISS FFT (kiss_fft.c, kiss_fftr.c, codec2_fft.c): mixed radix complex
//      FFT and the real FFT built on it;
//    - NLP pitch estimation (nlp.c), 8 kHz only;
//    - analysis and synthesis (sine.c): windows, DFT, pitch refinement,
//      harmonic amplitudes, MBE voicing, overlap-add synthesis;
//    - LPC and LSP conversions (lpc.c, lsp.c);
//    - phase synthesis (phase.c), the background-noise post filter
//      (postfilter.c) and the decoder's interpolation (interp.c).
//
//  What changed from codec2
//  ------------------------
//  Variable-length arrays became fixed arrays of the largest size used;
//  malloc'd states became members; codec2_rand()'s static seed is now the
//  codec's, passed in by reference (two codecs no longer share one random
//  sequence; a single codec draws the same numbers as codec2 does).  The
//  16 kHz paths, the profiling, dump and machine-learning hooks are left
//  out.  asserts that only guard codec2's own invariants are dropped.  The
//  arithmetic is codec2's, expression for expression.
//
//  How it fits in
//  --------------
//  Called by Codec2.cpp (the modes) and Codec2Quant.cpp; see Codec2Dsp.h.
//
//  Contributing
//  ------------
//  Keep codec2's names, order of operations and types (see Codec2Dsp.h on
//  the libm wrappers); the tests compare with the original bit for bit.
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
/*
Copyright (c) 2003-2010, Mark Borgerding

All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

    * Redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation and/or
other materials provided with the distribution.
    * Neither the author nor the names of any contributors may be used to
endorse or promote products derived from this software without specific prior
written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#include "Codec2Dsp.h"

#include <cstring>

namespace codec {
namespace c2 {

// ============================================================================
//  KISS FFT (kiss_fft.c, _kiss_fft_guts.h floating point, kiss_fftr.c)
// ============================================================================

namespace {

// _kiss_fft_guts.h's macros, floating point.  Kept as one expression each:
// a compiler may fuse the products into the sum only inside an expression,
// so these must look like codec2's to round like codec2's.
inline void C_MUL(COMP &m, const COMP &a, const COMP &b) {
    m.real = a.real * b.real - a.imag * b.imag;
    m.imag = a.real * b.imag + a.imag * b.real;
}
inline void C_ADD(COMP &res, const COMP &a, const COMP &b) {
    res.real = a.real + b.real;
    res.imag = a.imag + b.imag;
}
inline void C_SUB(COMP &res, const COMP &a, const COMP &b) {
    res.real = a.real - b.real;
    res.imag = a.imag - b.imag;
}
inline void C_ADDTO(COMP &res, const COMP &a) {
    res.real += a.real;
    res.imag += a.imag;
}
inline void C_MULBYSCALAR(COMP &c, float s) {
    c.real *= s;
    c.imag *= s;
}
inline float S_MUL(float a, float b) { return a * b; }
// KISS_FFT_COS / KISS_FFT_SIN take the phase as given (double or float)
// and call cosf/sinf, i.e. round it to float first.
inline void kf_cexp(COMP *x, float phase) {
    x->real = cosf(phase);
    x->imag = sinf(phase);
}

// kf_factor(): powers of 4, then 2, then odd primes.
void kf_factor(int n, int *facbuf) {
    int p = 4;
    double floor_sqrt;
    floor_sqrt = floorf(sqrtf((double)n));
    do {
        while (n % p) {
            switch (p) {
            case 4: p = 2; break;
            case 2: p = 3; break;
            default: p += 2; break;
            }
            if (p > floor_sqrt) p = n; // no more factors, skip to end
        }
        n /= p;
        *facbuf++ = p;
        *facbuf++ = n;
    } while (n > 1);
}

} // namespace

void KissFft::init(int nfft, int inverse) {
    nfft_ = nfft;
    inverse_ = inverse;
    twiddles_.assign((std::size_t)nfft, COMP());
    for (int i = 0; i < nfft; ++i) {
        const double pi = 3.141592653589793238462643383279502884197169399375105820974944;
        double phase = -2 * pi * i / nfft;
        if (inverse_) phase *= -1;
        kf_cexp(&twiddles_[(std::size_t)i], phase);
    }
    for (int i = 0; i < 64; ++i) factors_[i] = 0;
    kf_factor(nfft, factors_);
}

void KissFft::bfly2(COMP *Fout, const std::size_t fstride, int m) const {
    COMP *Fout2;
    const COMP *tw1 = &twiddles_[0];
    COMP t;
    Fout2 = Fout + m;
    do {
        C_MUL(t, *Fout2, *tw1);
        tw1 += fstride;
        C_SUB(*Fout2, *Fout, t);
        C_ADDTO(*Fout, t);
        ++Fout2;
        ++Fout;
    } while (--m);
}

void KissFft::bfly4(COMP *Fout, const std::size_t fstride, const std::size_t m) const {
    const COMP *tw1, *tw2, *tw3;
    COMP scratch[6];
    std::size_t k = m;
    const std::size_t m2 = 2 * m;
    const std::size_t m3 = 3 * m;

    tw3 = tw2 = tw1 = &twiddles_[0];

    do {
        C_MUL(scratch[0], Fout[m], *tw1);
        C_MUL(scratch[1], Fout[m2], *tw2);
        C_MUL(scratch[2], Fout[m3], *tw3);

        C_SUB(scratch[5], *Fout, scratch[1]);
        C_ADDTO(*Fout, scratch[1]);
        C_ADD(scratch[3], scratch[0], scratch[2]);
        C_SUB(scratch[4], scratch[0], scratch[2]);
        C_SUB(Fout[m2], *Fout, scratch[3]);
        tw1 += fstride;
        tw2 += fstride * 2;
        tw3 += fstride * 3;
        C_ADDTO(*Fout, scratch[3]);

        if (inverse_) {
            Fout[m].real = scratch[5].real - scratch[4].imag;
            Fout[m].imag = scratch[5].imag + scratch[4].real;
            Fout[m3].real = scratch[5].real + scratch[4].imag;
            Fout[m3].imag = scratch[5].imag - scratch[4].real;
        } else {
            Fout[m].real = scratch[5].real + scratch[4].imag;
            Fout[m].imag = scratch[5].imag - scratch[4].real;
            Fout[m3].real = scratch[5].real - scratch[4].imag;
            Fout[m3].imag = scratch[5].imag + scratch[4].real;
        }
        ++Fout;
    } while (--k);
}

void KissFft::bfly3(COMP *Fout, const std::size_t fstride, std::size_t m) const {
    std::size_t k = m;
    const std::size_t m2 = 2 * m;
    const COMP *tw1, *tw2;
    COMP scratch[5];
    COMP epi3;
    epi3 = twiddles_[fstride * m];

    tw1 = tw2 = &twiddles_[0];

    do {
        C_MUL(scratch[1], Fout[m], *tw1);
        C_MUL(scratch[2], Fout[m2], *tw2);

        C_ADD(scratch[3], scratch[1], scratch[2]);
        C_SUB(scratch[0], scratch[1], scratch[2]);
        tw1 += fstride;
        tw2 += fstride * 2;

        Fout[m].real = Fout->real - ((scratch[3].real) * .5);
        Fout[m].imag = Fout->imag - ((scratch[3].imag) * .5);

        C_MULBYSCALAR(scratch[0], epi3.imag);

        C_ADDTO(*Fout, scratch[3]);

        Fout[m2].real = Fout[m].real + scratch[0].imag;
        Fout[m2].imag = Fout[m].imag - scratch[0].real;

        Fout[m].real -= scratch[0].imag;
        Fout[m].imag += scratch[0].real;

        ++Fout;
    } while (--k);
}

void KissFft::bfly5(COMP *Fout, const std::size_t fstride, int m) const {
    COMP *Fout0, *Fout1, *Fout2, *Fout3, *Fout4;
    int u;
    COMP scratch[13];
    const COMP *twiddles = &twiddles_[0];
    const COMP *tw;
    COMP ya, yb;
    ya = twiddles[fstride * (std::size_t)m];
    yb = twiddles[fstride * 2 * (std::size_t)m];

    Fout0 = Fout;
    Fout1 = Fout0 + m;
    Fout2 = Fout0 + 2 * m;
    Fout3 = Fout0 + 3 * m;
    Fout4 = Fout0 + 4 * m;

    tw = twiddles;
    for (u = 0; u < m; ++u) {
        scratch[0] = *Fout0;

        C_MUL(scratch[1], *Fout1, tw[(std::size_t)u * fstride]);
        C_MUL(scratch[2], *Fout2, tw[2 * (std::size_t)u * fstride]);
        C_MUL(scratch[3], *Fout3, tw[3 * (std::size_t)u * fstride]);
        C_MUL(scratch[4], *Fout4, tw[4 * (std::size_t)u * fstride]);

        C_ADD(scratch[7], scratch[1], scratch[4]);
        C_SUB(scratch[10], scratch[1], scratch[4]);
        C_ADD(scratch[8], scratch[2], scratch[3]);
        C_SUB(scratch[9], scratch[2], scratch[3]);

        Fout0->real += scratch[7].real + scratch[8].real;
        Fout0->imag += scratch[7].imag + scratch[8].imag;

        scratch[5].real = scratch[0].real + S_MUL(scratch[7].real, ya.real) + S_MUL(scratch[8].real, yb.real);
        scratch[5].imag = scratch[0].imag + S_MUL(scratch[7].imag, ya.real) + S_MUL(scratch[8].imag, yb.real);

        scratch[6].real = S_MUL(scratch[10].imag, ya.imag) + S_MUL(scratch[9].imag, yb.imag);
        scratch[6].imag = -S_MUL(scratch[10].real, ya.imag) - S_MUL(scratch[9].real, yb.imag);

        C_SUB(*Fout1, scratch[5], scratch[6]);
        C_ADD(*Fout4, scratch[5], scratch[6]);

        scratch[11].real = scratch[0].real + S_MUL(scratch[7].real, yb.real) + S_MUL(scratch[8].real, ya.real);
        scratch[11].imag = scratch[0].imag + S_MUL(scratch[7].imag, yb.real) + S_MUL(scratch[8].imag, ya.real);
        scratch[12].real = -S_MUL(scratch[10].imag, yb.imag) + S_MUL(scratch[9].imag, ya.imag);
        scratch[12].imag = S_MUL(scratch[10].real, yb.imag) - S_MUL(scratch[9].real, ya.imag);

        C_ADD(*Fout2, scratch[11], scratch[12]);
        C_SUB(*Fout3, scratch[11], scratch[12]);

        ++Fout0;
        ++Fout1;
        ++Fout2;
        ++Fout3;
        ++Fout4;
    }
}

// Not reached by the sizes Codec 2 uses (512, 256, 128: radix 4 and 2); kept
// so the FFT stays a general mixed-radix one.
void KissFft::bflyGeneric(COMP *Fout, const std::size_t fstride, int m, int p) const {
    int u, k, q1, q;
    const COMP *twiddles = &twiddles_[0];
    COMP t;
    int Norig = nfft_;
    std::vector<COMP> scratch((std::size_t)p);

    for (u = 0; u < m; ++u) {
        k = u;
        for (q1 = 0; q1 < p; ++q1) {
            scratch[(std::size_t)q1] = Fout[k];
            k += m;
        }

        k = u;
        for (q1 = 0; q1 < p; ++q1) {
            int twidx = 0;
            Fout[k] = scratch[0];
            for (q = 1; q < p; ++q) {
                twidx += (int)fstride * k;
                if (twidx >= Norig) twidx -= Norig;
                C_MUL(t, scratch[(std::size_t)q], twiddles[twidx]);
                C_ADDTO(Fout[k], t);
            }
            k += m;
        }
    }
}

void KissFft::work(COMP *Fout, const COMP *f, const std::size_t fstride, const int *factors) const {
    COMP *Fout_beg = Fout;
    const int p = *factors++; // the radix
    const int m = *factors++; // stage's fft length/p
    const COMP *Fout_end = Fout + p * m;

    if (m == 1) {
        do {
            *Fout = *f;
            f += fstride;
        } while (++Fout != Fout_end);
    } else {
        do {
            // DFT of size m*p performed by doing p instances of smaller DFTs
            // of size m, each one takes a decimated version of the input
            work(Fout, f, fstride * (std::size_t)p, factors);
            f += fstride;
        } while ((Fout += m) != Fout_end);
    }

    Fout = Fout_beg;

    // recombine the p smaller DFTs
    switch (p) {
    case 2: bfly2(Fout, fstride, m); break;
    case 3: bfly3(Fout, fstride, (std::size_t)m); break;
    case 4: bfly4(Fout, fstride, (std::size_t)m); break;
    case 5: bfly5(Fout, fstride, m); break;
    default: bflyGeneric(Fout, fstride, m, p); break;
    }
}

void KissFft::run(const COMP *fin, COMP *fout) const { work(fout, fin, 1, factors_); }

void KissFftr::init(int nfft, int inverse) {
    nfft >>= 1;
    sub_.init(nfft, inverse);
    tmpbuf_.assign((std::size_t)nfft, COMP());
    packed_.assign((std::size_t)nfft, COMP());
    superTwiddles_.assign((std::size_t)(nfft / 2), COMP());
    for (int i = 0; i < nfft / 2; ++i) {
        float phase = -3.14159265358979323846264338327 * ((float)(i + 1) / nfft + .5);
        if (inverse) phase *= -1;
        kf_cexp(&superTwiddles_[(std::size_t)i], phase);
    }
}

void KissFftr::forward(const float *timedata, COMP *freqdata) {
    int k, ncfft;
    COMP fpnk, fpk, f1k, f2k, tw, tdc;

    ncfft = sub_.nfft();

    // kiss_fftr reads the reals as ncfft complex pairs; copied here rather
    // than aliased (a copy is exact).
    for (k = 0; k < ncfft; ++k) {
        packed_[(std::size_t)k].real = timedata[2 * k];
        packed_[(std::size_t)k].imag = timedata[2 * k + 1];
    }
    sub_.run(&packed_[0], &tmpbuf_[0]);

    tdc.real = tmpbuf_[0].real;
    tdc.imag = tmpbuf_[0].imag;
    freqdata[0].real = tdc.real + tdc.imag;
    freqdata[ncfft].real = tdc.real - tdc.imag;
    freqdata[ncfft].imag = freqdata[0].imag = 0;

    for (k = 1; k <= ncfft / 2; ++k) {
        fpk = tmpbuf_[(std::size_t)k];
        fpnk.real = tmpbuf_[(std::size_t)(ncfft - k)].real;
        fpnk.imag = -tmpbuf_[(std::size_t)(ncfft - k)].imag;

        C_ADD(f1k, fpk, fpnk);
        C_SUB(f2k, fpk, fpnk);
        C_MUL(tw, f2k, superTwiddles_[(std::size_t)(k - 1)]);

        freqdata[k].real = ((f1k.real + tw.real) * .5);
        freqdata[k].imag = ((f1k.imag + tw.imag) * .5);
        freqdata[ncfft - k].real = ((f1k.real - tw.real) * .5);
        freqdata[ncfft - k].imag = ((tw.imag - f1k.imag) * .5);
    }
}

void KissFftr::inverse(const COMP *freqdata, float *timedata) {
    int k, ncfft;

    ncfft = sub_.nfft();

    tmpbuf_[0].real = freqdata[0].real + freqdata[ncfft].real;
    tmpbuf_[0].imag = freqdata[0].real - freqdata[ncfft].real;

    for (k = 1; k <= ncfft / 2; ++k) {
        COMP fk, fnkc, fek, fok, tmp;
        fk = freqdata[k];
        fnkc.real = freqdata[ncfft - k].real;
        fnkc.imag = -freqdata[ncfft - k].imag;

        C_ADD(fek, fk, fnkc);
        C_SUB(tmp, fk, fnkc);
        C_MUL(fok, tmp, superTwiddles_[(std::size_t)(k - 1)]);
        C_ADD(tmpbuf_[(std::size_t)k], fek, fok);
        C_SUB(tmpbuf_[(std::size_t)(ncfft - k)], fek, fok);
        tmpbuf_[(std::size_t)(ncfft - k)].imag *= -1;
    }
    sub_.run(&tmpbuf_[0], &packed_[0]);
    for (k = 0; k < ncfft; ++k) {
        timedata[2 * k] = packed_[(std::size_t)k].real;
        timedata[2 * k + 1] = packed_[(std::size_t)k].imag;
    }
}

void fft_inplace(const KissFft &cfg, COMP *inout) {
    COMP in[512];
    std::memcpy(in, inout, (std::size_t)cfg.nfft() * sizeof(COMP));
    cfg.run(in, inout);
}

// ============================================================================
//  nlp.c - Non Linear Pitch estimation
// ============================================================================

namespace {

const double COEFF = 0.95;   // notch filter parameter
const int PE_FFT_SIZE = 512; // DFT size for pitch estimation
const int SAMPLE_RATE = 8000;
const double CNLP = 0.3;     // post processor constant

// 48 tap 600Hz low pass FIR filter coefficients
const float nlp_fir[] = {
    -1.0818124e-03, -1.1008344e-03, -9.2768838e-04, -4.2289438e-04, 5.5034190e-04,  2.0029849e-03,
    3.7058509e-03,  5.1449415e-03,  5.5924666e-03,  4.3036754e-03,  8.0284511e-04,  -4.8204610e-03,
    -1.1705810e-02, -1.8199275e-02, -2.2065282e-02, -2.0920610e-02, -1.2808831e-02, 3.2204775e-03,
    2.6683811e-02,  5.5520624e-02,  8.6305944e-02,  1.1480192e-01,  1.3674206e-01,  1.4867556e-01,
    1.4867556e-01,  1.3674206e-01,  1.1480192e-01,  8.6305944e-02,  5.5520624e-02,  2.6683811e-02,
    3.2204775e-03,  -1.2808831e-02, -2.0920610e-02, -2.2065282e-02, -1.8199275e-02, -1.1705810e-02,
    -4.8204610e-03, 8.0284511e-04,  4.3036754e-03,  5.5924666e-03,  5.1449415e-03,  3.7058509e-03,
    2.0029849e-03,  5.5034190e-04,  -4.2289438e-04, -9.2768838e-04, -1.1008344e-03, -1.0818124e-03};

/*---------------------------------------------------------------------------*\
  post_process_sub_multiples()

  Given the global maximma of Fw[] we search integer submultiples for
  local maxima.  If local maxima exist and they are above an
  experimentally derived threshold (OK a magic number I pulled out of
  the air) we choose the submultiple as the F0 estimate.
\*---------------------------------------------------------------------------*/
float post_process_sub_multiples(COMP Fw[], int pmin, int pmax, float gmax, int gmax_bin, float *prev_f0) {
    int min_bin, cmax_bin;
    int mult;
    float thresh, best_f0;
    int b, bmin, bmax, lmax_bin;
    float lmax;
    int prev_f0_bin;
    (void)pmin;

    // post process estimate by searching submultiples
    mult = 2;
    min_bin = PE_FFT_SIZE * NLP::DEC / pmax;
    cmax_bin = gmax_bin;
    prev_f0_bin = *prev_f0 * (PE_FFT_SIZE * NLP::DEC) / SAMPLE_RATE;

    while (gmax_bin / mult >= min_bin) {
        b = gmax_bin / mult; // determine search interval
        bmin = 0.8 * b;
        bmax = 1.2 * b;
        if (bmin < min_bin) bmin = min_bin;

        // lower threshold to favour previous frames pitch estimate,
        // this is a form of pitch tracking
        if ((prev_f0_bin > bmin) && (prev_f0_bin < bmax))
            thresh = CNLP * 0.5 * gmax;
        else
            thresh = CNLP * gmax;

        lmax = 0;
        lmax_bin = bmin;
        for (b = bmin; b <= bmax; b++) // look for maximum in interval
            if (Fw[b].real > lmax) {
                lmax = Fw[b].real;
                lmax_bin = b;
            }

        if (lmax > thresh)
            if ((lmax > Fw[lmax_bin - 1].real) && (lmax > Fw[lmax_bin + 1].real)) {
                cmax_bin = lmax_bin;
            }

        mult++;
    }

    best_f0 = (float)cmax_bin * SAMPLE_RATE / (PE_FFT_SIZE * NLP::DEC);

    return best_f0;
}

} // namespace

void nlp_create(NLP &nlp, const C2CONST *c2const) {
    int i;
    int m = c2const->m_pitch;
    int Fs = c2const->Fs;

    nlp.Fs = Fs;
    nlp.m = m;
    for (i = 0; i < NLP::PMAX_M / NLP::DEC; i++) nlp.w[i] = 0.0;
    for (i = 0; i < m / NLP::DEC; i++) {
        nlp.w[i] = 0.5 - 0.5 * cosf(2 * PI * i / (m / NLP::DEC - 1));
    }

    for (i = 0; i < NLP::PMAX_M; i++) nlp.sq[i] = 0.0;
    nlp.mem_x = 0.0;
    nlp.mem_y = 0.0;
    for (i = 0; i < NLP::NLP_NTAP; i++) nlp.mem_fir[i] = 0.0;

    nlp.fft_cfg.init(PE_FFT_SIZE, 0);
}

/*---------------------------------------------------------------------------*\
  nlp()

  Determines the pitch in samples using the Non Linear Pitch (NLP)
  algorithm [1]. Returns the fundamental in Hz.  Note that the actual
  pitch estimate is for the centre of the M sample Sn[] vector, not
  the current N sample input vector.

  [1] http://rowetel.com/downloads/1997_rowe_phd_thesis.pdf Chapter 4
\*---------------------------------------------------------------------------*/
float nlp(NLP &nlp, float Sn[], int n, float *pitch, COMP Sw[], float W[], float *prev_f0) {
    float notch;           // current notch filter output
    COMP Fw[PE_FFT_SIZE];  // DFT of squared signal (input/output)
    float gmax;
    int gmax_bin;
    int m, i, j;
    float best_f0;
    (void)Sw;
    (void)W;

    m = nlp.m;

    // Square latest input samples (8 kHz only here)
    for (i = m - n; i < m; i++) {
        nlp.sq[i] = Sn[i] * Sn[i];
    }

    for (i = m - n; i < m; i++) { // notch filter at DC
        notch = nlp.sq[i] - nlp.mem_x;
        notch += COEFF * nlp.mem_y;
        nlp.mem_x = nlp.sq[i];
        nlp.mem_y = notch;
        nlp.sq[i] = notch + 1.0; // codec2: keeps kiss_fft fast on all-zero input
    }

    for (i = m - n; i < m; i++) { // FIR filter vector
        for (j = 0; j < NLP::NLP_NTAP - 1; j++) nlp.mem_fir[j] = nlp.mem_fir[j + 1];
        nlp.mem_fir[NLP::NLP_NTAP - 1] = nlp.sq[i];

        nlp.sq[i] = 0.0;
        for (j = 0; j < NLP::NLP_NTAP; j++) nlp.sq[i] += nlp.mem_fir[j] * nlp_fir[j];
    }

    // Decimate and DFT
    for (i = 0; i < PE_FFT_SIZE; i++) {
        Fw[i].real = 0.0;
        Fw[i].imag = 0.0;
    }
    for (i = 0; i < m / NLP::DEC; i++) {
        Fw[i].real = nlp.sq[i * NLP::DEC] * nlp.w[i];
    }

    fft_inplace(nlp.fft_cfg, Fw);

    for (i = 0; i < PE_FFT_SIZE; i++) Fw[i].real = Fw[i].real * Fw[i].real + Fw[i].imag * Fw[i].imag;

    int pmin = floor(SAMPLE_RATE * P_MIN_S);
    int pmax = floor(SAMPLE_RATE * P_MAX_S);

    // find global peak
    gmax = 0.0;
    gmax_bin = PE_FFT_SIZE * NLP::DEC / pmax;
    for (i = PE_FFT_SIZE * NLP::DEC / pmax; i <= PE_FFT_SIZE * NLP::DEC / pmin; i++) {
        if (Fw[i].real > gmax) {
            gmax = Fw[i].real;
            gmax_bin = i;
        }
    }

    best_f0 = post_process_sub_multiples(Fw, pmin, pmax, gmax, gmax_bin, prev_f0);

    // Shift samples in buffer to make room for new samples
    for (i = 0; i < m - n; i++) nlp.sq[i] = nlp.sq[i + n];

    // return pitch period in samples and F0 estimate
    *pitch = (float)nlp.Fs / best_f0;

    *prev_f0 = best_f0;

    return (best_f0);
}

// ============================================================================
//  sine.c - sinusoidal analysis and synthesis
// ============================================================================

namespace {

void hs_pitch_refinement(MODEL *model, COMP Sw[], float pmin, float pmax, float pstep) {
    int m;             // loop variable
    int b;             // bin for current harmonic centre
    float E;           // energy for current pitch
    float Wo;          // current "test" fundamental freq.
    float Wom;         // Wo that maximises E
    float Em;          // mamimum energy
    float r, one_on_r; // number of rads/bin
    float p;           // current pitch

    // Initialisation
    model->L = PI / model->Wo; // use initial pitch est. for L
    Wom = model->Wo;
    Em = 0.0;
    r = TWO_PI / FFT_ENC;
    one_on_r = 1.0 / r;

    // Determine harmonic sum for a range of Wo values
    for (p = pmin; p <= pmax; p += pstep) {
        E = 0.0;
        Wo = TWO_PI / p;

        float bFloat = Wo * one_on_r;
        float currentBFloat = bFloat;

        // Sum harmonic magnitudes
        for (m = 1; m <= model->L; m++) {
            b = (int)(currentBFloat + 0.5);
            E += Sw[b].real * Sw[b].real + Sw[b].imag * Sw[b].imag;
            currentBFloat += bFloat;
        }
        // Compare to see if this is a maximum
        if (E > Em) {
            Em = E;
            Wom = Wo;
        }
    }

    model->Wo = Wom;
}

} // namespace

C2CONST c2const_create(int Fs, float framelength_s) {
    C2CONST c2const;

    c2const.Fs = Fs;
    c2const.n_samp = round(Fs * framelength_s);
    c2const.max_amp = floor(Fs * P_MAX_S / 2);
    c2const.p_min = floor(Fs * P_MIN_S);
    c2const.p_max = floor(Fs * P_MAX_S);
    c2const.m_pitch = floor(Fs * M_PITCH_S);
    c2const.Wo_min = TWO_PI / c2const.p_max;
    c2const.Wo_max = TWO_PI / c2const.p_min;
    c2const.nw = (Fs == 8000) ? 279 : 511;
    c2const.tw = Fs * TW_S;
    return c2const;
}

/*---------------------------------------------------------------------------*\
  make_analysis_window: the time domain analysis window and its DFT
  (Hamming window centred on the M-sample pitch analysis window).
\*---------------------------------------------------------------------------*/
void make_analysis_window(const C2CONST *c2const, const KissFft &fft_fwd_cfg, float w[], float W[]) {
    float m;
    COMP wshift[FFT_ENC];
    int i, j;
    int m_pitch = c2const->m_pitch;
    int nw = c2const->nw;

    m = 0.0;
    for (i = 0; i < m_pitch / 2 - nw / 2; i++) w[i] = 0.0;
    for (i = m_pitch / 2 - nw / 2, j = 0; i < m_pitch / 2 + nw / 2; i++, j++) {
        w[i] = 0.5 - 0.5 * cosf(TWO_PI * j / (nw - 1));
        m += w[i] * w[i];
    }
    for (i = m_pitch / 2 + nw / 2; i < m_pitch; i++) w[i] = 0.0;

    // Normalise - makes freq domain amplitude estimation straight forward
    m = 1.0 / sqrtf(m * FFT_ENC);
    for (i = 0; i < m_pitch; i++) {
        w[i] *= m;
    }

    // DFT of the window, modulo FFT_ENC shifted so its imaginary part is 0
    COMP temp[FFT_ENC];

    for (i = 0; i < FFT_ENC; i++) {
        wshift[i].real = 0.0;
        wshift[i].imag = 0.0;
    }
    for (i = 0; i < nw / 2; i++) wshift[i].real = w[i + m_pitch / 2];
    for (i = FFT_ENC - nw / 2, j = m_pitch / 2 - nw / 2; i < FFT_ENC; i++, j++) wshift[i].real = w[j];

    fft_fwd_cfg.run(wshift, temp);

    // Re-arrange W[] to be symmetrical about FFT_ENC/2
    for (i = 0; i < FFT_ENC / 2; i++) {
        W[i] = temp[i + FFT_ENC / 2].real;
        W[i + FFT_ENC / 2] = temp[i].real;
    }
}

void dft_speech(const C2CONST *c2const, const KissFft &fft_fwd_cfg, COMP Sw[], float Sn[], float w[]) {
    int i;
    int m_pitch = c2const->m_pitch;
    int nw = c2const->nw;

    for (i = 0; i < FFT_ENC; i++) {
        Sw[i].real = 0.0;
        Sw[i].imag = 0.0;
    }

    // Centre analysis window on time axis: 2nd half to the start of the
    // FFT input, 1st half to its end
    for (i = 0; i < nw / 2; i++) Sw[i].real = Sn[i + m_pitch / 2] * w[i + m_pitch / 2];
    for (i = 0; i < nw / 2; i++)
        Sw[FFT_ENC - nw / 2 + i].real = Sn[i + m_pitch / 2 - nw / 2] * w[i + m_pitch / 2 - nw / 2];

    fft_inplace(fft_fwd_cfg, Sw);
}

void two_stage_pitch_refinement(const C2CONST *c2const, MODEL *model, COMP Sw[]) {
    float pmin, pmax, pstep; // pitch refinement minimum, maximum and step

    // Coarse refinement
    pmax = TWO_PI / model->Wo + 5;
    pmin = TWO_PI / model->Wo - 5;
    pstep = 1.0;
    hs_pitch_refinement(model, Sw, pmin, pmax, pstep);

    // Fine refinement
    pmax = TWO_PI / model->Wo + 1;
    pmin = TWO_PI / model->Wo - 1;
    pstep = 0.25;
    hs_pitch_refinement(model, Sw, pmin, pmax, pstep);

    // Limit range
    if (model->Wo < TWO_PI / c2const->p_max) model->Wo = TWO_PI / c2const->p_max;
    if (model->Wo > TWO_PI / c2const->p_min) model->Wo = TWO_PI / c2const->p_min;

    model->L = floorf(PI / model->Wo);

    // trap occasional round off issues with floorf()
    if (model->Wo * model->L >= 0.95 * PI) {
        model->L--;
    }
}

void estimate_amplitudes(MODEL *model, COMP Sw[], float W[], int est_phase) {
    int i, m;   // loop variables
    int am, bm; // bounds of current harmonic
    float den;  // denominator of amplitude expression
    (void)W;

    float r = TWO_PI / FFT_ENC;
    float one_on_r = 1.0 / r;

    for (m = 1; m <= model->L; m++) {
        // Estimate ampltude of harmonic
        den = 0.0;
        am = (int)((m - 0.5) * model->Wo * one_on_r + 0.5);
        bm = (int)((m + 0.5) * model->Wo * one_on_r + 0.5);

        for (i = am; i < bm; i++) {
            den += Sw[i].real * Sw[i].real + Sw[i].imag * Sw[i].imag;
        }

        model->A[m] = sqrtf(den);

        if (est_phase) {
            int b = (int)(m * model->Wo / r + 0.5); // DFT bin of centre of current harmonic
            model->phi[m] = atan2f(Sw[b].imag, Sw[b].real);
        }
    }
}

/*---------------------------------------------------------------------------*\
  est_voicing_mbe(): the MBE voicing decision (SNR of a fully voiced fit over
  the first 1000 Hz), with codec2's low/high energy post processing.
\*---------------------------------------------------------------------------*/
float est_voicing_mbe(const C2CONST *c2const, MODEL *model, COMP Sw[], float W[]) {
    int l, al, bl, m; // loop variables
    COMP Am;          // amplitude sample for this band
    int offset;       // centers Hw[] about current harmonic
    float den;        // denominator of Am expression
    float error;      // accumulated error between original and synthesised
    float Wo;
    float sig, snr;
    float elow, ehigh, eratio;
    float sixty;
    COMP Ew;
    Ew.real = 0;
    Ew.imag = 0;

    int l_1000hz = model->L * 1000.0 / (c2const->Fs / 2);
    sig = 1E-4;
    for (l = 1; l <= l_1000hz; l++) {
        sig += model->A[l] * model->A[l];
    }

    Wo = model->Wo;
    error = 1E-4;

    // Just test across the harmonics in the first 1000 Hz
    for (l = 1; l <= l_1000hz; l++) {
        Am.real = 0.0;
        Am.imag = 0.0;
        den = 0.0;
        al = ceilf((l - 0.5) * Wo * FFT_ENC / TWO_PI);
        bl = ceilf((l + 0.5) * Wo * FFT_ENC / TWO_PI);

        // Estimate amplitude of harmonic assuming harmonic is totally voiced
        offset = FFT_ENC / 2 - l * Wo * FFT_ENC / TWO_PI + 0.5;
        for (m = al; m < bl; m++) {
            Am.real += Sw[m].real * W[offset + m];
            Am.imag += Sw[m].imag * W[offset + m];
            den += W[offset + m] * W[offset + m];
        }

        Am.real = Am.real / den;
        Am.imag = Am.imag / den;

        // Determine error between estimated harmonic and original
        for (m = al; m < bl; m++) {
            Ew.real = Sw[m].real - Am.real * W[offset + m];
            Ew.imag = Sw[m].imag - Am.imag * W[offset + m];
            error += Ew.real * Ew.real;
            error += Ew.imag * Ew.imag;
        }
    }

    snr = 10.0 * log10f(sig / error);
    if (snr > V_THRESH)
        model->voiced = 1;
    else
        model->voiced = 0;

    // post processing: the ratio of low to high frequency energy catches
    // gross voicing errors
    int l_2000hz = model->L * 2000.0 / (c2const->Fs / 2);
    int l_4000hz = model->L * 4000.0 / (c2const->Fs / 2);
    elow = ehigh = 1E-4;
    for (l = 1; l <= l_2000hz; l++) {
        elow += model->A[l] * model->A[l];
    }
    for (l = l_2000hz; l <= l_4000hz; l++) {
        ehigh += model->A[l] * model->A[l];
    }
    eratio = 10.0 * log10f(elow / ehigh);

    // Type 1 errors: strongly V speech accidentally declared UV
    if (model->voiced == 0)
        if (eratio > 10.0) model->voiced = 1;

    // Type 2 errors: strongly UV speech accidentally declared V, often a
    // low (50 Hz) pitch estimate for UV speech
    if (model->voiced == 1) {
        if (eratio < -10.0) model->voiced = 0;
        sixty = 60.0 * TWO_PI / c2const->Fs;
        if ((eratio < -4.0) && (model->Wo <= sixty)) model->voiced = 0;
    }

    return snr;
}

void make_synthesis_window(const C2CONST *c2const, float Pn[]) {
    int i;
    float win;
    int n_samp = c2const->n_samp;
    int tw = c2const->tw;

    // Generate Parzen window in time domain
    win = 0.0;
    for (i = 0; i < n_samp / 2 - tw; i++) Pn[i] = 0.0;
    win = 0.0;
    for (i = n_samp / 2 - tw; i < n_samp / 2 + tw; win += 1.0 / (2 * tw), i++) Pn[i] = win;
    for (i = n_samp / 2 + tw; i < 3 * n_samp / 2 - tw; i++) Pn[i] = 1.0;
    win = 1.0;
    for (i = 3 * n_samp / 2 - tw; i < 3 * n_samp / 2 + tw; win -= 1.0 / (2 * tw), i++) Pn[i] = win;
    for (i = 3 * n_samp / 2 + tw; i < 2 * n_samp; i++) Pn[i] = 0.0;
}

/*---------------------------------------------------------------------------*\
  synthesise(): the speech of one frame from the sinusoidal model, in the
  frequency domain, overlap-added with the trapezoidal window.
\*---------------------------------------------------------------------------*/
void synthesise(int n_samp, KissFftr &fftr_inv_cfg, float Sn_[], MODEL *model, float Pn[], int shift) {
    int i, l, j, b;            // loop variables
    COMP Sw_[FFT_DEC / 2 + 1]; // DFT of synthesised signal
    float sw_[FFT_DEC];        // synthesised signal

    if (shift) {
        // Update memories
        for (i = 0; i < n_samp - 1; i++) {
            Sn_[i] = Sn_[i + n_samp];
        }
        Sn_[n_samp - 1] = 0.0;
    }

    for (i = 0; i < FFT_DEC / 2 + 1; i++) {
        Sw_[i].real = 0.0;
        Sw_[i].imag = 0.0;
    }

    // Now set up frequency domain synthesised speech
    for (l = 1; l <= model->L; l++) {
        b = (int)(l * model->Wo * FFT_DEC / TWO_PI + 0.5);
        if (b > ((FFT_DEC / 2) - 1)) {
            b = (FFT_DEC / 2) - 1;
        }
        Sw_[b].real = model->A[l] * cosf(model->phi[l]);
        Sw_[b].imag = model->A[l] * sinf(model->phi[l]);
    }

    // Perform inverse DFT
    fftr_inv_cfg.inverse(Sw_, sw_);

    // Overlap add to previous samples (codec2's FFTI_FACTOR is 1.0f with KISS)
    const float FFTI_FACTOR = 1.0f;
    for (i = 0; i < n_samp - 1; i++) {
        Sn_[i] += sw_[FFT_DEC - n_samp + 1 + i] * Pn[i] * FFTI_FACTOR;
    }

    if (shift)
        for (i = n_samp - 1, j = 0; i < 2 * n_samp; i++, j++) Sn_[i] = sw_[j] * Pn[i] * FFTI_FACTOR;
    else
        for (i = n_samp - 1, j = 0; i < 2 * n_samp; i++, j++) Sn_[i] += sw_[j] * Pn[i] * FFTI_FACTOR;
}

// codec2 keeps "next" in an unsigned long (64 bits on LP64): the bits it
// returns (16..30) depend only on the low 32 bits, so 32 bits give the same
// sequence everywhere.
int codec2_rand(std::uint32_t &next) {
    next = next * 1103515245u + 12345u;
    return (int)((unsigned)(next / 65536) % 32768);
}

// ============================================================================
//  lpc.c, lsp.c
// ============================================================================

void autocorrelate(float Sn[], float Rn[], int Nsam, int order) {
    int i, j; // loop variables

    for (j = 0; j < order + 1; j++) {
        Rn[j] = 0.0;
        for (i = 0; i < Nsam - j; i++) Rn[j] += Sn[i] * Sn[i + j];
    }
}

/*---------------------------------------------------------------------------*\
  levinson_durbin(): P LPCs from P+1 autocorrelation values (J. Makhoul,
  "Linear prediction, a tutorial review", Proc. IEEE 63(4), 1975).
\*---------------------------------------------------------------------------*/
void levinson_durbin(float R[], float lpcs[], int order) {
    float a[LPC_ORD + 1][LPC_ORD + 1];
    float sum, e, k;
    int i, j; // loop variables

    e = R[0]; // Equation 38a, Makhoul

    for (i = 1; i <= order; i++) {
        sum = 0.0;
        for (j = 1; j <= i - 1; j++) sum += a[i - 1][j] * R[i - j];
        k = -1.0 * (R[i] + sum) / e; // Equation 38b, Makhoul
        if (fabsf(k) > 1.0) k = 0.0;

        a[i][i] = k;

        for (j = 1; j <= i - 1; j++) a[i][j] = a[i - 1][j] + k * a[i - 1][i - j]; // Equation 38c, Makhoul

        e *= (1 - k * k); // Equation 38d, Makhoul
    }

    for (i = 1; i <= order; i++) lpcs[i] = a[order][i];
    lpcs[0] = 1.0;
}

namespace {

// cheb_poly_eva(): a series of Chebyshev polynomials
float cheb_poly_eva(float *coef, float x, int order) {
    int i;
    float *t, *u, *v, sum;
    float T[(LPC_ORD / 2) + 1];

    // Initialise pointers
    t = T; // T[i-2]
    *t++ = 1.0;
    u = t--; // T[i-1]
    *u++ = x;
    v = u--; // T[i]

    // Evaluate chebyshev series formulation using iterative approach
    for (i = 2; i <= order / 2; i++) *v++ = (2 * x) * (*u++) - *t++; // T[i] = 2*x*T[i-1] - T[i-2]

    sum = 0.0;
    t = T;

    for (i = 0; i <= order / 2; i++) sum += coef[(order / 2) - i] * *t++;

    return sum;
}

} // namespace

/*---------------------------------------------------------------------------*\
  lpc_to_lsp(): LPC coefficients to LSP frequencies by searching the roots
  of P'(z) and Q'(z) on a grid, alternating between the two.
\*---------------------------------------------------------------------------*/
int lpc_to_lsp(float *a, int order, float *freq, int nb, float delta) {
    float psuml, psumr, psumm, temp_xr, xl, xr, xm = 0;
    float temp_psumr;
    int i, j, m, flag, k;
    float *px; // ptrs of respective P'(z) & Q'(z)
    float *qx;
    float *p;
    float *q;
    float *pt;     // ptr used for cheb_poly_eval() whether P' or Q'
    int roots = 0; // number of roots found
    float Q[LPC_ORD + 1];
    float P[LPC_ORD + 1];

    flag = 1;
    m = order / 2; // order of P'(z) & Q'(z) polynimials

    // P'(z) = P(z)/(1 + z^(-1)) and Q'(z) = Q(z)/(1-z^(-1))
    px = P;
    qx = Q;
    p = px;
    q = qx;
    *px++ = 1.0;
    *qx++ = 1.0;
    for (i = 1; i <= m; i++) {
        *px++ = a[i] + a[order + 1 - i] - *p++;
        *qx++ = a[i] - a[order + 1 - i] + *q++;
    }
    px = P;
    qx = Q;
    for (i = 0; i < m; i++) {
        *px = 2 * *px;
        *qx = 2 * *qx;
        px++;
        qx++;
    }
    px = P;
    qx = Q;

    // Search for a zero in P'(z) first, then alternate with Q'(z)
    xr = 0;   // initialise xr to zero
    xl = 1.0; // start at point xl = 1

    for (j = 0; j < order; j++) {
        if (j % 2) // determines whether P' or Q' is eval.
            pt = qx;
        else
            pt = px;

        psuml = cheb_poly_eva(pt, xl, order); // evals poly. at xl
        flag = 1;
        while (flag && (xr >= -1.0)) {
            xr = xl - delta;                      // interval spacing
            psumr = cheb_poly_eva(pt, xr, order); // poly(xl-delta_x)
            temp_psumr = psumr;
            temp_xr = xr;

            // on a sign change, bisect nb+1 times to locate the zero
            if (((psumr * psuml) < 0.0) || (psumr == 0.0)) {
                roots++;

                psumm = psuml;
                for (k = 0; k <= nb; k++) {
                    xm = (xl + xr) / 2; // bisect the interval
                    psumm = cheb_poly_eva(pt, xm, order);
                    if (psumm * psuml > 0.) {
                        psuml = psumm;
                        xl = xm;
                    } else {
                        psumr = psumm;
                        xr = xm;
                    }
                }

                // once zero is found, reset initial interval to xr
                freq[j] = (xm);
                xl = xm;
                flag = 0; // reset flag for next search
            } else {
                psuml = temp_psumr;
                xl = temp_xr;
            }
        }
    }

    // convert from x domain to radians
    for (i = 0; i < order; i++) {
        freq[i] = acosf(freq[i]);
    }

    return (roots);
}

/*---------------------------------------------------------------------------*\
  lsp_to_lpc(): LSP frequencies back to LPC coefficients, by "clocking" an
  impulse through the cascaded second order sections of P(z) and Q(z).
\*---------------------------------------------------------------------------*/
void lsp_to_lpc(float *lsp, float *ak, int order) {
    int i, j;
    float xout1, xout2, xin1, xin2;
    float *pw, *n1, *n2, *n3, *n4 = 0;
    float freq[LPC_ORD];
    float Wp[(LPC_ORD * 4) + 2];

    // convert from radians to the x=cos(w) domain
    for (i = 0; i < order; i++) freq[i] = cosf(lsp[i]);

    pw = Wp;

    // initialise contents of array
    for (i = 0; i <= 4 * (order / 2) + 1; i++) { // set contents of buffer to 0
        *pw++ = 0.0;
    }

    // Set pointers up
    pw = Wp;
    xin1 = 1.0;
    xin2 = 1.0;

    // reconstruct P(z) and Q(z) by cascading second order polynomials in
    // form 1 - 2xz(-1) +z(-2), where x is the LSP coefficient
    for (j = 0; j <= order; j++) {
        for (i = 0; i < (order / 2); i++) {
            n1 = pw + (i * 4);
            n2 = n1 + 1;
            n3 = n2 + 1;
            n4 = n3 + 1;
            xout1 = xin1 - 2 * (freq[2 * i]) * *n1 + *n2;
            xout2 = xin2 - 2 * (freq[2 * i + 1]) * *n3 + *n4;
            *n2 = *n1;
            *n4 = *n3;
            *n1 = xin1;
            *n3 = xin2;
            xin1 = xout1;
            xin2 = xout2;
        }
        xout1 = xin1 + *(n4 + 1);
        xout2 = xin2 - *(n4 + 2);
        ak[j] = (xout1 + xout2) * 0.5;
        *(n4 + 1) = xin1;
        *(n4 + 2) = xin2;

        xin1 = 0.0;
        xin2 = 0.0;
    }
}

// ============================================================================
//  phase.c, postfilter.c, interp.c
// ============================================================================

void sample_phase(MODEL *model, COMP H[], COMP A[]) {
    int m, b;
    float r;

    r = TWO_PI / (FFT_ENC);

    // Sample phase at harmonics; the synthesis filter 1/A has the opposite
    // phase of the analysis filter
    for (m = 1; m <= model->L; m++) {
        b = (int)(m * model->Wo / r + 0.5);
        H[m].real = A[b].real;
        H[m].imag = -A[b].imag;
    }
}

/*---------------------------------------------------------------------------*\
  phase_synth_zero_order(): harmonic phases from a rule based excitation
  (a pulse train at Wo for voiced frames, random phases for unvoiced)
  through the synthesis filter H.  See codec2's phase.c for the reasoning.
\*---------------------------------------------------------------------------*/
void phase_synth_zero_order(int n_samp, MODEL *model, float *ex_phase, COMP H[], std::uint32_t &rand_next) {
    int m;
    float new_phi;
    COMP Ex[MAX_AMP + 1]; // excitation samples
    COMP A_[MAX_AMP + 1]; // synthesised harmonic samples

    // Update excitation fundamental phase track (this frame's Wo only)
    ex_phase[0] += (model->Wo) * n_samp;
    ex_phase[0] -= TWO_PI * floorf(ex_phase[0] / TWO_PI + 0.5);

    for (m = 1; m <= model->L; m++) {
        // generate excitation
        if (model->voiced) {
            Ex[m].real = cosf(ex_phase[0] * m);
            Ex[m].imag = sinf(ex_phase[0] * m);
        } else {
            float phi = TWO_PI * (float)codec2_rand(rand_next) / CODEC2_RAND_MAX;
            Ex[m].real = cosf(phi);
            Ex[m].imag = sinf(phi);
        }

        // filter using LPC filter
        A_[m].real = H[m].real * Ex[m].real - H[m].imag * Ex[m].imag;
        A_[m].imag = H[m].imag * Ex[m].real + H[m].real * Ex[m].imag;

        // modify sinusoidal phase
        new_phi = atan2f(A_[m].imag, A_[m].real + 1E-12);
        model->phi[m] = new_phi;
    }
}

/*---------------------------------------------------------------------------*\
  mag_to_phase(): the minimum phase spectrum of a dB magnitude spectrum,
  through the real cepstrum (http://www.dsprelated.com/showcode/20.php).
\*---------------------------------------------------------------------------*/
void mag_to_phase(float phase[], float Gdbfk[], int Nfft, const KissFft &fft_fwd_cfg, const KissFft &fft_inv_cfg) {
    COMP Sdb[NEWAMP1_PHASE_NFFT], c[NEWAMP1_PHASE_NFFT], cf[NEWAMP1_PHASE_NFFT], Cf[NEWAMP1_PHASE_NFFT];
    int Ns = Nfft / 2 + 1;
    int i;

    // install negative frequency components, 1/Nfft takes into account kiss
    // fft lack of scaling on ifft
    Sdb[0].real = Gdbfk[0];
    Sdb[0].imag = 0.0;
    for (i = 1; i < Ns; i++) {
        Sdb[i].real = Sdb[Nfft - i].real = Gdbfk[i];
        Sdb[i].imag = Sdb[Nfft - i].imag = 0.0;
    }

    // compute real cepstrum from log magnitude spectrum
    fft_inv_cfg.run(Sdb, c);
    for (i = 0; i < Nfft; i++) {
        c[i].real /= (float)Nfft;
        c[i].imag /= (float)Nfft;
    }

    // Fold cepstrum to reflect non-min-phase zeros inside unit circle
    cf[0] = c[0];
    for (i = 1; i < Ns - 1; i++) {
        cf[i].real = c[i].real + c[Nfft - i].real;
        cf[i].imag = c[i].imag + c[Nfft - i].imag;
    }
    cf[Ns - 1] = c[Ns - 1];
    for (i = Ns; i < Nfft; i++) {
        cf[i].real = 0.0;
        cf[i].imag = 0.0;
    }

    // Cf = dB_magnitude + j * minimum_phase
    fft_fwd_cfg.run(cf, Cf);

    // we used 20*log10(x), not log(x): scale the phase back
    float scale = (20.0 / logf(10.0));

    for (i = 0; i < Ns; i++) {
        phase[i] = Cf[i].imag / scale;
    }
}

namespace {
const double BG_THRESH = 40.0; // only consider low levels signals for bg_est
const double BG_BETA = 0.1;    // averaging filter constant
const double BG_MARGIN = 6.0;  // harmonics this far above BG noise are randomised
} // namespace

/*---------------------------------------------------------------------------*\
  postfilter(): during voiced frames, harmonics below the background noise
  estimate (tracked over unvoiced frames) get random phases - noise rather
  than a clicky zero-phase pulse train.
\*---------------------------------------------------------------------------*/
void postfilter(MODEL *model, float *bg_est, std::uint32_t &rand_next) {
    int m;
    float e, thresh;

    // determine average energy across spectrum
    e = 1E-12;
    for (m = 1; m <= model->L; m++) e += model->A[m] * model->A[m];

    e = 10.0 * log10f(e / model->L);

    // If beneath threshold, update bg estimate
    if ((e < BG_THRESH) && !model->voiced) *bg_est = *bg_est * (1.0 - BG_BETA) + e * BG_BETA;

    thresh = POW10F((*bg_est + BG_MARGIN) / 20.0);
    if (model->voiced)
        for (m = 1; m <= model->L; m++)
            if (model->A[m] < thresh) {
                model->phi[m] = (TWO_PI / CODEC2_RAND_MAX) * (float)codec2_rand(rand_next);
            }
}

void interp_Wo(MODEL *interp, MODEL *prev, MODEL *next, float Wo_min) { interp_Wo2(interp, prev, next, 0.5, Wo_min); }

void interp_Wo2(MODEL *interp, MODEL *prev, MODEL *next, float weight, float Wo_min) {
    // trap corner case where voicing est is probably wrong
    if (interp->voiced && !prev->voiced && !next->voiced) {
        interp->voiced = 0;
    }

    // Wo depends on voicing of this and adjacent frames
    if (interp->voiced) {
        if (prev->voiced && next->voiced) interp->Wo = (1.0 - weight) * prev->Wo + weight * next->Wo;
        if (!prev->voiced && next->voiced) interp->Wo = next->Wo;
        if (prev->voiced && !next->voiced) interp->Wo = prev->Wo;
    } else {
        interp->Wo = Wo_min;
    }
    interp->L = PI / interp->Wo;
}

float interp_energy(float prev_e, float next_e) { return sqrtf(prev_e * next_e); }

float interp_energy2(float prev_e, float next_e, float weight) {
    return POW10F((1.0 - weight) * log10f(prev_e) + weight * log10f(next_e));
}

void interpolate_lsp_ver2(float interp[], float prev[], float next[], float weight, int order) {
    int i;

    for (i = 0; i < order; i++) interp[i] = (1.0 - weight) * prev[i] + weight * next[i];
}

} // namespace c2
} // namespace codec
