// ============================================================================
//  tuiradio-codecs - Codec 2 speech codec (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
//  Ported to C++11 from codec2's codec2.c (LGPL-2.1, Copyright (C) 2010
//  David Rowe; github.com/drowe67/codec2, see licenses/codec2).  codec2's
//  notice, below, applies to the code taken from it.
// ----------------------------------------------------------------------------
//  File:   src/codecs/Codec2.cpp
//  Layer:  Library libtuiradio-codecs
//
//  What this file does
//  -------------------
//  codec::Codec2 (see Codec2.h): codec2.c's struct CODEC2 and its modes.
//  Each mode analyses 10 ms frames (analyse_one_frame: NLP pitch, pitch
//  refinement, harmonic amplitudes, voicing) and sends a subset of them:
//    3200, 2400   two frames: voicing of both, LSPs (differences / scalar)
//                 and Wo + energy (scalar / joint VQ) of the second;
//    1600, 1400   four frames: Wo + energy of the 2nd and 4th, LSPs of the 4th;
//    1300         four frames: voicing of all, Wo, energy, LSPs of the 4th;
//    700C         four frames: the 4th as a mel-spaced rate K vector (two
//                 stage VQ), its mean, and log Wo with 0 meaning unvoiced.
//  The decoder interpolates the frames in between and synthesises each 10
//  ms (synthesise_one_frame: phases, post filter, overlap-add, ear
//  protection, clamp).
//
//  What changed from codec2
//  ------------------------
//  The function pointer dispatch became a switch; malloc'd buffers are
//  members; the mode set is fixed (3200, 2400, 1600, 1400, 1300, 700C - not
//  1200, which needs 95 kB more codebook and nothing uses, nor the
//  machine-learning dumps, codebook loading and user rate K vectors);
//  codec2_set_lpc_post_filter clamps instead of asserting.  The arithmetic
//  is codec2's.
//
//  How it fits in
//  --------------
//  The public face of the Codec 2 port; the rest is Codec2Dsp.cpp,
//  Codec2Quant.cpp and Codec2Codebooks.cpp (namespace codec::c2).
//
//  Contributing
//  ------------
//  Keep codec2's names and arithmetic; tests/test_codec2.cpp compares bits
//  and samples with the original.  Strict C++11.
// ============================================================================
/*
  Copyright (C) 2010 David Rowe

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
#include "Codec2.h"

#include "Codec2Dsp.h"

#include <cstring>

namespace codec {

using namespace c2;

struct Codec2::State {
    Mode mode;
    C2CONST c2const;
    int Fs;
    int n_samp;
    int m_pitch;
    KissFft fft_fwd_cfg;      // forward FFT config
    KissFftr fftr_fwd_cfg;    // forward real FFT config
    float w[M_PITCH];         // time domain hamming window
    float W[FFT_ENC];         // DFT of w[]
    float Pn[2 * N_SAMP];     // trapezoidal synthesis window
    float Sn[M_PITCH];        // input speech
    NLP nlp;                  // pitch predictor states
    int gray;                 // non-zero for gray encoding
    KissFftr fftr_inv_cfg;    // inverse FFT config
    float Sn_[2 * N_SAMP];    // synthesised output speech
    float ex_phase;           // excitation model phase track
    float bg_est;             // background noise estimate for post filter
    float prev_f0_enc;        // previous frame's f0 estimate
    MODEL prev_model_dec;     // previous frame's model parameters
    float prev_lsps_dec[LPC_ORD]; // previous frame's LSPs
    float prev_e_dec;         // previous frame's LPC energy

    int lpc_pf;     // LPC post filter on
    int bass_boost; // LPC post filter bass boost
    float beta;     // LPC post filter parameters
    float gamma;

    float xq_enc[2]; // joint pitch and energy VQ states
    float xq_dec[2];

    // newamp1 (700C) states
    float rate_K_sample_freqs_kHz[NEWAMP1_K];
    float prev_rate_K_vec_[NEWAMP1_K];
    float Wo_left;
    int voicing_left;
    KissFft phase_fft_fwd_cfg;
    KissFft phase_fft_inv_cfg;
    float se;         // running sum of squared error
    unsigned int nse; // number of terms in sum
    bool post_filter_en;
    float eq[NEWAMP1_K]; // optional equaliser
    bool eq_en;

    std::uint32_t rand_next; // codec2_rand()'s seed (a static in codec2)

    explicit State(Mode m) { create(m); }

    void create(Mode m);
    void analyse_one_frame(MODEL *model, const short speech[]);
    void synthesise_one_frame(short speech[], MODEL *model, COMP Aw[], float gain);

    void encode_3200(unsigned char *bits, const short speech[]);
    void decode_3200(short speech[], const unsigned char *bits);
    void encode_2400(unsigned char *bits, const short speech[]);
    void decode_2400(short speech[], const unsigned char *bits);
    void encode_1600(unsigned char *bits, const short speech[]);
    void decode_1600(short speech[], const unsigned char *bits);
    void encode_1400(unsigned char *bits, const short speech[]);
    void decode_1400(short speech[], const unsigned char *bits);
    void encode_1300(unsigned char *bits, const short speech[]);
    void decode_1300(short speech[], const unsigned char *bits, float ber_est);
    void encode_700c(unsigned char *bits, const short speech[]);
    void decode_700c(short speech[], const unsigned char *bits);
    float energy_700c(const unsigned char *bits) const;
};

namespace {

// ear_protection(): if the frame peaks x dB above 30000, scale it down by
// 2x dB - limits the damage of bit errors and overdriven input.
void ear_protection(float in_out[], int n) {
    float max_sample, over, gain;
    int i;

    // find maximum sample in frame
    max_sample = 0.0;
    for (i = 0; i < n; i++)
        if (in_out[i] > max_sample) max_sample = in_out[i];

    // determine how far above set point
    over = max_sample / 30000.0;

    if (over > 1.0) {
        gain = 1.0 / (over * over);
        for (i = 0; i < n; i++) in_out[i] *= gain;
    }
}

int bitsPerFrameOf(Codec2::Mode mode) {
    switch (mode) {
    case Codec2::Mode3200: return 64;
    case Codec2::Mode2400: return 48;
    case Codec2::Mode1600: return 64;
    case Codec2::Mode1400: return 56;
    case Codec2::Mode1300: return 52;
    case Codec2::Mode700C: return 28;
    }
    return 0;
}

int samplesPerFrameOf(Codec2::Mode mode) {
    return (mode == Codec2::Mode3200 || mode == Codec2::Mode2400) ? 160 : 320;
}

} // namespace

// codec2_create()
void Codec2::State::create(Mode m) {
    int i, l;

    mode = m;

    // store constants in a few places for convenience
    c2const = c2const_create(8000, N_S);
    Fs = c2const.Fs;
    n_samp = c2const.n_samp;
    m_pitch = c2const.m_pitch;

    for (i = 0; i < m_pitch; i++) Sn[i] = 1.0;
    for (i = 0; i < 2 * n_samp; i++) Sn_[i] = 0;
    fft_fwd_cfg.init(FFT_ENC, 0);
    fftr_fwd_cfg.init(FFT_ENC, 0);
    make_analysis_window(&c2const, fft_fwd_cfg, w, W);
    make_synthesis_window(&c2const, Pn);
    fftr_inv_cfg.init(FFT_DEC, 1);
    prev_f0_enc = 1 / P_MAX_S;
    bg_est = 0.0;
    ex_phase = 0.0;

    std::memset(&prev_model_dec, 0, sizeof prev_model_dec);
    for (l = 1; l <= MAX_AMP; l++) prev_model_dec.A[l] = 0.0;
    prev_model_dec.Wo = TWO_PI / c2const.p_max;
    prev_model_dec.L = PI / prev_model_dec.Wo;
    prev_model_dec.voiced = 0;

    for (i = 0; i < LPC_ORD; i++) {
        prev_lsps_dec[i] = i * PI / (LPC_ORD + 1);
    }
    prev_e_dec = 1;

    nlp_create(nlp, &c2const);

    lpc_pf = 1;
    bass_boost = 1;
    beta = LPCPF_BETA;
    gamma = LPCPF_GAMMA;

    xq_enc[0] = xq_enc[1] = 0.0;
    xq_dec[0] = xq_dec[1] = 0.0;

    se = 0.0;
    nse = 0;
    post_filter_en = true;

    gray = 1;

    // newamp1 initialisation (codec2 does it for 700C only; harmless for
    // the others, and keeps every member defined)
    mel_sample_freqs_kHz(rate_K_sample_freqs_kHz, NEWAMP1_K, ftomel(200.0), ftomel(3700.0));
    for (int k = 0; k < NEWAMP1_K; k++) {
        prev_rate_K_vec_[k] = 0.0;
        eq[k] = 0.0;
    }
    eq_en = false;
    Wo_left = 0.0;
    voicing_left = 0;
    if (mode == Mode700C) {
        phase_fft_fwd_cfg.init(NEWAMP1_PHASE_NFFT, 0);
        phase_fft_inv_cfg.init(NEWAMP1_PHASE_NFFT, 1);
    }

    rand_next = 1;
}

/*---------------------------------------------------------------------------*\
  synthesise_one_frame(): 80 speech samples (10ms) from model parameters.
\*---------------------------------------------------------------------------*/
void Codec2::State::synthesise_one_frame(short speech[], MODEL *model, COMP Aw[], float gain) {
    int i;

    if (mode == Mode700C) {
        // newamp1, we've already worked out rate L phase
        COMP *H = Aw;
        phase_synth_zero_order(n_samp, model, &ex_phase, H, rand_next);
    } else {
        // LPC based phase synthesis
        COMP H[MAX_AMP + 1];
        sample_phase(model, H, Aw);
        phase_synth_zero_order(n_samp, model, &ex_phase, H, rand_next);
    }

    postfilter(model, &bg_est, rand_next);
    synthesise(n_samp, fftr_inv_cfg, Sn_, model, Pn, 1);

    for (i = 0; i < n_samp; i++) {
        Sn_[i] *= gain;
    }

    ear_protection(Sn_, n_samp);

    for (i = 0; i < n_samp; i++) {
        if (Sn_[i] > 32767.0)
            speech[i] = 32767;
        else if (Sn_[i] < -32767.0)
            speech[i] = -32767;
        else
            speech[i] = Sn_[i];
    }
}

/*---------------------------------------------------------------------------*\
  analyse_one_frame(): sinusoidal model parameters of 80 speech samples
  (10ms).
\*---------------------------------------------------------------------------*/
void Codec2::State::analyse_one_frame(MODEL *model, const short speech[]) {
    COMP Sw[FFT_ENC];
    float pitch;
    int i;

    // Read input speech
    for (i = 0; i < m_pitch - n_samp; i++) Sn[i] = Sn[i + n_samp];
    for (i = 0; i < n_samp; i++) Sn[i + m_pitch - n_samp] = speech[i];

    dft_speech(&c2const, fft_fwd_cfg, Sw, Sn, w);

    // Estimate pitch
    c2::nlp(nlp, Sn, n_samp, &pitch, Sw, W, &prev_f0_enc);
    model->Wo = TWO_PI / pitch;
    model->L = PI / model->Wo;

    // estimate model parameters
    two_stage_pitch_refinement(&c2const, model, Sw);

    estimate_amplitudes(model, Sw, W, 0);
    est_voicing_mbe(&c2const, model, Sw, W);
}

// ---- 3200: 64 bits / 20 ms --------------------------------------------------
//   Harmonic magnitudes (LSP differences) 50, Pitch (Wo) 7, Energy 5,
//   Voicing (10ms update) 2

void Codec2::State::encode_3200(unsigned char *bits, const short speech[]) {
    MODEL model;
    float ak[LPC_ORD + 1];
    float lsps[LPC_ORD];
    float e;
    int Wo_index, e_index;
    int lspd_indexes[LPC_ORD];
    int i;
    unsigned int nbit = 0;

    std::memset(bits, '\0', ((bitsPerFrameOf(mode) + 7) / 8));

    // first 10ms analysis frame - we just want voicing
    analyse_one_frame(&model, speech);
    pack(bits, &nbit, model.voiced, 1);

    // second 10ms analysis frame
    analyse_one_frame(&model, &speech[n_samp]);
    pack(bits, &nbit, model.voiced, 1);
    Wo_index = encode_Wo(&c2const, model.Wo, WO_BITS);
    pack(bits, &nbit, Wo_index, WO_BITS);

    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);
    e_index = encode_energy(e, E_BITS);
    pack(bits, &nbit, e_index, E_BITS);

    encode_lspds_scalar(lspd_indexes, lsps, LPC_ORD);
    for (i = 0; i < LSPD_SCALAR_INDEXES; i++) {
        pack(bits, &nbit, lspd_indexes[i], lspd_bits(i));
    }
}

void Codec2::State::decode_3200(short speech[], const unsigned char *bits) {
    MODEL model[2];
    int lspd_indexes[LPC_ORD];
    float lsps[2][LPC_ORD];
    int Wo_index, e_index;
    float e[2];
    float snr;
    float ak[2][LPC_ORD + 1];
    int i;
    unsigned int nbit = 0;
    COMP Aw[FFT_ENC];

    // codec2 zeroes only A[] (for the unused snr); all of it is cleaner
    std::memset(model, 0, sizeof model);

    // unpack bits from channel; this partially fills the 2 x 10ms models
    model[0].voiced = unpack(bits, &nbit, 1);
    model[1].voiced = unpack(bits, &nbit, 1);
    Wo_index = unpack(bits, &nbit, WO_BITS);
    model[1].Wo = decode_Wo(&c2const, Wo_index, WO_BITS);
    model[1].L = PI / model[1].Wo;

    e_index = unpack(bits, &nbit, E_BITS);
    e[1] = decode_energy(e_index, E_BITS);

    for (i = 0; i < LSPD_SCALAR_INDEXES; i++) {
        lspd_indexes[i] = unpack(bits, &nbit, lspd_bits(i));
    }
    decode_lspds_scalar(&lsps[1][0], lspd_indexes, LPC_ORD);

    // Wo and energy are sampled every 20ms: interpolate the 10ms between
    interp_Wo(&model[0], &prev_model_dec, &model[1], c2const.Wo_min);
    e[0] = interp_energy(prev_e_dec, e[1]);

    // LSPs are sampled every 20ms so we interpolate the frame in between,
    // then recover spectral amplitudes
    interpolate_lsp_ver2(&lsps[0][0], prev_lsps_dec, &lsps[1][0], 0.5, LPC_ORD);

    for (i = 0; i < 2; i++) {
        lsp_to_lpc(&lsps[i][0], &ak[i][0], LPC_ORD);
        aks_to_M2(fftr_fwd_cfg, &ak[i][0], LPC_ORD, &model[i], e[i], &snr, 0, 0, lpc_pf, bass_boost, beta, gamma, Aw);
        apply_lpc_correction(&model[i]);
        synthesise_one_frame(&speech[n_samp * i], &model[i], Aw, 1.0);
    }

    // update memories for next frame
    prev_model_dec = model[1];
    prev_e_dec = e[1];
    for (i = 0; i < LPC_ORD; i++) prev_lsps_dec[i] = lsps[1][i];
}

// ---- 2400: 48 bits / 20 ms --------------------------------------------------
//   Harmonic magnitudes (LSPs) 36, Joint VQ of Energy and Wo 8, Voicing 2,
//   Spare 2

void Codec2::State::encode_2400(unsigned char *bits, const short speech[]) {
    MODEL model;
    float ak[LPC_ORD + 1];
    float lsps[LPC_ORD];
    float e;
    int WoE_index;
    int lsp_indexes[LPC_ORD];
    int i;
    int spare = 0;
    unsigned int nbit = 0;

    std::memset(bits, '\0', ((bitsPerFrameOf(mode) + 7) / 8));

    // first 10ms analysis frame - we just want voicing
    analyse_one_frame(&model, speech);
    pack(bits, &nbit, model.voiced, 1);

    // second 10ms analysis frame
    analyse_one_frame(&model, &speech[n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);
    WoE_index = encode_WoE(&model, e, xq_enc);
    pack(bits, &nbit, WoE_index, WO_E_BITS);

    encode_lsps_scalar(lsp_indexes, lsps, LPC_ORD);
    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        pack(bits, &nbit, lsp_indexes[i], lsp_bits(i));
    }
    pack(bits, &nbit, spare, 2);
}

void Codec2::State::decode_2400(short speech[], const unsigned char *bits) {
    MODEL model[2];
    int lsp_indexes[LPC_ORD];
    float lsps[2][LPC_ORD];
    int WoE_index;
    float e[2];
    float snr;
    float ak[2][LPC_ORD + 1];
    int i;
    unsigned int nbit = 0;
    COMP Aw[FFT_ENC];

    std::memset(model, 0, sizeof model);

    model[0].voiced = unpack(bits, &nbit, 1);

    model[1].voiced = unpack(bits, &nbit, 1);
    WoE_index = unpack(bits, &nbit, WO_E_BITS);
    decode_WoE(&c2const, &model[1], &e[1], xq_dec, WoE_index);

    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        lsp_indexes[i] = unpack(bits, &nbit, lsp_bits(i));
    }
    decode_lsps_scalar(&lsps[1][0], lsp_indexes, LPC_ORD);
    check_lsp_order(&lsps[1][0], LPC_ORD);
    bw_expand_lsps(&lsps[1][0], LPC_ORD, 50.0, 100.0);

    interp_Wo(&model[0], &prev_model_dec, &model[1], c2const.Wo_min);
    e[0] = interp_energy(prev_e_dec, e[1]);

    interpolate_lsp_ver2(&lsps[0][0], prev_lsps_dec, &lsps[1][0], 0.5, LPC_ORD);

    for (i = 0; i < 2; i++) {
        lsp_to_lpc(&lsps[i][0], &ak[i][0], LPC_ORD);
        aks_to_M2(fftr_fwd_cfg, &ak[i][0], LPC_ORD, &model[i], e[i], &snr, 0, 0, lpc_pf, bass_boost, beta, gamma, Aw);
        apply_lpc_correction(&model[i]);
        synthesise_one_frame(&speech[n_samp * i], &model[i], Aw, 1.0);
    }

    prev_model_dec = model[1];
    prev_e_dec = e[1];
    for (i = 0; i < LPC_ORD; i++) prev_lsps_dec[i] = lsps[1][i];
}

// ---- 1600: 64 bits / 40 ms --------------------------------------------------
//   frame 2: voicing x2, Wo 7, E 5; frame 4: voicing x2, Wo 7, E 5, LSPs 36

void Codec2::State::encode_1600(unsigned char *bits, const short speech[]) {
    MODEL model;
    float lsps[LPC_ORD];
    float ak[LPC_ORD + 1];
    float e;
    int lsp_indexes[LPC_ORD];
    int Wo_index, e_index;
    int i;
    unsigned int nbit = 0;

    std::memset(bits, '\0', ((bitsPerFrameOf(mode) + 7) / 8));

    // frame 1: - voicing
    analyse_one_frame(&model, speech);
    pack(bits, &nbit, model.voiced, 1);

    // frame 2: - voicing, scalar Wo & E
    analyse_one_frame(&model, &speech[n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    Wo_index = encode_Wo(&c2const, model.Wo, WO_BITS);
    pack(bits, &nbit, Wo_index, WO_BITS);

    // need to run this just to get LPC energy
    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);
    e_index = encode_energy(e, E_BITS);
    pack(bits, &nbit, e_index, E_BITS);

    // frame 3: - voicing
    analyse_one_frame(&model, &speech[2 * n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    // frame 4: - voicing, scalar Wo & E, scalar LSPs
    analyse_one_frame(&model, &speech[3 * n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    Wo_index = encode_Wo(&c2const, model.Wo, WO_BITS);
    pack(bits, &nbit, Wo_index, WO_BITS);

    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);
    e_index = encode_energy(e, E_BITS);
    pack(bits, &nbit, e_index, E_BITS);

    encode_lsps_scalar(lsp_indexes, lsps, LPC_ORD);
    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        pack(bits, &nbit, lsp_indexes[i], lsp_bits(i));
    }
}

void Codec2::State::decode_1600(short speech[], const unsigned char *bits) {
    MODEL model[4];
    int lsp_indexes[LPC_ORD];
    float lsps[4][LPC_ORD];
    int Wo_index, e_index;
    float e[4];
    float snr;
    float ak[4][LPC_ORD + 1];
    int i;
    unsigned int nbit = 0;
    float weight;
    COMP Aw[FFT_ENC];

    std::memset(model, 0, sizeof model);

    model[0].voiced = unpack(bits, &nbit, 1);

    model[1].voiced = unpack(bits, &nbit, 1);
    Wo_index = unpack(bits, &nbit, WO_BITS);
    model[1].Wo = decode_Wo(&c2const, Wo_index, WO_BITS);
    model[1].L = PI / model[1].Wo;

    e_index = unpack(bits, &nbit, E_BITS);
    e[1] = decode_energy(e_index, E_BITS);

    model[2].voiced = unpack(bits, &nbit, 1);

    model[3].voiced = unpack(bits, &nbit, 1);
    Wo_index = unpack(bits, &nbit, WO_BITS);
    model[3].Wo = decode_Wo(&c2const, Wo_index, WO_BITS);
    model[3].L = PI / model[3].Wo;

    e_index = unpack(bits, &nbit, E_BITS);
    e[3] = decode_energy(e_index, E_BITS);

    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        lsp_indexes[i] = unpack(bits, &nbit, lsp_bits(i));
    }
    decode_lsps_scalar(&lsps[3][0], lsp_indexes, LPC_ORD);
    check_lsp_order(&lsps[3][0], LPC_ORD);
    bw_expand_lsps(&lsps[3][0], LPC_ORD, 50.0, 100.0);

    // Wo and energy are sampled every 20ms
    interp_Wo(&model[0], &prev_model_dec, &model[1], c2const.Wo_min);
    e[0] = interp_energy(prev_e_dec, e[1]);
    interp_Wo(&model[2], &model[1], &model[3], c2const.Wo_min);
    e[2] = interp_energy(e[1], e[3]);

    // LSPs are sampled every 40ms: interpolate the 3 frames in between
    for (i = 0, weight = 0.25; i < 3; i++, weight += 0.25) {
        interpolate_lsp_ver2(&lsps[i][0], prev_lsps_dec, &lsps[3][0], weight, LPC_ORD);
    }
    for (i = 0; i < 4; i++) {
        lsp_to_lpc(&lsps[i][0], &ak[i][0], LPC_ORD);
        aks_to_M2(fftr_fwd_cfg, &ak[i][0], LPC_ORD, &model[i], e[i], &snr, 0, 0, lpc_pf, bass_boost, beta, gamma, Aw);
        apply_lpc_correction(&model[i]);
        synthesise_one_frame(&speech[n_samp * i], &model[i], Aw, 1.0);
    }

    prev_model_dec = model[3];
    prev_e_dec = e[3];
    for (i = 0; i < LPC_ORD; i++) prev_lsps_dec[i] = lsps[3][i];
}

// ---- 1400: 56 bits / 40 ms --------------------------------------------------
//   frame 2: voicing x2, joint Wo/E 8; frame 4: voicing x2, joint Wo/E 8, LSPs 36

void Codec2::State::encode_1400(unsigned char *bits, const short speech[]) {
    MODEL model;
    float lsps[LPC_ORD];
    float ak[LPC_ORD + 1];
    float e;
    int lsp_indexes[LPC_ORD];
    int WoE_index;
    int i;
    unsigned int nbit = 0;

    std::memset(bits, '\0', ((bitsPerFrameOf(mode) + 7) / 8));

    // frame 1: - voicing
    analyse_one_frame(&model, speech);
    pack(bits, &nbit, model.voiced, 1);

    // frame 2: - voicing, joint Wo & E
    analyse_one_frame(&model, &speech[n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    // need to run this just to get LPC energy
    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);

    WoE_index = encode_WoE(&model, e, xq_enc);
    pack(bits, &nbit, WoE_index, WO_E_BITS);

    // frame 3: - voicing
    analyse_one_frame(&model, &speech[2 * n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    // frame 4: - voicing, joint Wo & E, scalar LSPs
    analyse_one_frame(&model, &speech[3 * n_samp]);
    pack(bits, &nbit, model.voiced, 1);

    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);
    WoE_index = encode_WoE(&model, e, xq_enc);
    pack(bits, &nbit, WoE_index, WO_E_BITS);

    encode_lsps_scalar(lsp_indexes, lsps, LPC_ORD);
    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        pack(bits, &nbit, lsp_indexes[i], lsp_bits(i));
    }
}

void Codec2::State::decode_1400(short speech[], const unsigned char *bits) {
    MODEL model[4];
    int lsp_indexes[LPC_ORD];
    float lsps[4][LPC_ORD];
    int WoE_index;
    float e[4];
    float snr;
    float ak[4][LPC_ORD + 1];
    int i;
    unsigned int nbit = 0;
    float weight;
    COMP Aw[FFT_ENC];

    std::memset(model, 0, sizeof model);

    model[0].voiced = unpack(bits, &nbit, 1);

    model[1].voiced = unpack(bits, &nbit, 1);
    WoE_index = unpack(bits, &nbit, WO_E_BITS);
    decode_WoE(&c2const, &model[1], &e[1], xq_dec, WoE_index);

    model[2].voiced = unpack(bits, &nbit, 1);

    model[3].voiced = unpack(bits, &nbit, 1);
    WoE_index = unpack(bits, &nbit, WO_E_BITS);
    decode_WoE(&c2const, &model[3], &e[3], xq_dec, WoE_index);

    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        lsp_indexes[i] = unpack(bits, &nbit, lsp_bits(i));
    }
    decode_lsps_scalar(&lsps[3][0], lsp_indexes, LPC_ORD);
    check_lsp_order(&lsps[3][0], LPC_ORD);
    bw_expand_lsps(&lsps[3][0], LPC_ORD, 50.0, 100.0);

    interp_Wo(&model[0], &prev_model_dec, &model[1], c2const.Wo_min);
    e[0] = interp_energy(prev_e_dec, e[1]);
    interp_Wo(&model[2], &model[1], &model[3], c2const.Wo_min);
    e[2] = interp_energy(e[1], e[3]);

    for (i = 0, weight = 0.25; i < 3; i++, weight += 0.25) {
        interpolate_lsp_ver2(&lsps[i][0], prev_lsps_dec, &lsps[3][0], weight, LPC_ORD);
    }
    for (i = 0; i < 4; i++) {
        lsp_to_lpc(&lsps[i][0], &ak[i][0], LPC_ORD);
        aks_to_M2(fftr_fwd_cfg, &ak[i][0], LPC_ORD, &model[i], e[i], &snr, 0, 0, lpc_pf, bass_boost, beta, gamma, Aw);
        apply_lpc_correction(&model[i]);
        synthesise_one_frame(&speech[n_samp * i], &model[i], Aw, 1.0);
    }

    prev_model_dec = model[3];
    prev_e_dec = e[3];
    for (i = 0; i < LPC_ORD; i++) prev_lsps_dec[i] = lsps[3][i];
}

// ---- 1300: 52 bits / 40 ms (FreeDV 1600) --------------------------------------
//   voicing x4, then frame 4's Wo 7, E 5, LSPs 36; Gray coded unless setGray(false)

void Codec2::State::encode_1300(unsigned char *bits, const short speech[]) {
    MODEL model;
    float lsps[LPC_ORD];
    float ak[LPC_ORD + 1];
    float e;
    int lsp_indexes[LPC_ORD];
    int Wo_index, e_index;
    int i;
    unsigned int nbit = 0;

    std::memset(bits, '\0', ((bitsPerFrameOf(mode) + 7) / 8));

    // frame 1: - voicing
    analyse_one_frame(&model, speech);
    pack_natural_or_gray(bits, &nbit, model.voiced, 1, gray);

    // frame 2: - voicing
    analyse_one_frame(&model, &speech[n_samp]);
    pack_natural_or_gray(bits, &nbit, model.voiced, 1, gray);

    // frame 3: - voicing
    analyse_one_frame(&model, &speech[2 * n_samp]);
    pack_natural_or_gray(bits, &nbit, model.voiced, 1, gray);

    // frame 4: - voicing, scalar Wo & E, scalar LSPs
    analyse_one_frame(&model, &speech[3 * n_samp]);
    pack_natural_or_gray(bits, &nbit, model.voiced, 1, gray);

    Wo_index = encode_Wo(&c2const, model.Wo, WO_BITS);
    pack_natural_or_gray(bits, &nbit, Wo_index, WO_BITS, gray);

    e = speech_to_uq_lsps(lsps, ak, Sn, w, m_pitch, LPC_ORD);
    e_index = encode_energy(e, E_BITS);
    pack_natural_or_gray(bits, &nbit, e_index, E_BITS, gray);

    encode_lsps_scalar(lsp_indexes, lsps, LPC_ORD);
    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        pack_natural_or_gray(bits, &nbit, lsp_indexes[i], lsp_bits(i), gray);
    }
}

void Codec2::State::decode_1300(short speech[], const unsigned char *bits, float ber_est) {
    MODEL model[4];
    int lsp_indexes[LPC_ORD];
    float lsps[4][LPC_ORD];
    int Wo_index, e_index;
    float e[4];
    float snr;
    float ak[4][LPC_ORD + 1];
    int i;
    unsigned int nbit = 0;
    float weight;
    COMP Aw[FFT_ENC];

    std::memset(model, 0, sizeof model);

    model[0].voiced = unpack_natural_or_gray(bits, &nbit, 1, gray);
    model[1].voiced = unpack_natural_or_gray(bits, &nbit, 1, gray);
    model[2].voiced = unpack_natural_or_gray(bits, &nbit, 1, gray);
    model[3].voiced = unpack_natural_or_gray(bits, &nbit, 1, gray);

    Wo_index = unpack_natural_or_gray(bits, &nbit, WO_BITS, gray);
    model[3].Wo = decode_Wo(&c2const, Wo_index, WO_BITS);
    model[3].L = PI / model[3].Wo;

    e_index = unpack_natural_or_gray(bits, &nbit, E_BITS, gray);
    e[3] = decode_energy(e_index, E_BITS);

    for (i = 0; i < LSP_SCALAR_INDEXES; i++) {
        lsp_indexes[i] = unpack_natural_or_gray(bits, &nbit, lsp_bits(i), gray);
    }
    decode_lsps_scalar(&lsps[3][0], lsp_indexes, LPC_ORD);
    check_lsp_order(&lsps[3][0], LPC_ORD);
    bw_expand_lsps(&lsps[3][0], LPC_ORD, 50.0, 100.0);

    if (ber_est > 0.15) {
        // soft mute
        model[0].voiced = model[1].voiced = model[2].voiced = model[3].voiced = 0;
        e[3] = decode_energy(10, E_BITS);
        bw_expand_lsps(&lsps[3][0], LPC_ORD, 200.0, 200.0);
    }

    // Wo, energy, and LSPs are sampled every 40ms: interpolate the 3 frames
    // in between
    for (i = 0, weight = 0.25; i < 3; i++, weight += 0.25) {
        interpolate_lsp_ver2(&lsps[i][0], prev_lsps_dec, &lsps[3][0], weight, LPC_ORD);
        interp_Wo2(&model[i], &prev_model_dec, &model[3], weight, c2const.Wo_min);
        e[i] = interp_energy2(prev_e_dec, e[3], weight);
    }

    // then recover spectral amplitudes
    for (i = 0; i < 4; i++) {
        lsp_to_lpc(&lsps[i][0], &ak[i][0], LPC_ORD);
        aks_to_M2(fftr_fwd_cfg, &ak[i][0], LPC_ORD, &model[i], e[i], &snr, 0, 0, lpc_pf, bass_boost, beta, gamma, Aw);
        apply_lpc_correction(&model[i]);
        synthesise_one_frame(&speech[n_samp * i], &model[i], Aw, 1.0);
    }

    prev_model_dec = model[3];
    prev_e_dec = e[3];
    for (i = 0; i < LPC_ORD; i++) prev_lsps_dec[i] = lsps[3][i];
}

// ---- 700C: 28 bits / 40 ms (FreeDV 700C/D/E) -----------------------------------
//   frame 4 only: 18 bit two stage VQ (9 + 9) of the rate K amplitudes, 4
//   bits energy, 6 bits log Wo (index 0 = unvoiced); natural binary

void Codec2::State::encode_700c(unsigned char *bits, const short speech[]) {
    MODEL model;
    int indexes[4], i, M = 4;
    unsigned int nbit = 0;

    std::memset(bits, '\0', ((bitsPerFrameOf(mode) + 7) / 8));

    for (i = 0; i < M; i++) {
        analyse_one_frame(&model, &speech[i * n_samp]);
    }

    const int K = 20;
    float rate_K_vec[K], mean;
    float rate_K_vec_no_mean[K], rate_K_vec_no_mean_[K];

    newamp1_model_to_indexes(&c2const, indexes, &model, rate_K_vec, rate_K_sample_freqs_kHz, K, &mean,
                             rate_K_vec_no_mean, rate_K_vec_no_mean_, &se, eq, eq_en);
    nse += K;

    pack_natural_or_gray(bits, &nbit, indexes[0], 9, 0);
    pack_natural_or_gray(bits, &nbit, indexes[1], 9, 0);
    pack_natural_or_gray(bits, &nbit, indexes[2], 4, 0);
    pack_natural_or_gray(bits, &nbit, indexes[3], 6, 0);
}

void Codec2::State::decode_700c(short speech[], const unsigned char *bits) {
    MODEL model[4];
    int indexes[4];
    int i;
    unsigned int nbit = 0;

    std::memset(model, 0, sizeof model);

    indexes[0] = unpack_natural_or_gray(bits, &nbit, 9, 0);
    indexes[1] = unpack_natural_or_gray(bits, &nbit, 9, 0);
    indexes[2] = unpack_natural_or_gray(bits, &nbit, 4, 0);
    indexes[3] = unpack_natural_or_gray(bits, &nbit, 6, 0);

    const int M = 4;
    COMP HH[M][MAX_AMP + 1];
    float interpolated_surface_[M][NEWAMP1_K];

    newamp1_indexes_to_model(&c2const, model, &HH[0][0], &interpolated_surface_[0][0], prev_rate_K_vec_, &Wo_left,
                             &voicing_left, rate_K_sample_freqs_kHz, NEWAMP1_K, phase_fft_fwd_cfg, phase_fft_inv_cfg,
                             indexes, post_filter_en);

    for (i = 0; i < M; i++) {
        // 700C is a little quieter so lets apply some experimentally
        // derived audio gain
        synthesise_one_frame(&speech[n_samp * i], &model[i], &HH[i][0], 1.5);
    }
}

// codec2_energy_700c() (Jeroen Vreeken)
float Codec2::State::energy_700c(const unsigned char *bits) const {
    int indexes[4];
    unsigned int nbit = 0;

    indexes[0] = unpack_natural_or_gray(bits, &nbit, 9, 0);
    indexes[1] = unpack_natural_or_gray(bits, &nbit, 9, 0);
    indexes[2] = unpack_natural_or_gray(bits, &nbit, 4, 0);
    indexes[3] = unpack_natural_or_gray(bits, &nbit, 6, 0);

    float mean = kNewamp1EnergyCb[0].cb[indexes[2]];
    mean -= 10;
    if (indexes[3] == 0) mean -= 10;

    return POW10F(mean / 10.0);
}

// ============================================================================
//  codec::Codec2
// ============================================================================

Codec2::Codec2(Mode mode) : s_(new State(mode)) {}

Codec2::~Codec2() {}

Codec2::Mode Codec2::mode() const { return s_->mode; }

int Codec2::bitsPerFrame() const { return bitsPerFrameOf(s_->mode); }

int Codec2::bytesPerFrame() const { return (bitsPerFrame() + 7) / 8; }

int Codec2::samplesPerFrame() const { return samplesPerFrameOf(s_->mode); }

void Codec2::encode(const short *speech, unsigned char *bits) {
    switch (s_->mode) {
    case Mode3200: s_->encode_3200(bits, speech); break;
    case Mode2400: s_->encode_2400(bits, speech); break;
    case Mode1600: s_->encode_1600(bits, speech); break;
    case Mode1400: s_->encode_1400(bits, speech); break;
    case Mode1300: s_->encode_1300(bits, speech); break;
    case Mode700C: s_->encode_700c(bits, speech); break;
    }
}

void Codec2::decodeBer(const unsigned char *bits, short *speech, float berEstimate) {
    switch (s_->mode) {
    case Mode3200: s_->decode_3200(speech, bits); break;
    case Mode2400: s_->decode_2400(speech, bits); break;
    case Mode1600: s_->decode_1600(speech, bits); break;
    case Mode1400: s_->decode_1400(speech, bits); break;
    case Mode1300: s_->decode_1300(speech, bits, berEstimate); break;
    case Mode700C: s_->decode_700c(speech, bits); break;
    }
}

void Codec2::decode(const unsigned char *bits, short *speech) { decodeBer(bits, speech, 0.0f); }

void Codec2::decode(const unsigned char *bits, float *speech) {
    short pcm[320];
    decodeBer(bits, pcm, 0.0f);
    const int n = samplesPerFrame();
    for (int i = 0; i < n; ++i) speech[i] = pcm[i] * (1.0f / 32768.0f);
}

void Codec2::reset() {
    // Keep the user's settings, as a new codec configured the same way.
    const int lpc_pf = s_->lpc_pf, bass_boost = s_->bass_boost, gray = s_->gray;
    const float beta = s_->beta, gamma = s_->gamma;
    const bool pf = s_->post_filter_en, eq = s_->eq_en;
    s_->create(s_->mode);
    s_->lpc_pf = lpc_pf;
    s_->bass_boost = bass_boost;
    s_->gray = gray;
    s_->beta = beta;
    s_->gamma = gamma;
    s_->post_filter_en = pf;
    s_->eq_en = eq;
}

// codec2_get_energy()
float Codec2::energy(const unsigned char *bits) const {
    MODEL model;
    float xq_dec[2] = {0.0f, 0.0f};
    int e_index, WoE_index;
    float e = 0.0f;
    unsigned int nbit;

    std::memset(&model, 0, sizeof model);
    switch (s_->mode) {
    case Mode3200:
    case Mode1600:
        nbit = 1 + 1 + WO_BITS;
        e_index = unpack(bits, &nbit, E_BITS);
        e = decode_energy(e_index, E_BITS);
        break;
    case Mode2400:
    case Mode1400:
        nbit = 1 + 1;
        WoE_index = unpack(bits, &nbit, WO_E_BITS);
        decode_WoE(&s_->c2const, &model, &e, xq_dec, WoE_index);
        break;
    case Mode1300:
        nbit = 1 + 1 + 1 + 1 + WO_BITS;
        e_index = unpack_natural_or_gray(bits, &nbit, E_BITS, s_->gray);
        e = decode_energy(e_index, E_BITS);
        break;
    case Mode700C:
        e = s_->energy_700c(bits);
        break;
    }
    return e;
}

void Codec2::setLpcPostFilter(bool enable, bool bassBoost, float beta, float gamma) {
    // codec2 asserts 0 <= beta, gamma <= 1; NaN becomes the default
    if (!(beta >= 0.0f)) beta = (beta < 0.0f) ? 0.0f : (float)LPCPF_BETA;
    if (beta > 1.0f) beta = 1.0f;
    if (!(gamma >= 0.0f)) gamma = (gamma < 0.0f) ? 0.0f : (float)LPCPF_GAMMA;
    if (gamma > 1.0f) gamma = 1.0f;
    s_->lpc_pf = enable ? 1 : 0;
    s_->bass_boost = bassBoost ? 1 : 0;
    s_->beta = beta;
    s_->gamma = gamma;
}

void Codec2::setGray(bool gray) { s_->gray = gray ? 1 : 0; }

void Codec2::set700cPostFilter(bool enable) { s_->post_filter_en = enable; }

void Codec2::set700cEq(bool enable) {
    s_->eq_en = enable;
    s_->se = 0.0;
    s_->nse = 0;
}

float Codec2::var700c() const {
    if (s_->nse)
        return s_->se / s_->nse;
    else
        return 0;
}

int Codec2::spareBitIndex() const {
    switch (s_->mode) {
    case Mode1300: return 2;  // bit 2 (3th bit) is v2 (third voicing bit)
    case Mode1400: return 10; // bit 10 (11th bit) is v2 (third voicing bit)
    case Mode1600: return 15; // bit 15 (16th bit) is v2 (third voicing bit)
    default: break;
    }
    return -1;
}

// codec2_rebuild_spare_bit(): if either adjacent frame is voiced, make this
// one voiced.
int Codec2::rebuildSpareBit(unsigned char *unpacked_bits) const {
    int v1, v3;

    v1 = unpacked_bits[1];

    switch (s_->mode) {
    case Mode1300:
        v3 = unpacked_bits[1 + 1 + 1];
        unpacked_bits[2] = (v1 || v3);
        return 0;
    case Mode1400:
        v3 = unpacked_bits[1 + 1 + 8 + 1];
        unpacked_bits[10] = (v1 || v3);
        return 0;
    case Mode1600:
        v3 = unpacked_bits[1 + 1 + 8 + 5 + 1];
        unpacked_bits[15] = (v1 || v3);
        return 0;
    default: break;
    }
    return -1;
}

} // namespace codec
