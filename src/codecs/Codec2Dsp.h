// ============================================================================
//  tuiradio-codecs - Codec 2 internals (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
//  Ported to C++11 from codec2 (David Rowe VK5DGR and contributors,
//  LGPL-2.1; see licenses/codec2) and its copy of KISS FFT (Mark
//  Borgerding, BSD-3-Clause, notice in Codec2Dsp.cpp).
// ----------------------------------------------------------------------------
//  File:   src/codecs/Codec2Dsp.h
//  Layer:  Library libtuiradio-codecs (internal: the Codec 2 port)
//
//  What this file does
//  -------------------
//  Declares what the Codec 2 port's files share: codec2's constants
//  (defines.h, quantise.h, newamp1.h), its MODEL and C2CONST, the KISS FFT
//  it is built with, and the functions of sine.c, nlp.c, lpc.c, lsp.c,
//  phase.c, postfilter.c, interp.c (Codec2Dsp.cpp), quantise.c, newamp1.c,
//  mbest.c, pack.c (Codec2Quant.cpp) under their codec2 names, plus the
//  codebooks (Codec2Codebooks.cpp, generated).
//
//  Why the math wrappers
//  ---------------------
//  codec2 is C: cosf(x) with a double x rounds x to float first, cos(x)
//  computes in double.  In C++ <cmath>'s overloads choose by argument type,
//  so a direct port would silently change precision.  Every libm call below
//  goes through a wrapper with codec2's exact C prototype (c2::cosf takes a
//  float, c2::pow takes doubles), which is what keeps the port bit-exact.
//  Arithmetic expressions are kept as codec2 writes them (same operand
//  types, same order, same statement boundaries) for the same reason:
//  double constants like PI promote, float * float does not, and the
//  compiler may fuse a * b + c only within one expression.
//
//  How it fits in
//  --------------
//  Only Codec2.cpp and the port's other files use this; the public face is
//  codec::Codec2 (Codec2.h).  Everything is in namespace codec::c2.  No
//  mutable global state: codec2's one static (codec2_rand's seed) is a
//  member of each codec, passed in where codec2 called codec2_rand().
//
//  Contributing
//  ------------
//  Keep names, structure and operation order codec2's; the tests compare
//  bits and samples with the original C.  Strict C++11.
// ============================================================================
#ifndef TUIRADIO_CODECS_CODEC2_DSP_H
#define TUIRADIO_CODECS_CODEC2_DSP_H

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace codec {
namespace c2 {

// ---- defines.h, quantise.h, newamp1.h --------------------------------------

const float N_S = 0.01f;        // internal processing frame, s (a float in codec2's calls)
const double TW_S = 0.005;      // trapezoidal synthesis window overlap, s
const int MAX_AMP = 160;        // maximum number of harmonics
const double PI = 3.141592654;  // codec2's PI (a double literal, 10 digits)
const double TWO_PI = 6.283185307;
const double M_PI_ = 3.14159265358979323846;  // libm's M_PI, which newamp1.c uses
const int FFT_ENC = 512;
const int FFT_DEC = 512;
const double V_THRESH = 6.0;
const int LPC_ORD = 10;
const double M_PITCH_S = 0.0400;
const double P_MIN_S = 0.0025;
const double P_MAX_S = 0.0200;

const int WO_BITS = 7;
const int E_BITS = 5;
const double E_MIN_DB = -10.0;
const double E_MAX_DB = 40.0;
const int LSP_SCALAR_INDEXES = 10;
const int LSPD_SCALAR_INDEXES = 10;
const int WO_E_BITS = 8;
const double LPCPF_GAMMA = 0.5;
const double LPCPF_BETA = 0.2;

const int NEWAMP1_PHASE_NFFT = 128;
const int NEWAMP1_K = 20;
const int NEWAMP1_VQ_MBEST_DEPTH = 5;
const int MBEST_STAGES = 4;

// The sizes at Fs = 8 kHz, the only rate the codec runs at here (codec2
// also allows 16 kHz in c2const_create, which no mode uses).
const int N_SAMP = 80;   // samples per 10 ms frame
const int M_PITCH = 320; // pitch analysis window

// ---- libm with codec2's C prototypes (see the header) ----------------------

inline float cosf(float x) { return std::cos(x); }
inline float sinf(float x) { return std::sin(x); }
inline float sqrtf(float x) { return std::sqrt(x); }
inline float log10f(float x) { return std::log10(x); }
inline float logf(float x) { return std::log(x); }
inline float powf(float x, float y) { return std::pow(x, y); }
inline float expf(float x) { return std::exp(x); }
inline float floorf(float x) { return std::floor(x); }
inline float ceilf(float x) { return std::ceil(x); }
inline float fabsf(float x) { return std::fabs(x); }
inline float acosf(float x) { return std::acos(x); }
inline float atan2f(float y, float x) { return std::atan2(y, x); }
inline double floor(double x) { return std::floor(x); }
inline double round(double x) { return std::round(x); }
inline double pow(double x, double y) { return std::pow(x, y); }

// defines.h's POW10F without _GNU_SOURCE (macOS, and any libc without
// exp10f): expf(2.302585092994046f * (x)).  A macro in codec2, so its
// argument's type decides: x double -> the product is double, then rounded
// to float for expf.  Taking a double here gives that for both cases (a
// float x is exact in double, and float * float is exact in double before
// the single rounding to float).
inline float POW10F(double x) { return expf(2.302585092994046f * x); }

// ---- defines.h's structures -------------------------------------------------

struct COMP {
    float real;
    float imag;
};

struct C2CONST {
    int Fs;      // sample rate of this instance
    int n_samp;  // number of samples per 10ms frame at Fs
    int max_amp; // maximum number of harmonics
    int m_pitch; // pitch estimation window size in samples
    int p_min;   // minimum pitch period in samples
    int p_max;   // maximum pitch period in samples
    float Wo_min;
    float Wo_max;
    int nw; // analysis window size in samples
    int tw; // trapezoidal synthesis window overlap
};

struct MODEL {
    float Wo;              // fundamental frequency estimate in radians
    int L;                 // number of harmonics
    float A[MAX_AMP + 1];  // amplitude of each harmonic
    float phi[MAX_AMP + 1];// phase of each harmonic
    int voiced;            // non-zero if this frame is voiced
};

struct Codebook {
    int k;           // dimension of vector
    int log2m;       // number of bits in m
    int m;           // elements in codebook
    const float *cb; // the elements
};

extern const Codebook kLspCb[10];         // lsp_cb: lsp1..10.txt
extern const Codebook kLspCbd[10];        // lsp_cbd: dlsp1..10.txt
extern const Codebook kGeCb[1];           // ge_cb: gecb.txt
extern const Codebook kNewamp1VqCb[2];    // newamp1vq_cb: train_120_1/2.txt
extern const Codebook kNewamp1EnergyCb[1];// newamp1_energy_cb: newamp1_energy_q.txt

// ---- KISS FFT (kiss_fft.c, kiss_fftr.c), floating point, out of place ------

class KissFft {
public:
    KissFft() : nfft_(0), inverse_(0) {}
    void init(int nfft, int inverse);
    // kiss_fft(cfg, fin, fout); fin and fout must not overlap.
    void run(const COMP *fin, COMP *fout) const;
    int nfft() const { return nfft_; }
    int inverse() const { return inverse_; }

private:
    void work(COMP *Fout, const COMP *f, std::size_t fstride, const int *factors) const;
    void bfly2(COMP *Fout, std::size_t fstride, int m) const;
    void bfly3(COMP *Fout, std::size_t fstride, std::size_t m) const;
    void bfly4(COMP *Fout, std::size_t fstride, std::size_t m) const;
    void bfly5(COMP *Fout, std::size_t fstride, int m) const;
    void bflyGeneric(COMP *Fout, std::size_t fstride, int m, int p) const;

    int nfft_;
    int inverse_;
    int factors_[64];
    std::vector<COMP> twiddles_;
};

class KissFftr {
public:
    void init(int nfft, int inverse);
    // kiss_fftr: nfft reals in, nfft/2+1 complex out (forward plan only).
    void forward(const float *timedata, COMP *freqdata);
    // kiss_fftri: nfft/2+1 complex in, nfft reals out (inverse plan only).
    void inverse(const COMP *freqdata, float *timedata);

private:
    KissFft sub_;
    std::vector<COMP> tmpbuf_, superTwiddles_, packed_;
};

// codec2_fft_inplace(): through a copy, as codec2 does for sizes <= 512.
void fft_inplace(const KissFft &cfg, COMP *inout);

// ---- nlp.c ------------------------------------------------------------------

struct NLP {
    static const int PMAX_M = 320;
    static const int DEC = 5;
    static const int NLP_NTAP = 48;
    int Fs;
    int m;
    float w[PMAX_M / DEC];   // DFT window
    float sq[PMAX_M];        // squared speech samples
    float mem_x, mem_y;      // memory for notch filter
    float mem_fir[NLP_NTAP]; // decimation FIR filter memory
    KissFft fft_cfg;
};

void nlp_create(NLP &nlp, const C2CONST *c2const);
float nlp(NLP &nlp, float Sn[], int n, float *pitch, COMP Sw[], float W[], float *prev_f0);

// ---- sine.c -----------------------------------------------------------------

C2CONST c2const_create(int Fs, float framelength_s);
void make_analysis_window(const C2CONST *c2const, const KissFft &fft_fwd_cfg, float w[], float W[]);
void dft_speech(const C2CONST *c2const, const KissFft &fft_fwd_cfg, COMP Sw[], float Sn[], float w[]);
void two_stage_pitch_refinement(const C2CONST *c2const, MODEL *model, COMP Sw[]);
void estimate_amplitudes(MODEL *model, COMP Sw[], float W[], int est_phase);
float est_voicing_mbe(const C2CONST *c2const, MODEL *model, COMP Sw[], float W[]);
void make_synthesis_window(const C2CONST *c2const, float Pn[]);
void synthesise(int n_samp, KissFftr &fftr_inv_cfg, float Sn_[], MODEL *model, float Pn[], int shift);
// codec2_rand(): the seed is the caller's (codec2 kept it in a static).
int codec2_rand(std::uint32_t &next);
const int CODEC2_RAND_MAX = 32767;

// ---- lpc.c, lsp.c -------------------------------------------------------------

void autocorrelate(float Sn[], float Rn[], int Nsam, int order);
void levinson_durbin(float R[], float lpcs[], int order);
int lpc_to_lsp(float *a, int order, float *freq, int nb, float delta);
void lsp_to_lpc(float *lsp, float *ak, int order);

// ---- phase.c, postfilter.c, interp.c -----------------------------------------

void sample_phase(MODEL *model, COMP H[], COMP A[]);
void phase_synth_zero_order(int n_samp, MODEL *model, float *ex_phase, COMP H[], std::uint32_t &rand_next);
void mag_to_phase(float phase[], float Gdbfk[], int Nfft, const KissFft &fft_fwd_cfg, const KissFft &fft_inv_cfg);
void postfilter(MODEL *model, float *bg_est, std::uint32_t &rand_next);
void interp_Wo(MODEL *interp, MODEL *prev, MODEL *next, float Wo_min);
void interp_Wo2(MODEL *interp, MODEL *prev, MODEL *next, float weight, float Wo_min);
float interp_energy(float prev_e, float next_e);
float interp_energy2(float prev_e, float next_e, float weight);
void interpolate_lsp_ver2(float interp[], float prev[], float next[], float weight, int order);

// ---- quantise.c ---------------------------------------------------------------

inline int lsp_bits(int i) { return kLspCb[i].log2m; }
inline int lspd_bits(int i) { return kLspCbd[i].log2m; }
long quantise(const float *cb, float vec[], float w[], int k, int m, float *se);
void encode_lspds_scalar(int indexes[], float lsp[], int order);
void decode_lspds_scalar(float lsp_[], int indexes[], int order);
int check_lsp_order(float lsp[], int order);
void aks_to_M2(KissFftr &fftr_fwd_cfg, float ak[], int order, MODEL *model, float E, float *snr, int dump, int sim_pf,
               int pf, int bass_boost, float beta, float gamma, COMP Aw[]);
int encode_Wo(const C2CONST *c2const, float Wo, int bits);
float decode_Wo(const C2CONST *c2const, int index, int bits);
int encode_log_Wo(const C2CONST *c2const, float Wo, int bits);
float decode_log_Wo(const C2CONST *c2const, int index, int bits);
float speech_to_uq_lsps(float lsp[], float ak[], float Sn[], float w[], int m_pitch, int order);
void encode_lsps_scalar(int indexes[], float lsp[], int order);
void decode_lsps_scalar(float lsp[], int indexes[], int order);
void bw_expand_lsps(float lsp[], int order, float min_sep_low, float min_sep_high);
void apply_lpc_correction(MODEL *model);
int encode_energy(float e, int bits);
float decode_energy(int index, int bits);
int encode_WoE(MODEL *model, float e, float xq[]);
void decode_WoE(const C2CONST *c2const, MODEL *model, float *e, float xq[], int n1);

// ---- newamp1.c ------------------------------------------------------------------

float ftomel(float fHz);
void mel_sample_freqs_kHz(float rate_K_sample_freqs_kHz[], int K, float mel_start, float mel_end);
void newamp1_model_to_indexes(const C2CONST *c2const, int indexes[], MODEL *model, float rate_K_vec[],
                              float rate_K_sample_freqs_kHz[], int K, float *mean, float rate_K_vec_no_mean[],
                              float rate_K_vec_no_mean_[], float *se, float *eq, int eq_en);
void newamp1_indexes_to_model(const C2CONST *c2const, MODEL model_[], COMP H[], float *interpolated_surface_,
                              float prev_rate_K_vec_[], float *Wo_left, int *voicing_left,
                              float rate_K_sample_freqs_kHz[], int K, const KissFft &fwd_cfg,
                              const KissFft &inv_cfg, int indexes[], int post_filter_en);

// ---- pack.c ---------------------------------------------------------------------

void pack(unsigned char *bitArray, unsigned int *bitIndex, int field, unsigned int fieldWidth);
void pack_natural_or_gray(unsigned char *bitArray, unsigned int *bitIndex, int field, unsigned int fieldWidth,
                          unsigned int gray);
int unpack(const unsigned char *bitArray, unsigned int *bitIndex, unsigned int fieldWidth);
int unpack_natural_or_gray(const unsigned char *bitArray, unsigned int *bitIndex, unsigned int fieldWidth,
                           unsigned int gray);

} // namespace c2
} // namespace codec

#endif // TUIRADIO_CODECS_CODEC2_DSP_H
