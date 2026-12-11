// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/HevcCabac.cpp
//  Layer:  Library libtuiradio-dtv (internal)
//
//  What this file does
//  -------------------
//  HEVC's context variables (ITU-T H.265 9.3): their initial values
//  (Tables 9-5 to 9-37) for the three initialization types.  The arithmetic
//  decoding engine (9.3.4.3) is H.264's, shared: H264CabacEngine.h.
// ============================================================================
#include "HevcInternal.h"

namespace dtv {
namespace hevc {

namespace {

const std::uint8_t CNU = 154;

// initValue per context, for initType 0 (I), 1 and 2, in CtxOffsets order.
const std::uint8_t kInit[3][CTX_COUNT] = {
    {
        153,                                                                   // sao_merge
        200,                                                                   // sao_type_idx
        139, 141, 157,                                                         // split_cu_flag
        154,                                                                   // cu_transquant_bypass_flag
        CNU, CNU, CNU,                                                         // cu_skip_flag
        CNU,                                                                   // pred_mode_flag
        184, CNU, CNU, CNU,                                                    // part_mode
        184,                                                                   // prev_intra_luma_pred_flag
        63,                                                                    // intra_chroma_pred_mode
        CNU,                                                                   // rqt_root_cbf
        CNU,                                                                   // merge_flag
        CNU,                                                                   // merge_idx
        CNU, CNU, CNU, CNU, CNU,                                               // inter_pred_idc
        CNU, CNU,                                                              // ref_idx
        CNU,                                                                   // mvp_flag
        153, 138, 138,                                                         // split_transform_flag
        111, 141,                                                              // cbf_luma
        94, 138, 182, 154, 154,                                                // cbf_cb / cbf_cr
        CNU,                                                                   // abs_mvd_greater0
        CNU,                                                                   // abs_mvd_greater1
        154, 154,                                                              // cu_qp_delta_abs
        139, 139,                                                              // transform_skip_flag
        110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111, 79, 108, 123, 63,  // last_x_prefix
        110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111, 79, 108, 123, 63,  // last_y_prefix
        91, 171, 134, 141,                                                     // coded_sub_block_flag
        111, 111, 125, 110, 110, 94, 124, 108, 124, 107, 125, 141, 179, 153, 125, 107, 125, 141, 179, 153, 125, 107,
        125, 141, 179, 153, 125, 140, 139, 182, 182, 152, 136, 152, 136, 153, 136, 139, 111, 136, 139, 111, 141, 111,  // sig
        140, 92, 137, 138, 140, 152, 138, 139, 153, 74, 149, 92, 139, 107, 122, 152, 140, 179, 166, 182, 140, 227, 122,
        197,                                                                   // greater1
        138, 153, 136, 167, 152, 152,                                          // greater2
    },
    {
        153, 185, 107, 139, 126, 154, 197, 185, 201, 149, 154, 139, 154, 154, 154, 152, 79, 110, 122, 95, 79, 63, 31, 31,
        153, 153, 168, 124, 138, 94, 153, 111, 149, 107, 167, 154, 154, 140, 198, 154, 154, 139, 139,
        125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95, 94, 108, 123, 108,
        125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95, 94, 108, 123, 108,
        121, 140, 61, 154,
        155, 154, 139, 153, 139, 123, 123, 63, 153, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154, 166,
        183, 140, 136, 153, 154, 170, 153, 123, 123, 107, 121, 107, 121, 167, 151, 183, 140, 151, 183, 140, 140, 140,
        154, 196, 196, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136, 137, 169, 194, 166, 167, 154, 167, 137,
        182,
        107, 167, 91, 122, 107, 167,
    },
    {
        153, 160, 107, 139, 126, 154, 197, 185, 201, 134, 154, 139, 154, 154, 183, 152, 79, 154, 137, 95, 79, 63, 31, 31,
        153, 153, 168, 224, 167, 122, 153, 111, 149, 92, 167, 154, 154, 169, 198, 154, 154, 139, 139,
        125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126, 111, 111, 79, 108, 123, 93,
        125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126, 111, 111, 79, 108, 123, 93,
        121, 140, 61, 154,
        170, 154, 139, 153, 139, 123, 123, 63, 124, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154, 166,
        183, 140, 136, 153, 154, 170, 153, 138, 138, 122, 121, 122, 121, 167, 151, 183, 140, 151, 183, 140, 140, 140,
        154, 196, 167, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136, 122, 169, 208, 166, 167, 154, 152, 167,
        182,
        107, 167, 91, 107, 107, 167,
    }};

}  // namespace

void Cabac::initContexts(int sliceType, bool cabacInitFlag, int qp) {
    int initType = 0;
    if (sliceType == SliceP) initType = cabacInitFlag ? 2 : 1;
    else if (sliceType == SliceB) initType = cabacInitFlag ? 1 : 2;
    const int q = clip3(0, 51, qp);
    for (int i = 0; i < CTX_COUNT; ++i) {
        const int v = kInit[initType][i];
        const int m = (v >> 4) * 5 - 45, n = ((v & 15) << 3) - 16;
        state[i] = CabacEngine::initState(m, n, q);
    }
}

}  // namespace hevc
}  // namespace dtv
