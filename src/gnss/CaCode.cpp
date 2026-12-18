// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/CaCode.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  Generates the C/A Gold codes (CaCode.h).
//
//  How it fits in
//  --------------
//  Called once per satellite by the acquisition, tracking and simulator.
//
//  Contributing
//  ------------
//  Delay tables: GPS from IS-GPS-200 Table 3-Ia, SBAS from RTCA DO-229
//  Appendix A, QZSS from IS-QZSS-PNT.  Tests: tests/test_gnss.cpp.
// ============================================================================
#include "gnss/CaCode.h"

#include "gnss/Gnss.h"

namespace gnss {

namespace {

const int kRegisterBits = 10;
const int kGpsDelay[] = {5,   6,   7,   8,   17,  18,  139, 140, 141, 251, 252, 254, 255, 256, 257, 258,
                         469, 470, 471, 472, 473, 474, 509, 512, 513, 514, 515, 516, 859, 860, 861, 862};
const int kSbasDelay[] = {145, 175, 52,  21,  237, 235, 886,  657, 634, 762, 355, 1012, 176,
                          603, 130, 359, 595, 68,  386, 797,  456, 499, 883, 307, 127,  211,
                          121, 118, 163, 628, 853, 484, 289,  811, 202, 1021, 463, 568, 904};
const int kQzssDelay[] = {339, 208, 711, 189, 263, 537, 663, 942, 173, 900};
// G2 delays in none of the three tables above (checked by test_gnss).
const int kReferenceDelay[kReferenceCount] = {3, 10, 20, 30, 40, 50, 60, 70};
// IS-GPS-200 Table 3-Ia: the two G2 stages whose sum is the code's G2 output.
const int kGpsTaps[][2] = {{2, 6}, {3, 7}, {4, 8}, {5, 9}, {1, 9}, {2, 10}, {1, 8}, {2, 9}, {3, 10}, {2, 3}, {3, 4},
                           {5, 6}, {6, 7}, {7, 8}, {8, 9}, {9, 10}, {1, 4}, {2, 5}, {3, 6}, {4, 7}, {5, 8}, {6, 9},
                           {1, 3}, {4, 6}, {5, 7}, {6, 8}, {7, 9}, {8, 10}, {1, 6}, {2, 7}, {3, 8}, {4, 9}};

// One full period of G1 or G2's last stage, stage 1 = index 0.
void sequences(std::vector<std::uint8_t>& g1, std::vector<std::uint8_t>& g2) {
    std::uint8_t r1[kRegisterBits], r2[kRegisterBits];
    for (int i = 0; i < kRegisterBits; ++i) r1[i] = r2[i] = 1;
    g1.resize(kCodeLength);
    g2.resize(kCodeLength);
    for (int n = 0; n < kCodeLength; ++n) {
        g1[n] = r1[9];
        g2[n] = r2[9];
        std::uint8_t f1 = r1[2] ^ r1[9];
        std::uint8_t f2 = r2[1] ^ r2[2] ^ r2[5] ^ r2[7] ^ r2[8] ^ r2[9];
        for (int i = kRegisterBits - 1; i > 0; --i) {
            r1[i] = r1[i - 1];
            r2[i] = r2[i - 1];
        }
        r1[0] = f1;
        r2[0] = f2;
    }
}

}  // namespace

bool isReferenceCode(int prn) { return prn >= kReferenceFirst && prn < kReferenceFirst + kReferenceCount; }

int caG2Delay(int prn) {
    if (isReferenceCode(prn)) return kReferenceDelay[prn - kReferenceFirst];
    switch (systemOf(prn)) {
    case System::Gps: return kGpsDelay[prn - kGpsFirst];
    case System::Sbas: return kSbasDelay[prn - kSbasFirst];
    case System::Qzss: return kQzssDelay[prn - kQzssFirst];
    default: return 0;
    }
}

std::vector<std::int8_t> caCode(int prn) {
    std::vector<std::int8_t> code;
    int delay = caG2Delay(prn);
    if (!delay) return code;
    std::vector<std::uint8_t> g1, g2;
    sequences(g1, g2);
    code.resize(kCodeLength);
    for (int n = 0; n < kCodeLength; ++n) {
        std::uint8_t bit = g1[n] ^ g2[(n + kCodeLength - delay) % kCodeLength];
        code[n] = bit ? -1 : 1;
    }
    return code;
}

std::vector<std::uint8_t> caCodePhaseSelect(int prn) {
    std::vector<std::uint8_t> code;
    if (systemOf(prn) != System::Gps) return code;
    const int* taps = kGpsTaps[prn - kGpsFirst];
    std::uint8_t r1[kRegisterBits], r2[kRegisterBits];
    for (int i = 0; i < kRegisterBits; ++i) r1[i] = r2[i] = 1;
    code.resize(kCodeLength);
    for (int n = 0; n < kCodeLength; ++n) {
        code[n] = r1[9] ^ r2[taps[0] - 1] ^ r2[taps[1] - 1];
        std::uint8_t f1 = r1[2] ^ r1[9];
        std::uint8_t f2 = r2[1] ^ r2[2] ^ r2[5] ^ r2[7] ^ r2[8] ^ r2[9];
        for (int i = kRegisterBits - 1; i > 0; --i) {
            r1[i] = r1[i - 1];
            r2[i] = r2[i - 1];
        }
        r1[0] = f1;
        r2[0] = f2;
    }
    return code;
}

unsigned caFirstTenOctal(int prn) {
    std::vector<std::int8_t> c = caCode(prn);
    if (c.empty()) return 0;
    unsigned v = 0;
    for (int i = 0; i < 10; ++i) v = (v << 1) | (c[i] < 0 ? 1u : 0u);
    // As IS-GPS-200 writes it: the ten bits read as an octal number.
    unsigned octal = 0, place = 1;
    while (v) {
        octal += (v & 7u) * place;
        v >>= 3;
        place *= 10;
    }
    return octal;
}

}  // namespace gnss
