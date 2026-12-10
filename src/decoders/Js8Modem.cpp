// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8Modem.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The JS8 modem of Js8Modem.h.  From JS8Call (GPL-3.0, Jordan Sherer KN4CRD
//  and contributors): the submode numbers (JS8Submode.cpp, commons.h), the
//  Costas arrays (JS8.hpp), the frame alphabet, CRC12 and checkCRC12,
//  extractmessage174 (unpackInfo), encode (encodeTones), bpdecode174
//  (bpDecode) and its Mn / Nm tables and the generator ("parity") rows
//  (JS8.cpp; from WSJT-X's ldpc_174_87_params.f90).
//
//  The receiver is TUIRadio's own, built like its FT8 engine (Ftx.cpp):
//    1. a spectrogram, two symbols per FFT (bins half a tone apart), four
//       steps a symbol;
//    2. for every bin and time step, the 21 Costas tones' power over the
//       other tones' (JS8Call's sync measure), the best time per bin, the
//       strongest few hundred kept;
//    3. each candidate lined up on its Costas blocks by direct correlation
//       (a grid of times and frequencies, then three halving refinements);
//    4. the 8 tone amplitudes of every symbol at the exact frequencies and
//       symbol boundaries, bit likelihoods (best tone with the bit set over
//       best without), belief propagation, the CRC;
//    5. what decoded is subtracted (each symbol's tone fitted in amplitude
//       and phase) and the search runs again for what it hid.
//  JS8Call works differently (it mixes each candidate down and filters it,
//  and tries two- and three-symbol coherent metrics); not ported.
// ============================================================================
#include "Js8Modem.h"

#include "Ftx.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <bitset>
#include <set>

namespace dec {
namespace js8 {

namespace {

const double kPi = 3.14159265358979323846;

// LDPC (174,87) tables, from JS8Call JS8.cpp (Mn, Nm: ldpc_174_87_params.f90, 0-based; the generator rows as hex).
const short kMn[174][3] = {
    {0, 24, 68}, {1, 4, 72}, {2, 31, 67}, {3, 50, 60}, {5, 62, 69}, {6, 32, 78}, {7, 49, 85}, {8, 36, 42}, {9, 40, 64},
    {10, 13, 63}, {11, 74, 76}, {12, 22, 80}, {14, 15, 81}, {16, 55, 65}, {17, 52, 59}, {18, 30, 51}, {19, 66, 83}, {20,
    28, 71}, {21, 23, 43}, {25, 34, 75}, {26, 35, 37}, {27, 39, 41}, {29, 53, 54}, {33, 48, 86}, {38, 56, 57}, {44, 73,
    82}, {45, 61, 79}, {46, 47, 84}, {58, 70, 77}, {0, 49, 52}, {1, 46, 83}, {2, 24, 78}, {3, 5, 13}, {4, 6, 79}, {7,
    33, 54}, {8, 35, 68}, {9, 42, 82}, {10, 22, 73}, {11, 16, 43}, {12, 56, 75}, {14, 26, 55}, {15, 27, 28}, {17, 18,
    58}, {19, 39, 62}, {20, 34, 51}, {21, 53, 63}, {23, 61, 77}, {25, 31, 76}, {29, 71, 84}, {30, 64, 86}, {32, 38, 50},
    {36, 47, 74}, {37, 69, 70}, {40, 41, 67}, {44, 66, 85}, {45, 80, 81}, {48, 65, 72}, {57, 59, 65}, {60, 64, 84}, {0,
    13, 20}, {1, 12, 58}, {2, 66, 81}, {3, 31, 72}, {4, 35, 53}, {5, 42, 45}, {6, 27, 74}, {7, 32, 70}, {8, 48, 75}, {9,
    57, 63}, {10, 47, 67}, {11, 18, 44}, {14, 49, 60}, {15, 21, 25}, {16, 71, 79}, {17, 39, 54}, {19, 34, 50}, {22, 24,
    33}, {23, 62, 86}, {26, 38, 73}, {28, 77, 82}, {29, 69, 76}, {30, 68, 83}, {21, 36, 85}, {37, 40, 80}, {41, 43, 56},
    {46, 52, 61}, {51, 55, 78}, {59, 74, 80}, {0, 38, 76}, {1, 15, 40}, {2, 30, 53}, {3, 35, 77}, {4, 44, 64}, {5, 56,
    84}, {6, 13, 48}, {7, 20, 45}, {8, 14, 71}, {9, 19, 61}, {10, 16, 70}, {11, 33, 46}, {12, 67, 85}, {17, 22, 42},
    {18, 63, 72}, {23, 47, 78}, {24, 69, 82}, {25, 79, 86}, {26, 31, 39}, {27, 55, 68}, {28, 62, 65}, {29, 41, 49}, {32,
    36, 81}, {34, 59, 73}, {37, 54, 83}, {43, 51, 60}, {50, 52, 71}, {57, 58, 66}, {46, 55, 75}, {0, 18, 36}, {1, 60,
    74}, {2, 7, 65}, {3, 59, 83}, {4, 33, 38}, {5, 25, 52}, {6, 31, 56}, {8, 51, 66}, {9, 11, 14}, {10, 50, 68}, {12,
    13, 64}, {15, 30, 42}, {16, 19, 35}, {17, 79, 85}, {20, 47, 58}, {21, 39, 45}, {22, 32, 61}, {23, 29, 73}, {24, 41,
    63}, {26, 48, 84}, {27, 37, 72}, {28, 43, 80}, {34, 67, 69}, {40, 62, 75}, {44, 48, 70}, {49, 57, 86}, {47, 53, 82},
    {12, 54, 78}, {76, 77, 81}, {0, 1, 23}, {2, 5, 74}, {3, 55, 86}, {4, 43, 52}, {6, 49, 82}, {7, 9, 27}, {8, 54, 61},
    {10, 28, 66}, {11, 32, 39}, {13, 15, 19}, {14, 34, 72}, {16, 30, 38}, {17, 35, 56}, {18, 45, 75}, {20, 41, 83}, {21,
    33, 58}, {22, 25, 60}, {24, 59, 64}, {26, 63, 79}, {29, 36, 65}, {31, 44, 71}, {37, 50, 85}, {40, 76, 78}, {42, 55,
    67}, {46, 73, 81}, {39, 51, 77}, {53, 60, 70}, {45, 57, 68}};
const unsigned char kNmCount[87] = {
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
    7, 6, 6, 6, 6, 6, 7, 6, 6, 6, 6, 6, 6, 6, 6, 6, 7, 6, 6, 6, 6, 7, 6, 5, 6, 6, 6, 6, 6, 6, 5, 6, 6, 6, 6, 6, 6, 6, 6,
    6, 6, 5, 6, 6, 6, 5, 6, 6};
const unsigned char kNm[87][7] = {
    {0, 29, 59, 88, 117, 146, 0}, {1, 30, 60, 89, 118, 146, 0}, {2, 31, 61, 90, 119, 147, 0}, {3, 32, 62, 91, 120, 148,
    0}, {1, 33, 63, 92, 121, 149, 0}, {4, 32, 64, 93, 122, 147, 0}, {5, 33, 65, 94, 123, 150, 0}, {6, 34, 66, 95, 119,
    151, 0}, {7, 35, 67, 96, 124, 152, 0}, {8, 36, 68, 97, 125, 151, 0}, {9, 37, 69, 98, 126, 153, 0}, {10, 38, 70, 99,
    125, 154, 0}, {11, 39, 60, 100, 127, 144, 0}, {9, 32, 59, 94, 127, 155, 0}, {12, 40, 71, 96, 125, 156, 0}, {12, 41,
    72, 89, 128, 155, 0}, {13, 38, 73, 98, 129, 157, 0}, {14, 42, 74, 101, 130, 158, 0}, {15, 42, 70, 102, 117, 159, 0},
    {16, 43, 75, 97, 129, 155, 0}, {17, 44, 59, 95, 131, 160, 0}, {18, 45, 72, 82, 132, 161, 0}, {11, 37, 76, 101, 133,
    162, 0}, {18, 46, 77, 103, 134, 146, 0}, {0, 31, 76, 104, 135, 163, 0}, {19, 47, 72, 105, 122, 162, 0}, {20, 40, 78,
    106, 136, 164, 0}, {21, 41, 65, 107, 137, 151, 0}, {17, 41, 79, 108, 138, 153, 0}, {22, 48, 80, 109, 134, 165, 0},
    {15, 49, 81, 90, 128, 157, 0}, {2, 47, 62, 106, 123, 166, 0}, {5, 50, 66, 110, 133, 154, 0}, {23, 34, 76, 99, 121,
    161, 0}, {19, 44, 75, 111, 139, 156, 0}, {20, 35, 63, 91, 129, 158, 0}, {7, 51, 82, 110, 117, 165, 0}, {20, 52, 83,
    112, 137, 167, 0}, {24, 50, 78, 88, 121, 157, 0}, {21, 43, 74, 106, 132, 154, 171}, {8, 53, 83, 89, 140, 168, 0},
    {21, 53, 84, 109, 135, 160, 0}, {7, 36, 64, 101, 128, 169, 0}, {18, 38, 84, 113, 138, 149, 0}, {25, 54, 70, 92, 141,
    166, 0}, {26, 55, 64, 95, 132, 159, 173}, {27, 30, 85, 99, 116, 170, 0}, {27, 51, 69, 103, 131, 143, 0}, {23, 56,
    67, 94, 136, 141, 0}, {6, 29, 71, 109, 142, 150, 0}, {3, 50, 75, 114, 126, 167, 0}, {15, 44, 86, 113, 124, 171, 0},
    {14, 29, 85, 114, 122, 149, 0}, {22, 45, 63, 90, 143, 172, 0}, {22, 34, 74, 112, 144, 152, 0}, {13, 40, 86, 107,
    116, 148, 169}, {24, 39, 84, 93, 123, 158, 0}, {24, 57, 68, 115, 142, 173, 0}, {28, 42, 60, 115, 131, 161, 0}, {14,
    57, 87, 111, 120, 163, 0}, {3, 58, 71, 113, 118, 162, 172}, {26, 46, 85, 97, 133, 152, 0}, {4, 43, 77, 108, 140, 0,
    0}, {9, 45, 68, 102, 135, 164, 0}, {8, 49, 58, 92, 127, 163, 0}, {13, 56, 57, 108, 119, 165, 0}, {16, 54, 61, 115,
    124, 153, 0}, {2, 53, 69, 100, 139, 169, 0}, {0, 35, 81, 107, 126, 173, 0}, {4, 52, 80, 104, 139, 0, 0}, {28, 52,
    66, 98, 141, 172, 0}, {17, 48, 73, 96, 114, 166, 0}, {1, 56, 62, 102, 137, 156, 0}, {25, 37, 78, 111, 134, 170, 0},
    {10, 51, 65, 87, 118, 147, 0}, {19, 39, 67, 116, 140, 159, 0}, {10, 47, 80, 88, 145, 168, 0}, {28, 46, 79, 91, 145,
    171, 0}, {5, 31, 86, 103, 144, 168, 0}, {26, 33, 73, 105, 130, 164, 0}, {11, 55, 83, 87, 138, 0, 0}, {12, 55, 61,
    110, 145, 170, 0}, {25, 36, 79, 104, 143, 150, 0}, {16, 30, 81, 112, 120, 160, 0}, {27, 48, 58, 93, 136, 0, 0}, {6,
    54, 82, 100, 130, 167, 0}, {23, 49, 77, 105, 142, 148, 0}};
const char* const kGenerator[87] = {
    "23bba830e23b6b6f50982e", "1f8e55da218c5df3309052", "ca7b3217cd92bd59a5ae20", "56f78313537d0f4382964e",
    "6be396b5e2e819e373340c", "293548a138858328af4210", "cb6c6afcdc28bb3f7c6e86", "3f2a86f5c5bd225c961150",
    "849dd2d63673481860f62c", "56cdaec6e7ae14b43feeee", "04ef5cfa3766ba778f45a4", "c525ae4bd4f627320a3974",
    "41fd9520b2e4abeb2f989c", "7fb36c24085a34d8c1dbc4", "40fc3e44bb7d2bb2756e44", "d38ab0a1d2e52a8ec3bc76",
    "3d0f929ef3949bd84d4734", "45d3814f504064f80549ae", "f14dbf263825d0bd04b05e", "db714f8f64e8ac7af1a76e",
    "8d0274de71e7c1a8055eb0", "51f81573dd4049b082de14", "d8f937f31822e57c562370", "b6537f417e61d1a7085336",
    "ecbd7c73b9cd34c3720c8a", "3d188ea477f6fa41317a4e", "1ac4672b549cd6dba79bcc", "a377253773ea678367c3f6",
    "0dbd816fba1543f721dc72", "ca4186dd44c3121565cf5c", "29c29dba9c545e267762fe", "1616d78018d0b4745ca0f2",
    "fe37802941d66dde02b99c", "a9fa8e50bcb032c85e3304", "83f640f1a48a8ebc0443ea", "3776af54ccfbae916afde6",
    "a8fc906976c35669e79ce0", "f08a91fb2e1f78290619a8", "cc9da55fe046d0cb3a770c", "d36d662a69ae24b74dcbd8",
    "40907b01280f03c0323946", "d037db825175d851f3af00", "1bf1490607c54032660ede", "0af7723161ec223080be86",
    "eca9afa0f6b01d92305edc", "7a8dec79a51e8ac5388022", "9059dfa2bb20ef7ef73ad4", "6abb212d9739dfc02580f2",
    "f6ad4824b87c80ebfce466", "d747bfc5fd65ef70fbd9bc", "612f63acc025b6ab476f7c", "05209a0abb530b9e7e34b0",
    "45b7ab6242b77474d9f11a", "6c280d2a0523d9c4bc5946", "f1627701a2d692fd9449e6", "8d9071b7e7a6a2eed6965e",
    "bf4f56e073271f6ab4bf80", "c0fc3ec4fb7d2bb2756644", "57da6d13cb96a7689b2790", "a9fa2eefa6f8796a355772",
    "164cc861bdd803c547f2ac", "cc6de59755420925f90ed2", "a0c0033a52ab6299802fd2", "b274db8abd3c6f396ea356",
    "97d4169cb33e7435718d90", "81cfc6f18c35b1e1f17114", "481a2a0df8a23583f82d6c", "081c29a10d468ccdbcecb6",
    "2c4142bf42b01e71076acc", "a6573f3dc8b16c9d19f746", "c87af9a5d5206abca532a8", "012dee2198eba82b19a1da",
    "b1ca4ea2e3d173bad4379c", "b33ec97be83ce413f9acc8", "5b0f7742bca86b8012609a", "37d8e0af9258b9e8c5f9b2",
    "35ad3fb0faeb5f1b0c30dc", "6114e08483043fd3f38a8a", "cd921fdf59e882683763f6", "95e45ecd0135aca9d6e6ae",
    "2e547dd7a05f6597aac516", "14cd0f642fc0c5fe3a65ca", "3a0a1dfd7eee29c2e827e0", "c8b5dffc335095dcdcaf2a",
    "3dd01a59d86310743ec752", "8abdb889efbe39a510a118", "3f231f212055371cf3e2a2"};

const char kAlphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+";

const int kCostasOriginal[3][7] = {{4, 2, 5, 6, 1, 3, 0}, {4, 2, 5, 6, 1, 3, 0}, {4, 2, 5, 6, 1, 3, 0}};
const int kCostasModified[3][7] = {{0, 6, 2, 3, 5, 4, 1}, {1, 5, 0, 2, 3, 6, 4}, {2, 5, 0, 6, 4, 1, 3}};

// The generator as bits (row i: the information bits summed into parity bit i).
struct Generator {
    u8 g[kK][kK];
    Generator() {
        for (int r = 0; r < kK; ++r)
            for (int c = 0; c < kK; ++c) {
                const char h = kGenerator[r][c / 4];
                const int v = h >= 'a' ? h - 'a' + 10 : h - '0';
                g[r][c] = static_cast<u8>((v >> (3 - c % 4)) & 1);
            }
    }
};
const Generator& generator() {
    static const Generator g;
    return g;
}

bool finiteF(double v) { return v == v && v - v == 0; }

}  // namespace

const SubmodeInfo& submodeInfo(Submode m) {
    static const SubmodeInfo k[kSubmodes] = {
        {"Normal", 'A', 15, 0.5, 0.16, 6.25, 12800, 2048, false, -24},
        {"Fast", 'B', 10, 0.2, 0.10, 10, 10240, 1024, true, -22},
        {"Turbo", 'C', 6, 0.1, 0.05, 20, 10240, 512, true, -20},
        {"Slow", 'E', 30, 0.5, 0.32, 3.125, 12800, 4096, true, -28},
    };
    const int i = static_cast<int>(m);
    return k[i >= 0 && i < kSubmodes ? i : 0];
}

const int* costas(Submode m, int block) {
    const int b = block < 0 ? 0 : block > 2 ? 2 : block;
    return submodeInfo(m).modifiedCostas ? kCostasModified[b] : kCostasOriginal[b];
}

int alphabetWord(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'Z') return c - 'A' + 10;
    if (c >= 'a' && c <= 'z') return c - 'a' + 36;
    if (c == '-') return 62;
    if (c == '+') return 63;
    return -1;
}

char alphabetChar(int w) { return w >= 0 && w < 64 ? kAlphabet[w] : '?'; }

unsigned crc12(const u8 bytes[11]) {
    // boost::augmented_crc<12, 0xc06>: the message (its last 12 bits included, as zeros) shifted through
    unsigned r = 0;
    for (int i = 0; i < 88; ++i) {
        const unsigned bit = (bytes[i / 8] >> (7 - i % 8)) & 1u;
        const unsigned top = (r >> 11) & 1u;
        r = ((r << 1) | bit) & 0xFFFu;
        if (top) r ^= 0xC06u;
    }
    return r ^ 42u;
}

bool packInfo(const std::string& frame, int bits3, u8 bytes[11]) {
    if (frame.size() != static_cast<std::size_t>(kFrameChars)) return false;
    std::memset(bytes, 0, 11);
    for (int i = 0, j = 0; i < 12; i += 4, j += 3) {
        unsigned w = 0;
        for (int k = 0; k < 4; ++k) {
            const int v = alphabetWord(frame[static_cast<std::size_t>(i + k)]);
            if (v < 0) return false;
            w = (w << 6) | static_cast<unsigned>(v);
        }
        bytes[j] = static_cast<u8>(w >> 16);
        bytes[j + 1] = static_cast<u8>(w >> 8);
        bytes[j + 2] = static_cast<u8>(w);
    }
    bytes[9] = static_cast<u8>((bits3 & 7) << 5);
    const unsigned crc = crc12(bytes);
    bytes[9] = static_cast<u8>(bytes[9] | ((crc >> 7) & 0x1F));
    bytes[10] = static_cast<u8>((crc & 0x7F) << 1);
    return true;
}

bool unpackInfo(const u8 info[kK], std::string& frame, int& bits3) {
    u8 b[11];
    std::memset(b, 0, sizeof b);
    for (int i = 0; i < kK; ++i)
        if (info[i]) b[i / 8] = static_cast<u8>(b[i / 8] | (1 << (7 - i % 8)));
    const unsigned got = (static_cast<unsigned>(b[9] & 0x1F) << 7) | (static_cast<unsigned>(b[10]) >> 1);
    b[9] &= 0xE0;
    b[10] = 0;
    if (got != crc12(b)) return false;
    frame.clear();
    for (int i = 0; i < 12; ++i) {
        int w = 0;
        for (int k = 0; k < 6; ++k) w = (w << 1) | (info[i * 6 + k] ? 1 : 0);
        frame += kAlphabet[w];
    }
    bits3 = (b[9] >> 5) & 7;
    return true;
}

void ldpcEncode(const u8 info[kK], u8 cw[kN]) {
    const Generator& G = generator();
    for (int i = 0; i < kK; ++i) {
        int s = 0;
        for (int j = 0; j < kK; ++j) s ^= G.g[i][j] & info[j];
        cw[i] = static_cast<u8>(s);
        cw[kK + i] = info[i] ? 1 : 0;
    }
}

int ldpcCheck(const u8 cw[kN]) {
    int bad = 0;
    for (int i = 0; i < kK; ++i) {
        int s = 0;
        for (int j = 0; j < kNmCount[i]; ++j) s ^= cw[kNm[i][j]] & 1;
        bad += s;
    }
    return bad;
}

bool bpDecode(const float llr[kN], int iters, u8 cw[kN]) {
    // messages: tov[bit][3] (checks to bits), toc[check][7] (bits to checks)
    static const int M = kK;
    float tov[kN][3], toc[M][7], th[M][7], zn[kN];
    std::memset(tov, 0, sizeof tov);
    for (int i = 0; i < M; ++i)
        for (int j = 0; j < kNmCount[i]; ++j) toc[i][j] = llr[kNm[i][j]];
    int nclast = 0, ncnt = 0;
    for (int it = 0; it <= iters; ++it) {
        for (int i = 0; i < kN; ++i) {
            zn[i] = llr[i] + tov[i][0] + tov[i][1] + tov[i][2];
            cw[i] = zn[i] > 0 ? 1 : 0;
        }
        const int ncheck = ldpcCheck(cw);
        if (ncheck == 0) return true;
        if (it > 0) {   // (JS8Call's early stop)
            const int nd = ncheck - nclast;
            ncnt = nd < 0 ? 0 : ncnt + 1;
            if (ncnt >= 5 && it >= 10 && ncheck > 15) return false;
        }
        nclast = ncheck;
        for (int i = 0; i < M; ++i)
            for (int j = 0; j < kNmCount[i]; ++j) {
                const int b = kNm[i][j];
                float v = zn[b];
                for (int k = 0; k < 3; ++k)
                    if (kMn[b][k] == i) v -= tov[b][k];
                toc[i][j] = v;
                th[i][j] = std::tanh(-v / 2);
            }
        for (int b = 0; b < kN; ++b)
            for (int k = 0; k < 3; ++k) {
                const int c = kMn[b][k];
                float t = 1;
                for (int j = 0; j < kNmCount[c]; ++j)
                    if (kNm[c][j] != b) t *= th[c][j];
                // (atanh(+-1) is infinite: kept just inside)
                if (t > 0.9999999f) t = 0.9999999f;
                if (t < -0.9999999f) t = -0.9999999f;
                tov[b][k] = 2 * std::atanh(-t);
            }
    }
    return false;
}

bool osdDecode(const float llr[kN], int maxHard, u8 cw[kN], int& hardOut) {
    typedef std::bitset<kN> Row;
    const Generator& G = generator();
    // columns by reliability, most reliable first
    int perm[kN];
    for (int i = 0; i < kN; ++i) perm[i] = i;
    std::sort(perm, perm + kN, [llr](int a, int b) { return std::fabs(llr[a]) > std::fabs(llr[b]); });
    std::vector<Row> M(static_cast<std::size_t>(kK));
    for (int j = 0; j < kK; ++j)
        for (int p = 0; p < kN; ++p) {
            const int c = perm[p];
            const bool v = c < kK ? G.g[c][j] != 0 : c - kK == j;
            if (v) M[static_cast<std::size_t>(j)].set(static_cast<std::size_t>(p));
        }
    int pivot[kK], rank = 0;
    for (int p = 0; p < kN && rank < kK; ++p) {
        int r = rank;
        while (r < kK && !M[static_cast<std::size_t>(r)].test(static_cast<std::size_t>(p))) ++r;
        if (r == kK) continue;
        std::swap(M[static_cast<std::size_t>(r)], M[static_cast<std::size_t>(rank)]);
        for (int q = 0; q < kK; ++q)
            if (q != rank && M[static_cast<std::size_t>(q)].test(static_cast<std::size_t>(p))) M[static_cast<std::size_t>(q)] ^= M[static_cast<std::size_t>(rank)];
        pivot[rank++] = p;
    }
    if (rank < kK) return false;
    Row hard, base;
    float w[kN];
    for (int p = 0; p < kN; ++p) {
        if (llr[perm[p]] > 0) hard.set(static_cast<std::size_t>(p));
        w[p] = std::fabs(llr[perm[p]]);
    }
    for (int k = 0; k < kK; ++k)
        if (hard.test(static_cast<std::size_t>(pivot[k]))) base ^= M[static_cast<std::size_t>(k)];
    double bestD = 1e30;
    bool found = false;
    u8 best[kN];
    int bestHard = 0;
    u8 trial[kN];
    std::string frame;
    int bits3 = 0;
    auto consider = [&](const Row& c) {
        const Row diff = c ^ hard;
        const int nh = static_cast<int>(diff.count());
        if (nh > maxHard) return;
        double d = 0;
        for (int p = 0; p < kN; ++p)
            if (diff.test(static_cast<std::size_t>(p))) d += w[p];
        if (d >= bestD) return;
        for (int p = 0; p < kN; ++p) trial[perm[p]] = c.test(static_cast<std::size_t>(p)) ? 1 : 0;
        if (!unpackInfo(trial + kK, frame, bits3)) return;
        bestD = d;
        bestHard = nh;
        std::memcpy(best, trial, sizeof best);
        found = true;
    };
    consider(base);
    for (int k = 0; k < kK; ++k) consider(base ^ M[static_cast<std::size_t>(k)]);
    for (int a = kK - 16; a < kK; ++a)
        for (int b = a + 1; b < kK; ++b) consider(base ^ M[static_cast<std::size_t>(a)] ^ M[static_cast<std::size_t>(b)]);
    if (!found) return false;
    std::memcpy(cw, best, kN);
    hardOut = bestHard;
    return true;
}

bool encodeTones(const std::string& frame, int bits3, Submode m, u8 tones[kSymbols]) {
    u8 bytes[11];
    if (!packInfo(frame, bits3, bytes)) return false;
    u8 info[kK], cw[kN];
    for (int i = 0; i < kK; ++i) info[i] = static_cast<u8>((bytes[i / 8] >> (7 - i % 8)) & 1);
    ldpcEncode(info, cw);
    for (int g = 0; g < 3; ++g) {
        const int* c = costas(m, g);
        for (int k = 0; k < 7; ++k) tones[36 * g + k] = static_cast<u8>(c[k]);
    }
    for (int q = 0; q < 29; ++q) {
        tones[7 + q] = static_cast<u8>(cw[3 * q] << 2 | cw[3 * q + 1] << 1 | cw[3 * q + 2]);
        tones[43 + q] = static_cast<u8>(cw[kK + 3 * q] << 2 | cw[kK + 3 * q + 1] << 1 | cw[kK + 3 * q + 2]);
    }
    return true;
}

bool synthesize(const std::string& frame, int bits3, Submode m, double f0, double rate, double a, std::vector<float>& out) {
    u8 t[kSymbols];
    if (!encodeTones(frame, bits3, m, t)) return false;
    const SubmodeInfo& I = submodeInfo(m);
    ftx::synthesize(t, kSymbols, I.symbolSeconds, I.toneSpacing, 0, f0, rate, a, out);
    return true;
}

// ---------------------------------------------------------------- the engine
Engine::Engine() : fftSize_(0) {}

void Engine::spectrogram(int nfft, int hop, int b0, int nb, int frames) {
    if (fftSize_ != nfft) {
        fftSize_ = nfft;
        fft_.resize(nfft);
        win_.resize(static_cast<std::size_t>(nfft));
        buf_.resize(static_cast<std::size_t>(nfft));
        for (int i = 0; i < nfft; ++i) win_[static_cast<std::size_t>(i)] = static_cast<float>(0.5 - 0.5 * std::cos(2 * kPi * i / nfft));
    }
    pw_.resize(static_cast<std::size_t>(frames) * static_cast<std::size_t>(nb));
    for (int j = 0; j < frames; ++j) {
        const std::size_t o = static_cast<std::size_t>(j) * static_cast<std::size_t>(hop);
        for (int i = 0; i < nfft; ++i)
            buf_[static_cast<std::size_t>(i)] = std::complex<float>(y_[o + static_cast<std::size_t>(i)] * win_[static_cast<std::size_t>(i)], 0.f);
        fft_.forward(&buf_[0]);
        float* P = &pw_[static_cast<std::size_t>(j) * static_cast<std::size_t>(nb)];
        for (int k = 0; k < nb; ++k) P[k] = std::norm(buf_[static_cast<std::size_t>(b0 + k)]);
    }
}

void Engine::wholeSpectrum() {
    std::size_t nb = 1;
    while (nb < y_.size()) nb <<= 1;
    if (bigFft_.size() != static_cast<int>(nb)) bigFft_.resize(static_cast<int>(nb));
    spec_.assign(nb, std::complex<float>(0, 0));
    for (std::size_t i = 0; i < y_.size(); ++i) spec_[i] = std::complex<float>(y_[i], 0);
    bigFft_.forward(&spec_[0]);
}

void Engine::downsample(const SubmodeInfo& I, double f0, double& off) {
    const int NB = static_cast<int>(spec_.size());
    const int D = I.symbolSamples / 32;          // 32 samples a symbol
    const int Nd = NB / D;
    const double df = I.sampleRate / NB, sp = I.toneSpacing;
    const int kc = static_cast<int>(std::floor((f0 + 3.5 * sp) / df + 0.5));   // the signal's middle
    if (smallFft_.size() != Nd) smallFft_.resize(Nd);
    z_.assign(static_cast<std::size_t>(Nd), std::complex<float>(0, 0));
    // flat over the 8 tones and a tone either side, a raised cosine down to nothing over two more
    const double flat = 5.0 * sp, edge = 7.0 * sp;
    const int kw = static_cast<int>(std::ceil(edge / df));
    for (int d = -kw; d <= kw; ++d) {
        const int k = kc + d;
        if (k <= 0 || k >= NB / 2) continue;
        const double a = std::fabs(d * df);
        double w = 1;
        if (a > edge) continue;
        if (a > flat) w = 0.5 + 0.5 * std::cos(kPi * (a - flat) / (edge - flat));
        // (inverse transform by the conjugate trick: conj, forward, conj)
        z_[static_cast<std::size_t>((d + Nd) % Nd)] = std::conj(spec_[static_cast<std::size_t>(k)]) * static_cast<float>(w);
    }
    smallFft_.forward(&z_[0]);
    const float k = 1.0f / Nd;
    for (std::size_t i = 0; i < z_.size(); ++i) z_[i] = std::conj(z_[i]) * k;
    off = f0 - kc * df;
}

double Engine::syncPower(const SubmodeInfo& I, const int* cs[3], int i0, double f) const {
    const int n = static_cast<int>(z_.size());
    const double fd = I.sampleRate / (I.symbolSamples / 32);
    double total = 0;
    for (int g = 0; g < 3; ++g)
        for (int k = 0; k < 7; ++k) {
            const int o = i0 + 32 * (36 * g + k);
            if (o < 0 || o + 32 > n) continue;
            const double w = -2 * kPi * (f + cs[g][k] * I.toneSpacing) / fd;
            const double ar = std::cos(w), ai = std::sin(w);
            double pr = 1, pi = 0, cr = 0, ci = 0;
            for (int i = 0; i < 32; ++i) {
                const std::complex<float>& v = z_[static_cast<std::size_t>(o + i)];
                cr += v.real() * pr - v.imag() * pi;
                ci += v.real() * pi + v.imag() * pr;
                const double nr = pr * ar - pi * ai;
                pi = pr * ai + pi * ar;
                pr = nr;
            }
            total += cr * cr + ci * ci;
        }
    return total;
}

void Engine::tonePowers(const SubmodeInfo& I, int i0, double f, std::vector<float>& pw) const {
    const int n = static_cast<int>(z_.size());
    const double fd = I.sampleRate / (I.symbolSamples / 32);
    pw.assign(static_cast<std::size_t>(kSymbols * 8), 0.f);
    double rr[8], ri[8];
    for (int t = 0; t < 8; ++t) {
        const double w = -2 * kPi * (f + t * I.toneSpacing) / fd;
        rr[t] = std::cos(w);
        ri[t] = std::sin(w);
    }
    for (int s = 0; s < kSymbols; ++s) {
        const int o = i0 + 32 * s;
        if (o < 0 || o + 32 > n) continue;
        for (int t = 0; t < 8; ++t) {
            double pr = 1, pi = 0, cr = 0, ci = 0;
            for (int i = 0; i < 32; ++i) {
                const std::complex<float>& v = z_[static_cast<std::size_t>(o + i)];
                cr += v.real() * pr - v.imag() * pi;
                ci += v.real() * pi + v.imag() * pr;
                const double nr = pr * rr[t] - pi * ri[t];
                pi = pr * ri[t] + pi * rr[t];
                pr = nr;
            }
            pw[static_cast<std::size_t>(s * 8 + t)] = static_cast<float>(cr * cr + ci * ci);
        }
    }
}

namespace {
// ln I0(x), x >= 0 (Abramowitz & Stegun 9.8.1 / 9.8.2)
double logI0(double x) {
    if (x < 3.75) {
        const double t = (x / 3.75) * (x / 3.75);
        return std::log(1 + t * (3.5156229 + t * (3.0899424 + t * (1.2067492 + t * (0.2659732 + t * (0.0360768 + t * 0.0045813))))));
    }
    const double t = 3.75 / x;
    return x - 0.5 * std::log(x) +
           std::log(0.39894228 + t * (0.01328592 + t * (0.00225319 + t * (-0.00157565 + t * (0.00916281 + t * (-0.02057706 +
                    t * (0.02635537 + t * (-0.01647633 + t * 0.00392377))))))));
}
double logSumExp(const double* v, int n) {
    double m = v[0];
    for (int i = 1; i < n; ++i) m = std::max(m, v[i]);
    double s = 0;
    for (int i = 0; i < n; ++i) s += std::exp(v[i] - m);
    return m + std::log(s);
}
}  // namespace

// Takes a decoded signal out of y_: each symbol's tone fitted (amplitude and phase) and removed.
void Engine::subtract(const SubmodeInfo& I, const u8* tones, double s0, double f) {
    const int sps = I.symbolSamples;
    const long len = static_cast<long>(y_.size());
    for (int s = 0; s < kSymbols; ++s) {
        const long o = static_cast<long>(std::floor(s0 + 0.5)) + static_cast<long>(s) * sps;
        if (o < 0 || o + sps > len) continue;
        const double w = 2 * kPi * (f + tones[s] * I.toneSpacing) / I.sampleRate;
        double cr = 0, ci = 0;
        for (int i = 0; i < sps; ++i) {
            const double v = y_[static_cast<std::size_t>(o + i)];
            cr += v * std::cos(w * i);
            ci -= v * std::sin(w * i);
        }
        const double k = 2.0 / sps;
        for (int i = 0; i < sps; ++i)
            y_[static_cast<std::size_t>(o + i)] -= static_cast<float>(k * (cr * std::cos(w * i) - ci * std::sin(w * i)));
    }
}

void Engine::decode(Submode m, const float* x, std::size_t n, const DecodeOptions& opt, std::vector<Decode>& out) {
    out.clear();
    if (!x || n == 0) return;
    y_.assign(x, x + n);
    for (std::size_t i = 0; i < n; ++i)
        if (!finiteF(y_[i])) y_[i] = 0;
    std::vector<std::vector<u8> > tones;
    const int passes = std::max(1, std::min(3, opt.passes));
    for (int p = 0; p < passes; ++p) {
        const std::size_t before = out.size();
        pass(m, opt, out, tones);
        if (out.size() == before) break;
        const SubmodeInfo& I = submodeInfo(m);
        for (std::size_t i = before; i < out.size(); ++i) subtract(I, &tones[i][0], out[i].start, out[i].freq);
    }
}

void Engine::pass(Submode m, const DecodeOptions& opt, std::vector<Decode>& out, std::vector<std::vector<u8> >& toneSets) {
    const SubmodeInfo& I = submodeInfo(m);
    const int sps = I.symbolSamples, nfft = 2 * sps, hop = sps / 4;
    const double fs = I.sampleRate, binHz = fs / nfft;
    const long n = static_cast<long>(y_.size());
    const int frames = n >= nfft ? static_cast<int>((n - nfft) / hop + 1) : 0;
    const int span = 4 * 78;   // frames from the first symbol to the last
    if (frames <= span) return;
    const int b0 = std::max(1, static_cast<int>(std::floor(std::max(0.0, opt.fLo) / binHz)));
    const int b1 = std::min(nfft / 2 - 1, static_cast<int>(std::ceil(opt.fHi / binHz)) + 16);
    const int nb = b1 - b0 + 1;
    if (nb <= 16) return;
    spectrogram(nfft, hop, b0, nb, frames);
    wholeSpectrum();
    const int* cs[3] = {costas(m, 0), costas(m, 1), costas(m, 2)};
    // ---- the search: the best time for every start bin
    std::vector<Cand> cands;
    for (int i = 0; i + 14 < nb; ++i) {
        if ((b0 + i) * binHz > opt.fHi) break;
        float best = 0;
        int bestJ = 0;
        for (int j = 0; j + span < frames; ++j) {
            float t = 0, t0 = 0;
            for (int g = 0; g < 3; ++g)
                for (int k = 0; k < 7; ++k) {
                    const float* P = &pw_[static_cast<std::size_t>(j + 4 * (36 * g + k)) * static_cast<std::size_t>(nb) + static_cast<std::size_t>(i)];
                    t += P[2 * cs[g][k]];
                    for (int q = 0; q < 7; ++q) t0 += P[2 * q];
                }
            const float other = (t0 - t) / 6;
            const float sc = other > 0 ? t / other : 0;
            if (sc > best) { best = sc; bestJ = j; }
        }
        if (best >= opt.minSync) {
            Cand c;
            c.score = best;
            c.frame = bestJ;
            c.bin = i;
            cands.push_back(c);
        }
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
    // the strongest, one per signal: none within a tone and a symbol of a stronger one
    std::vector<Cand> kept;
    for (std::size_t c = 0; c < cands.size() && static_cast<int>(kept.size()) < opt.maxCandidates; ++c) {
        bool near = false;
        for (std::size_t k = 0; k < kept.size() && !near; ++k)
            near = std::abs(kept[k].bin - cands[c].bin) <= 1 && std::abs(kept[k].frame - cands[c].frame) <= 4;
        if (!near) kept.push_back(cands[c]);
    }
    std::set<std::string> seen;
    for (std::size_t i = 0; i < out.size(); ++i) seen.insert(out[i].frame + static_cast<char>('0' + out[i].bits3));
    std::vector<float> amp;
    for (std::size_t c = 0; c < kept.size(); ++c) {
        // ---- the band mixed down; lined up on the Costas blocks (a grid, then halving steps)
        const double fc = (b0 + kept[c].bin) * binHz;
        double off = 0;
        downsample(I, fc, off);
        const int D = sps / 32;
        const int ic = static_cast<int>(std::floor((kept[c].frame * static_cast<double>(hop) + sps / 2.0) / D + 0.5));
        int bi = ic;
        double bf = off, bp = -1;
        for (int a = -12; a <= 12; ++a)
            for (int b = -4; b <= 4; ++b) {
                const double f = off + b * (binHz / 4);
                const double v = syncPower(I, cs, ic + a, f);
                if (v > bp) { bp = v; bi = ic + a; bf = f; }
            }
        for (double st = binHz / 8; st > binHz / 80; st /= 2)
            for (int sg = -1; sg <= 1; sg += 2) {
                const double v = syncPower(I, cs, bi, bf + sg * st);
                if (v > bp) { bp = v; bf += sg * st; }
            }
        for (int sg = -1; sg <= 1; sg += 2) {
            const double v = syncPower(I, cs, bi + sg, bf);
            if (v > bp) { bp = v; bi += sg; }
        }
        const double freq = fc + (bf - off);
        const double bs = static_cast<double>(bi) * D;
        if (freq < opt.fLo - binHz || freq > opt.fHi + binHz) continue;
        // ---- tones, likelihoods, the code
        tonePowers(I, bi, bf, amp);
        // the noise in one tone's bin (the median of the 7 tones not sent in the sync symbols, over ln 2) and the
        // signal (the sync tones above it): the true noncoherent likelihoods need both
        double noise = 1e-30, sigE = 0;
        {
            std::vector<float> o;
            o.reserve(21 * 7);
            double sum = 0;
            for (int g = 0; g < 3; ++g)
                for (int k = 0; k < 7; ++k) {
                    const int s = 36 * g + k;
                    for (int t = 0; t < 8; ++t) {
                        const float v = amp[static_cast<std::size_t>(s * 8 + t)];
                        if (t == cs[g][k]) sum += v;
                        else o.push_back(v);
                    }
                }
            std::nth_element(o.begin(), o.begin() + static_cast<long>(o.size() / 2), o.end());
            noise = std::max(1e-30, static_cast<double>(o[o.size() / 2]) / std::log(2.0));
            sigE = std::max(0.25 * noise, sum / 21 - noise);   // (never under -6 dB a symbol: weak ones still try)
        }
        float llr[3][kN];
        for (int q = 0; q < 58; ++q) {
            const int s = q < 29 ? 7 + q : 43 + (q - 29);
            const float* P = &amp[static_cast<std::size_t>(s * 8)];
            double li[8];
            float a[8];
            for (int t = 0; t < 8; ++t) {
                a[t] = std::sqrt(P[t]);
                li[t] = logI0(2 * std::sqrt(sigE * P[t]) / noise);   // noncoherent FSK: p(r | tone t) ~ I0(2 sqrt(Es P) / N)
            }
            for (int bit = 0; bit < 3; ++bit) {
                const int mask = 4 >> bit;
                double v1[4], v0[4];
                int n1 = 0, n0 = 0;
                float a1 = -1e30f, a0 = -1e30f;
                for (int t = 0; t < 8; ++t) {
                    if (t & mask) { v1[n1++] = li[t]; a1 = std::max(a1, a[t]); }
                    else { v0[n0++] = li[t]; a0 = std::max(a0, a[t]); }
                }
                const double l = logSumExp(v1, n1) - logSumExp(v0, n0);
                llr[0][3 * q + bit] = static_cast<float>(std::max(-40.0, std::min(40.0, l)));
                llr[1][3 * q + bit] = a1 - a0;
                llr[2][3 * q + bit] = static_cast<float>(std::max(-40.0, std::min(40.0, 0.7 * l)));
            }
        }
        u8 cw[kN];
        bool ok = false;
        for (int v = 0; v < 3 && !ok; ++v) {
            float l[kN];
            if (v == 1) {   // (the plain amplitude metric, scaled as JS8Call: 2.83 / its spread)
                double su = 0, su2 = 0;
                for (int i = 0; i < kN; ++i) { su += llr[v][i]; su2 += static_cast<double>(llr[v][i]) * llr[v][i]; }
                const double var = (su2 - su * su / kN) / kN;
                const double k = 2.83 / std::sqrt(var > 0 ? var : 1);
                for (int i = 0; i < kN; ++i) l[i] = static_cast<float>(llr[v][i] * k);
            } else {
                for (int i = 0; i < kN; ++i) l[i] = llr[v][i];
            }
            ok = bpDecode(l, opt.iters, cw);
            if (ok) {
                int e = 0;
                for (int i = 0; i < kN; ++i) e += (l[i] > 0) != (cw[i] != 0);
                kept[c].score = static_cast<float>(e);   // (kept: the errors corrected)
            }
        }
        if (!ok) continue;
        Decode d;
        if (!unpackInfo(cw + kK, d.frame, d.bits3)) continue;
        const std::string key = d.frame + static_cast<char>('0' + d.bits3);
        if (!seen.insert(key).second) continue;
        d.start = bs;
        d.freq = freq;
        d.errors = static_cast<int>(kept[c].score);
        d.sync = bp;
        // ---- SNR: the decoded tone over the others (each a bin one tone wide), in 2500 Hz
        std::vector<u8> tn(kSymbols);
        encodeTones(d.frame, d.bits3, m, &tn[0]);
        std::vector<float> others;
        others.reserve(kSymbols * 7);
        double sig = 0;
        for (int s = 0; s < kSymbols; ++s)
            for (int t = 0; t < 8; ++t) {
                const float v = amp[static_cast<std::size_t>(s * 8 + t)];
                if (t == tn[static_cast<std::size_t>(s)]) sig += v;
                else others.push_back(v);
            }
        std::nth_element(others.begin(), others.begin() + static_cast<long>(others.size() / 2), others.end());
        // (the median of an exponential distribution is ln 2 of its mean)
        const double nz = std::max(1e-30, static_cast<double>(others[others.size() / 2]) / std::log(2.0));
        const double s = std::max(1e-30, sig / kSymbols - nz);
        d.snr = static_cast<int>(std::floor(10 * std::log10(s / nz) - 10 * std::log10(2500 / I.toneSpacing) + 0.5));
        d.snr = std::max(-30, std::min(40, d.snr));
        out.push_back(d);
        toneSets.push_back(tn);
    }
}

}  // namespace js8
}  // namespace dec
