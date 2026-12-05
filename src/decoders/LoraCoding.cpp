// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LoraCoding.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  LoRa's bit-level coding, both ways (LoraInternal.h): whitening, payload
//  CRC, explicit header, Hamming codes, diagonal interleaver, Gray mapping.
//  The conventions follow the published reverse engineering of the Semtech
//  modem as implemented in gr-lora_sdr (EPFL, Tapparel et al.): the bits of
//  a nibble enter the codeword d0 first; codeword k's bit i goes to symbol
//  i, bit position (i - k - 1) mod sfApp (MSB first); the chirp id is the
//  inverse Gray code of the value, plus one; header and low-data-rate blocks
//  carry sf-2 bits and a parity bit, so their ids are multiples of 4 (+1).
// ============================================================================
#include "LoraInternal.h"

namespace dec {
namespace lora {

bool ldroFor(int sf, double bandwidth) { return bandwidth > 0 && (double)(1 << sf) / bandwidth > 0.016; }

u8 whitening(int i) {
    static u8 seq[256];
    static bool init = false;
    if (!init) {
        unsigned s = 0xFF;
        for (int k = 0; k < 256; ++k) {
            seq[k] = static_cast<u8>(s);
            const unsigned b = ((s >> 7) ^ (s >> 5) ^ (s >> 4) ^ (s >> 3)) & 1;
            s = ((s << 1) | b) & 0xFF;
        }
        init = true;
    }
    return seq[i & 255];
}

unsigned payloadCrc(const u8* p, std::size_t n) {
    unsigned crc = 0;
    for (std::size_t i = 0; i + 2 < n; ++i) {
        unsigned b = p[i];
        for (int k = 0; k < 8; ++k) {
            if (((crc & 0x8000) >> 8) ^ (b & 0x80))
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF;
            else
                crc = (crc << 1) & 0xFFFF;
            b <<= 1;
        }
    }
    if (n >= 2)
        crc ^= p[n - 1] ^ (static_cast<unsigned>(p[n - 2]) << 8);
    else if (n == 1)
        crc ^= p[0];
    return crc & 0xFFFF;
}

static void headerCheck(const u8* h, u8& c4, u8& c3210) {
    const unsigned a = h[0], b = h[1], c = h[2];
#define B(x, k) (((x) >> (k)) & 1u)
    const unsigned x4 = B(a, 3) ^ B(a, 2) ^ B(a, 1) ^ B(a, 0);
    const unsigned x3 = B(a, 3) ^ B(b, 3) ^ B(b, 2) ^ B(b, 1) ^ B(c, 0);
    const unsigned x2 = B(a, 2) ^ B(b, 3) ^ B(b, 0) ^ B(c, 3) ^ B(c, 1);
    const unsigned x1 = B(a, 1) ^ B(b, 2) ^ B(b, 0) ^ B(c, 2) ^ B(c, 1) ^ B(c, 0);
    const unsigned x0 = B(a, 0) ^ B(b, 1) ^ B(c, 3) ^ B(c, 2) ^ B(c, 1) ^ B(c, 0);
#undef B
    c4 = static_cast<u8>(x4);
    c3210 = static_cast<u8>(x3 << 3 | x2 << 2 | x1 << 1 | x0);
}

void headerNibbles(int len, int cr, bool crc, u8 out[5]) {
    out[0] = static_cast<u8>((len >> 4) & 15);
    out[1] = static_cast<u8>(len & 15);
    out[2] = static_cast<u8>(((cr & 7) << 1) | (crc ? 1 : 0));
    headerCheck(out, out[3], out[4]);
}

bool parseHeader(const u8 nib[5], int& len, int& cr, bool& crc) {
    u8 c4, c;
    headerCheck(nib, c4, c);
    if ((nib[3] & 1) != c4 || (nib[4] & 15) != c) return false;
    len = (nib[0] & 15) << 4 | (nib[1] & 15);
    cr = (nib[2] >> 1) & 7;
    crc = (nib[2] & 1) != 0;
    return cr >= 1 && cr <= 4;
}

unsigned hammingEncode(unsigned n, int cr) {
    const unsigned b0 = n & 1, b1 = (n >> 1) & 1, b2 = (n >> 2) & 1, b3 = (n >> 3) & 1;
    if (cr <= 1) return b0 << 4 | b1 << 3 | b2 << 2 | b3 << 1 | (b0 ^ b1 ^ b2 ^ b3);
    const unsigned p0 = b0 ^ b1 ^ b2, p1 = b1 ^ b2 ^ b3, p2 = b0 ^ b1 ^ b3, p3 = b0 ^ b2 ^ b3;
    const unsigned full = b0 << 7 | b1 << 6 | b2 << 5 | b3 << 4 | p0 << 3 | p1 << 2 | p2 << 1 | p3;
    return full >> (4 - (cr > 4 ? 4 : cr));
}

static int popcount(unsigned x) {
    int c = 0;
    for (; x; x &= x - 1) ++c;
    return c;
}

unsigned hammingDecode(unsigned cw, int cr, bool& bad) {
    if (cr < 1) cr = 1;
    if (cr > 4) cr = 4;
    const int len = 4 + cr;
    cw &= (1u << len) - 1;
    const unsigned raw = ((cw >> (len - 1)) & 1) | ((cw >> (len - 2)) & 1) << 1 | ((cw >> (len - 3)) & 1) << 2 |
                         ((cw >> (len - 4)) & 1) << 3;
    if (cr <= 2) {
        if (hammingEncode(raw, cr) != cw) bad = true;
        return raw;
    }
    int best = 99;
    unsigned out = raw;
    for (unsigned n = 0; n < 16; ++n) {
        const int d = popcount(hammingEncode(n, cr) ^ cw);
        if (d < best) {
            best = d;
            out = n;
        }
    }
    if (best > 1) {
        bad = true;
        return raw;
    }
    return out;
}

unsigned grayInverse(unsigned x) {
    unsigned r = x;
    for (int s = 1; s < 16; ++s) r ^= x >> s;
    return r;
}

unsigned valueToChirp(unsigned v, int sf, bool reduced) {
    const unsigned n = 1u << sf;
    unsigned s = v;
    if (reduced) {
        s &= (n >> 2) - 1;
        s = (s << 2) | (static_cast<unsigned>(popcount(s) & 1) << 1);
    }
    return (grayInverse(s & (n - 1)) + 1) & (n - 1);
}

unsigned chirpToValue(unsigned bin, int sf, bool reduced) {
    const unsigned n = 1u << sf;
    const unsigned r = (bin + n - 1) & (n - 1);
    if (reduced) return gray(((r + 2) >> 2) & ((n >> 2) - 1));
    return gray(r);
}

static int modp(int a, int m) {
    const int r = a % m;
    return r < 0 ? r + m : r;
}

void interleave(const unsigned* cw, int sfApp, int cwLen, unsigned* vals) {
    for (int i = 0; i < cwLen; ++i) {
        unsigned v = 0;
        for (int j = 0; j < sfApp; ++j) {
            const unsigned bit = (cw[modp(i - j - 1, sfApp)] >> (cwLen - 1 - i)) & 1;
            v |= bit << (sfApp - 1 - j);
        }
        vals[i] = v;
    }
}

void deinterleave(const unsigned* vals, int sfApp, int cwLen, unsigned* cw) {
    for (int k = 0; k < sfApp; ++k) {
        unsigned c = 0;
        for (int i = 0; i < cwLen; ++i) {
            const int j = modp(i - k - 1, sfApp);
            c |= ((vals[i] >> (sfApp - 1 - j)) & 1) << (cwLen - 1 - i);
        }
        cw[k] = c;
    }
}

int payloadSymbols(int len, int sf, int cr, bool crc, bool ldro) {
    const int nib = 2 * len + (crc ? 4 : 0) - (sf - 7);
    if (nib <= 0) return 0;
    const int sfApp = ldro ? sf - 2 : sf;
    return (nib + sfApp - 1) / sfApp * (4 + cr);
}

std::vector<int> encodeSymbols(const std::vector<u8>& payload, int sf, int cr, bool crc, bool ldro) {
    std::vector<int> out;
    if (sf < 7 || sf > 12 || cr < 1 || cr > 4 || payload.size() > 255) return out;
    std::vector<u8> nib;
    u8 h[5];
    headerNibbles(static_cast<int>(payload.size()), cr, crc, h);
    nib.insert(nib.end(), h, h + 5);
    for (std::size_t i = 0; i < payload.size(); ++i) {
        const u8 b = static_cast<u8>(payload[i] ^ whitening(static_cast<int>(i)));
        nib.push_back(b & 15);
        nib.push_back(b >> 4);
    }
    if (crc) {
        const unsigned c = payloadCrc(payload.empty() ? 0 : &payload[0], payload.size());
        nib.push_back(c & 15);
        nib.push_back((c >> 4) & 15);
        nib.push_back((c >> 8) & 15);
        nib.push_back((c >> 12) & 15);
    }
    std::size_t at = 0;
    bool first = true;
    unsigned cw[12], vals[8];
    while (first || at < nib.size()) {
        const bool reduced = first || ldro;
        const int sfApp = reduced ? sf - 2 : sf;
        const int crb = first ? 4 : cr;
        for (int k = 0; k < sfApp; ++k) {
            const unsigned n = at < nib.size() ? nib[at] : 0;
            ++at;
            cw[k] = hammingEncode(n, crb);
        }
        interleave(cw, sfApp, 4 + crb, vals);
        for (int i = 0; i < 4 + crb; ++i) out.push_back(static_cast<int>(valueToChirp(vals[i], sf, reduced)));
        first = false;
    }
    return out;
}

}  // namespace lora
}  // namespace dec
