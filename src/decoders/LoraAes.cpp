// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LoraAes.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  AES-128 / AES-256 block encryption (FIPS-197; written from the standard,
//  byte oriented, no tables beyond the S-box), CTR mode with a big-endian
//  counter in the last bytes of the block (as Meshtastic's CryptoEngine sets
//  up rweather's CTR<AES128>: setIV(nonce, 16), setCounterSize(4)), and
//  base64 for channel keys.  Only decryption of received packets (and the
//  tests' encryption) uses it: no constant-time claims are made.
// ============================================================================
#include "LoraInternal.h"

#include <cstring>

namespace dec {
namespace lora {

namespace {

const u8 kSbox[256] = {
    0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5, 0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76, 0xca, 0x82, 0xc9,
    0x7d, 0xfa, 0x59, 0x47, 0xf0, 0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0, 0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f,
    0xf7, 0xcc, 0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15, 0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a, 0x07,
    0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75, 0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0, 0x52, 0x3b, 0xd6, 0xb3,
    0x29, 0xe3, 0x2f, 0x84, 0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b, 0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58,
    0xcf, 0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85, 0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8, 0x51, 0xa3,
    0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5, 0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2, 0xcd, 0x0c, 0x13, 0xec, 0x5f,
    0x97, 0x44, 0x17, 0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73, 0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88,
    0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb, 0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c, 0xc2, 0xd3, 0xac,
    0x62, 0x91, 0x95, 0xe4, 0x79, 0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9, 0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a,
    0xae, 0x08, 0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6, 0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a, 0x70,
    0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e, 0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e, 0xe1, 0xf8, 0x98, 0x11,
    0x69, 0xd9, 0x8e, 0x94, 0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf, 0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42,
    0x68, 0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16};

inline u8 xtime(u8 x) { return static_cast<u8>((x << 1) ^ ((x & 0x80) ? 0x1b : 0)); }

inline unsigned subWord(unsigned w) {
    return static_cast<unsigned>(kSbox[w >> 24]) << 24 | static_cast<unsigned>(kSbox[(w >> 16) & 255]) << 16 |
           static_cast<unsigned>(kSbox[(w >> 8) & 255]) << 8 | kSbox[w & 255];
}

}  // namespace

bool Aes::setKey(const u8* key, int len) {
    rounds_ = 0;
    if (!key || (len != 16 && len != 32)) return false;
    const int nk = len / 4, nr = nk + 6, total = 4 * (nr + 1);
    for (int i = 0; i < nk; ++i)
        rk_[i] = static_cast<unsigned>(key[4 * i]) << 24 | static_cast<unsigned>(key[4 * i + 1]) << 16 |
                 static_cast<unsigned>(key[4 * i + 2]) << 8 | key[4 * i + 3];
    u8 rcon = 1;
    for (int i = nk; i < total; ++i) {
        unsigned t = rk_[i - 1];
        if (i % nk == 0) {
            t = subWord((t << 8) | (t >> 24)) ^ (static_cast<unsigned>(rcon) << 24);
            rcon = xtime(rcon);
        } else if (nk > 6 && i % nk == 4) {
            t = subWord(t);
        }
        rk_[i] = rk_[i - nk] ^ t;
    }
    rounds_ = nr;
    return true;
}

void Aes::encrypt(const u8 in[16], u8 out[16]) const {
    u8 s[16];
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 4; ++r) s[4 * c + r] = static_cast<u8>(in[4 * c + r] ^ (rk_[c] >> (24 - 8 * r)));
    for (int round = 1; round <= rounds_; ++round) {
        u8 t[16];
        // SubBytes + ShiftRows (row r shifted left by r)
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r) t[4 * c + r] = kSbox[s[4 * ((c + r) & 3) + r]];
        if (round != rounds_) {
            for (int c = 0; c < 4; ++c) {
                const u8 a0 = t[4 * c], a1 = t[4 * c + 1], a2 = t[4 * c + 2], a3 = t[4 * c + 3];
                const u8 all = static_cast<u8>(a0 ^ a1 ^ a2 ^ a3);
                t[4 * c] = static_cast<u8>(a0 ^ all ^ xtime(static_cast<u8>(a0 ^ a1)));
                t[4 * c + 1] = static_cast<u8>(a1 ^ all ^ xtime(static_cast<u8>(a1 ^ a2)));
                t[4 * c + 2] = static_cast<u8>(a2 ^ all ^ xtime(static_cast<u8>(a2 ^ a3)));
                t[4 * c + 3] = static_cast<u8>(a3 ^ all ^ xtime(static_cast<u8>(a3 ^ a0)));
            }
        }
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r) s[4 * c + r] = static_cast<u8>(t[4 * c + r] ^ (rk_[4 * round + c] >> (24 - 8 * r)));
    }
    std::memcpy(out, s, 16);
}

void aesCtr(const Aes& aes, const u8 iv[16], int counterBytes, u8* data, std::size_t n) {
    if (!aes.ready() || !data) return;
    if (counterBytes < 1) counterBytes = 1;
    if (counterBytes > 16) counterBytes = 16;
    u8 ctr[16], ks[16];
    std::memcpy(ctr, iv, 16);
    for (std::size_t at = 0; at < n; at += 16) {
        aes.encrypt(ctr, ks);
        for (std::size_t i = 0; i < 16 && at + i < n; ++i) data[at + i] ^= ks[i];
        for (int i = 15; i >= 16 - counterBytes; --i)
            if (++ctr[i] != 0) break;
    }
}

bool base64Decode(const std::string& s, std::vector<u8>& out) {
    out.clear();
    if (s.size() > 4096) return false;
    unsigned acc = 0;
    int bits = 0;
    bool pad = false;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        int v;
        if (c >= 'A' && c <= 'Z')
            v = c - 'A';
        else if (c >= 'a' && c <= 'z')
            v = c - 'a' + 26;
        else if (c >= '0' && c <= '9')
            v = c - '0' + 52;
        else if (c == '+' || c == '-')
            v = 62;
        else if (c == '/' || c == '_')
            v = 63;
        else if (c == '=') {
            pad = true;
            continue;
        } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n')
            continue;
        else
            return false;
        if (pad) return false;  // data after padding
        acc = (acc << 6) | static_cast<unsigned>(v);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back(static_cast<u8>((acc >> bits) & 0xFF));
        }
    }
    return bits < 6;
}

std::string base64Encode(const std::vector<u8>& v) {
    static const char* k = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string o;
    for (std::size_t i = 0; i < v.size(); i += 3) {
        const unsigned b = static_cast<unsigned>(v[i]) << 16 | (i + 1 < v.size() ? static_cast<unsigned>(v[i + 1]) << 8 : 0) |
                           (i + 2 < v.size() ? v[i + 2] : 0);
        o += k[(b >> 18) & 63];
        o += k[(b >> 12) & 63];
        o += i + 1 < v.size() ? k[(b >> 6) & 63] : '=';
        o += i + 2 < v.size() ? k[b & 63] : '=';
    }
    return o;
}

}  // namespace lora
}  // namespace dec
