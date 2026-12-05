// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LoraInternal.h
//  Layer:  Library libtuiradio-decoders (internal header)
//
//  What this file does
//  -------------------
//  The pieces the LoRa receiver (Lora.cpp), the Meshtastic layer
//  (LoraMesh.cpp) and the test transmitter (LoraEncoders.cpp) share:
//    - LoRa coding (LoraCoding.cpp): whitening, payload CRC-16, explicit
//      header nibbles and checksum, Hamming (8,4)/(7,4)/(6,4)/(5,4),
//      diagonal interleaving, Gray mapping, symbol counts, LDRO rule;
//    - AES-128/256 (FIPS-197, encryption only), CTR mode as Meshtastic's
//      CryptoEngine uses it, base64 (LoraAes.cpp);
//    - a bounded protobuf reader and a small writer (LoraMesh.cpp);
//    - the Meshtastic layer: keys, channel hash, packet description, node
//      table (LoraMesh.cpp).
//  Not part of the public API: the tests include it to check the cipher.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LORA_INTERNAL_H
#define TUIRADIO_DECODERS_LORA_INTERNAL_H

#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace dec {
namespace lora {

typedef unsigned char u8;

// ---------------------------------------------------------------- coding --
// Low data rate optimisation: on when a symbol lasts more than 16 ms.
bool ldroFor(int sf, double bandwidth);
// The whitening sequence (LFSR x^8+x^6+x^5+x^4+1 from 0xFF), byte i.
u8 whitening(int i);
// Payload CRC as the Semtech chips compute it: CRC-16/CCITT (0x1021, init 0)
// over all bytes but the last two, XORed with those two (last, last-1 << 8).
unsigned payloadCrc(const u8* p, std::size_t n);
// The explicit header's five nibbles: length (2), CR<<1 | crc, checksum (2).
void headerNibbles(int len, int cr, bool crc, u8 out[5]);
// Checks the header nibbles; false if the checksum or CR is wrong.
bool parseHeader(const u8 nib[5], int& len, int& cr, bool& crc);
// Hamming code of a nibble for CR 1..4 (4/5..4/8): 4+cr bits, MSB first the
// data bits d0..d3 then the parities.
unsigned hammingEncode(unsigned nibble, int cr);
// Decodes a codeword: CR 3/4 correct one bit, CR 1/2 only detect.  `bad` is
// set when an error was seen and not corrected.
unsigned hammingDecode(unsigned cw, int cr, bool& bad);
// Gray code and its inverse.
inline unsigned gray(unsigned x) { return x ^ (x >> 1); }
unsigned grayInverse(unsigned x);
// Chirp id (0..N-1) for an interleaved value; reduced: sf-2 bit block
// (header / LDRO) with its parity bit.
unsigned valueToChirp(unsigned value, int sf, bool reduced);
// The interleaved value from a demodulated FFT bin.
unsigned chirpToValue(unsigned bin, int sf, bool reduced);
// Interleaves sfApp codewords of cwLen bits into cwLen values of sfApp bits.
void interleave(const unsigned* cw, int sfApp, int cwLen, unsigned* vals);
void deinterleave(const unsigned* vals, int sfApp, int cwLen, unsigned* cw);
// Number of payload symbols after the 8 header symbols.
int payloadSymbols(int len, int sf, int cr, bool crc, bool ldro);
// All symbols (chirp ids) of a packet with an explicit header.
std::vector<int> encodeSymbols(const std::vector<u8>& payload, int sf, int cr, bool crc, bool ldro);

// ------------------------------------------------------------------- AES --
class Aes {
public:
    Aes() : rounds_(0) {}
    bool setKey(const u8* key, int len);  // 16 or 32 bytes
    void encrypt(const u8 in[16], u8 out[16]) const;
    bool ready() const { return rounds_ != 0; }

private:
    unsigned rk_[60];
    int rounds_;
};
// CTR: the 16-byte initial counter block, the last `counterBytes` of it
// incremented big-endian per block (Meshtastic: 4).  Encrypts = decrypts.
void aesCtr(const Aes& aes, const u8 iv[16], int counterBytes, u8* data, std::size_t n);
bool base64Decode(const std::string& s, std::vector<u8>& out);
std::string base64Encode(const std::vector<u8>& v);

// -------------------------------------------------------------- protobuf --
class PbReader {
public:
    PbReader(const u8* p, std::size_t n) : p_(p), end_(p + n), ok_(true) {}
    bool atEnd() const { return p_ >= end_; }
    bool ok() const { return ok_; }
    // The next field's number and wire type; false at the end or on error.
    bool next(unsigned& field, unsigned& wire);
    unsigned long long varint();
    unsigned fixed32();
    unsigned long long fixed64();
    bool bytes(const u8*& d, std::size_t& n);
    bool skip(unsigned wire);

private:
    const u8* p_;
    const u8* end_;
    bool ok_;
};
void pbVarint(std::vector<u8>& o, unsigned field, unsigned long long v);
void pbSint(std::vector<u8>& o, unsigned field, long long v);  // zigzag
void pbFixed32(std::vector<u8>& o, unsigned field, unsigned v);
void pbFloat(std::vector<u8>& o, unsigned field, float v);
void pbBytes(std::vector<u8>& o, unsigned field, const std::vector<u8>& v);
void pbString(std::vector<u8>& o, unsigned field, const std::string& s);

// ------------------------------------------------------------ Meshtastic --
extern const u8 kMeshDefaultKey[16];
// Key bytes from a channel PSK (0 bytes: none; 1 byte: index into the
// default key; 16 / 32 bytes as given).  False for other lengths.
bool meshExpandKey(const std::vector<u8>& psk, std::vector<u8>& key);
u8 meshChannelHash(const std::string& name, const std::vector<u8>& key);
// AES-CTR with Meshtastic's nonce (packet id u64 LE, sender u32 LE, 0).
void meshCrypt(const std::vector<u8>& key, unsigned packetId, unsigned sender, u8* data, std::size_t n);

struct MeshNode {
    std::string shortName, longName;
};

// The Meshtastic layer of the decoder: keys, the node table, a packet into
// a line of text.
class MeshState {
public:
    MeshState() : haveHome_(false), homeLat_(0), homeLon_(0) {}
    bool addKey(const std::string& base64);  // idempotent, at most 8 keys
    std::size_t keyCount() const { return keys_.size(); }
    void setHome(double lat, double lon);
    void clearHome() { haveHome_ = false; }
    void clearNodes() { nodes_.clear(); }
    // One packet (the radio header and the encrypted part) to a line (no
    // newline): "!a1b2c3d4 (ABCD) → ^all: text: hello · hops 3/3".
    std::string describe(const u8* p, std::size_t n);
    std::string nodeName(unsigned id) const;

private:
    struct Key {
        std::vector<u8> key;  // empty: no encryption
    };
    std::vector<Key> keys_;
    std::map<unsigned, MeshNode> nodes_;
    bool haveHome_;
    double homeLat_, homeLon_;
    std::string describeData(unsigned from, const u8* p, std::size_t n);
    std::string where(double lat, double lon) const;
};
// Parses a decrypted Data message strictly (portnum first, well formed).
bool meshDataPlausible(const u8* p, std::size_t n);

}  // namespace lora
}  // namespace dec

#endif
