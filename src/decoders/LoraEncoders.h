// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LoraEncoders.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  A LoRa transmitter for tests and demos: a payload to chirp symbols
//  (explicit header, CRC, whitening, Hamming, interleaving, Gray, LDRO) and
//  those to complex IQ at any rate, anywhere in the span, with a carrier
//  offset, a fractional start time and a crystal error; Meshtastic packets
//  (radio header + AES-CTR encrypted protobuf Data) and LoRa APRS payloads.
//
//      dec::LoraTx tx;  tx.sf = 12;  tx.bandwidth = 125e3;  tx.syncWord = 0x12;
//      std::vector<std::complex<float> > iq;
//      dec::loraAddIq(iq, 2.4e6, 0.1, 300e3 + 1200, 1.0, 0, tx, payload);
//
//  How it fits in
//  --------------
//  The inverse of Lora.h's receiver, sharing its coding (LoraInternal.h).
//  Phase-continuous chirps generated analytically (no table), so any SF,
//  bandwidth and sample rate work.
// ============================================================================
#ifndef TUIRADIO_DECODERS_LORA_ENCODERS_H
#define TUIRADIO_DECODERS_LORA_ENCODERS_H

#include <complex>
#include <string>
#include <vector>

namespace dec {

struct LoraTx {
    LoraTx() : sf(7), bandwidth(125e3), codingRate(5), crc(true), syncWord(0x12), preamble(8), ldro(-1) {}
    int sf;             // 7..12
    double bandwidth;   // Hz
    int codingRate;     // 5..8 = 4/5..4/8
    bool crc;
    int syncWord;       // 0x12, 0x34, 0x2B ...
    int preamble;       // up-chirps before the sync word (8; Meshtastic 16)
    int ldro;           // -1 automatic (symbol > 16 ms), 0 off, 1 on
};

// The data symbols (chirp ids 0..2^SF-1, header first) of a packet.
std::vector<int> loraChirps(const LoraTx& tx, const std::vector<unsigned char>& payload);
// Seconds on the air (preamble, sync, 2.25 down-chirps, data).
double loraAirtime(const LoraTx& tx, std::size_t payloadBytes);
// Adds a packet's IQ into `buf` (grown as needed) at `rate`: starting at
// t0 seconds (fractional samples allowed), centred freqHz from the stick's
// centre, amplitude `amp`, with the transmitter's clock off by clockPpm
// (chips and chirps faster; the carrier error is part of freqHz).
void loraAddIq(std::vector<std::complex<float> >& buf, double rate, double t0, double freqHz, double amp,
               double clockPpm, const LoraTx& tx, const std::vector<unsigned char>& payload);

// LoRa APRS: "<\xff\x01" + TNC2 text ("CALL>DEST,PATH:info").
std::vector<unsigned char> loraAprsPayload(const std::string& tnc2);

// ---- Meshtastic ----
struct MeshTxHeader {
    MeshTxHeader()
        : dest(0xFFFFFFFFu), from(0), id(0), hopLimit(3), hopStart(3), wantAck(false), viaMqtt(false), channelHash(0),
          nextHop(0), relayNode(0) {}
    unsigned dest, from, id;
    int hopLimit, hopStart;
    bool wantAck, viaMqtt;
    unsigned char channelHash, nextHop, relayNode;
};
// The channel hash of a channel name and PSK (base64, as addMeshKey()).
unsigned char meshHash(const std::string& channelName, const std::string& pskBase64);
// Header + the Data message encrypted with the PSK (base64; "" or "AA==" =
// none).  channelHash in `h` is used as given.
std::vector<unsigned char> meshPacket(const MeshTxHeader& h, const std::vector<unsigned char>& data,
                                      const std::string& pskBase64);
// Data messages (protobuf) for common ports.
std::vector<unsigned char> meshData(unsigned portnum, const std::vector<unsigned char>& payload);
std::vector<unsigned char> meshText(const std::string& text);
std::vector<unsigned char> meshPosition(double latDeg, double lonDeg, int altM, unsigned time, unsigned sats);
std::vector<unsigned char> meshNodeInfo(const std::string& id, const std::string& longName,
                                        const std::string& shortName, unsigned hwModel, unsigned role);
std::vector<unsigned char> meshDeviceTelemetry(unsigned battery, float volts, float chUtil, float airTx,
                                               unsigned uptime);
std::vector<unsigned char> meshEnvironmentTelemetry(float tempC, float humidity, float hpa);

}  // namespace dec

#endif
