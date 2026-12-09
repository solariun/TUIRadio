// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Lora.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  LoRa receiver (Kind::Lora) and Meshtastic on top of it (Kind::Meshtastic),
//  from the stick's IQ with the dial on the LoRa channel:
//
//      dec::LoraDecoder lora;                      // Kind::Lora: SF 7-12, 125 kHz
//      lora.setParams(12, 125e3, 5, 0x12);         // SF, BW, CR 4/5, sync word
//      lora.processIq(iq, n, 2.4e6, centerHz, dialHz);
//      std::string t; lora.takeText(t);            // one line per packet
//      std::vector<dec::LoraPacket> p; lora.takePackets(p);   // as structs
//
//      dec::LoraDecoder mesh(dec::Kind::Meshtastic);  // LongFast, default key
//      mesh.setMeshPreset("Auto");                    // or "MediumFast" ...
//      mesh.addMeshKey("base64 of the channel PSK");
//      mesh.setHome(53.48, -2.24);                    // distance, bearing
//
//  One text line per packet, e.g.
//
//      LoRa SF12/125k CR4/5 crc ok · 23 B · SNR -8 dB · +1.2 kHz: hello
//      LoRa SF12/125k CR4/5 crc ok · 61 B · SNR 3 dB · +0.4 kHz: APRS
//        EA4XX-7>APLRT1,WIDE1-1:!4023.70N/00341.70W>... · car · ...
//      Meshtastic LongFast · SNR 6 dB · -2.1 kHz: !a1b2c3d4 (ALI) → ^all:
//        text: hello mesh · hops 0/3 · id 12345678
//
//  (each one line).  Packets whose CRC fails are shown as "CRC ERROR" for
//  LoRa and dropped for Meshtastic (counted in the status line).
//
//  Tuning (what the radio must deliver)
//  ------------------------------------
//  Complex IQ at any rate from the LoRa bandwidth up (250 kS/s .. 10 MS/s
//  tested: 2.4 MS/s RTL-SDR, 2/4/8/10 MS/s HackRF) with `centerHz` the
//  stick's centre and `dialHz` the LoRa channel's centre frequency; the
//  channel may lie anywhere in the span (it is mixed down by dial - centre).
//  A carrier error up to about a quarter of the bandwidth is found and
//  removed (±30 kHz at 125 kHz); the matching sample-clock error is derived
//  from it and dialHz.  IQ scale does not matter.
//    LoRa APRS       433.775 MHz (EU), SF12, 125 kHz, CR 4/5, sync 0x12
//    LoRaWAN         868.1/868.3/868.5 MHz (EU), SF7-12 125 kHz, sync 0x34
//    Meshtastic      EU_868 869.525 MHz, US 906.875 MHz (LongFast, slot 20),
//                    sync 0x2B, preamble 16
//
//  How it works
//  ------------
//  The PHY follows the published reverse engineering of Semtech's modem
//  (Matt Knight, rpp0/gr-lora; gr-lora_sdr by Tapparel et al., EPFL), written
//  anew here:
//    front end (one per bandwidth in use): mixed by dial - centre, a
//      triangular (CIC-2) pre-decimation when the rate allows, then a
//      polyphase windowed-sinc low-pass (64 phases) straight to 2 x BW;
//    detection (one per spreading factor, each with its own state): blocks
//      of 2^SF samples dechirped and FFT'd; four in a row peaking in the same
//      bin is a preamble; its bin is timing + carrier offset, the phase step
//      between blocks the carrier's fractional part; the down-chirps peak at
//      carrier - timing, so the two give the integer and fractional carrier
//      (CFO) and timing (STO) offsets; then refined on symbol-aligned
//      (cubic-interpolated, CFO-removed) preamble and down-chirps; the two
//      sync-word symbols (8 x each nibble) checked;
//    demodulation: per symbol, aligned, dechirped, FFT, the peak bin; the
//      sample clock error taken from the carrier error (same crystal);
//    decoding: inverse Gray (minus one), diagonal deinterleaving, Hamming
//      (8,4)/(7,4) correct and (6,4)/(5,4) detect, the explicit header (8
//      symbols at SF-2, CR 4/8, checksum), whitening, CRC-16; the header
//      and, with low data rate optimisation (symbol > 16 ms: SF11/12 at 125
//      kHz, SF12 at 250 kHz), the payload carry SF-2 bits per symbol;
//    Meshtastic: the 16-byte header (to, from, id, flags, channel hash,
//      next hop, relay node), AES-CTR with the channel key (nonce: packet id
//      as u64, sender, zeros), the protobuf Data and its payload to text
//      (LoraMesh.cpp).
//  In the tests (tests/test_decoders_lora.cpp) packets decode with a
//  carrier error of a few kHz, fractional timing, the channel 300 kHz off
//  centre, and SNR (in the LoRa bandwidth) well below 0 dB: SF7 all at -5 dB
//  and about 60% at -8 dB; SF12 all at -15 dB and about 90% at -18 dB
//  (hard decisions; Semtech quotes -7.5 / -20 dB).  CPU at 2.4 MS/s: one SF
//  about 3% of a core, the SF7-12 search 4%, Meshtastic Auto (9 presets,
//  three bandwidths) about 15%.
//
//  Not done: implicit header mode, SF5/SF6, packets overlapping on one SF,
//  a transmitter whose LDRO setting differs from the 16 ms rule, Meshtastic
//  direct messages encrypted with PKI (shown as such).
//
//  How it fits in
//  --------------
//  Implements dec::Decoder (Decoder.h): wantsIq() is true, call processIq()
//  (process() with audio does nothing).  LoraEncoders.h builds packets and
//  their IQ (tests).  LoraInternal.h holds the shared coding, AES and
//  protobuf pieces.  Standard library and src/dsp/Fft.h only.
//
//  Contributing
//  ------------
//  No allocation per sample; everything from the air through safeText()
//  and bounded; strict C++11.  Run tests/test_decoders_lora.cpp (round trips
//  through LoraEncoders, noise, fuzz, CPU).
// ============================================================================
#ifndef TUIRADIO_DECODERS_LORA_H
#define TUIRADIO_DECODERS_LORA_H

#include <string>
#include <vector>

#include "Decoder.h"

namespace dec {

// One received LoRa packet (CRC checked when the header says there is one).
struct LoraPacket {
    LoraPacket() : sf(0), bandwidth(0), codingRate(0), crcOk(false), hasCrc(false), snrDb(0), offsetHz(0), syncWord(0) {}
    int sf;
    double bandwidth;
    int codingRate;  // 5..8 = 4/5..4/8
    bool crcOk, hasCrc;
    double snrDb;
    double offsetHz;  // carrier offset from the dial
    int syncWord;     // as received (from the two sync symbols)
    std::vector<unsigned char> payload;
};

// A Meshtastic modem preset: name, SF, bandwidth (Hz), coding rate (5..8).
struct MeshPreset {
    const char* name;
    int sf;
    double bandwidth;
    int codingRate;
};
const std::vector<MeshPreset>& meshPresets();  // LongFast first

class LoraDecoder : public Decoder {
public:
    explicit LoraDecoder(Kind kind = Kind::Lora);
    ~LoraDecoder();

    Kind kind() const { return kind_; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // ignored: IQ only
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    // Its input (D48): the dial's channel at 4 x the LoRa bandwidth in use
    // (Meshtastic "Auto": its widest preset, 500 kHz), keeping +-0.75 x it.
    static constexpr double kDefaultBandwidth = 125e3;  // Kind::Lora
    static constexpr double kMeshBandwidth = 250e3;     // Kind::Meshtastic (LongFast)
    static constexpr double kWidestBandwidth = 500e3;
    InputSpec input(double dialHz) const;

    // --- settings (kept by reset(); cheap to call again with the same value) ---
    // sf 7..12, or 0 = search SF7..SF12 at once; bandwidth 7.8e3..500e3 Hz;
    // codingRate 5..8 (informative: the explicit header carries it);
    // syncWord 0x12 private LoRa, 0x34 LoRaWAN, 0x2B Meshtastic, -1 any.
    // Kind::Lora defaults: SF 0 (search), 125 kHz, sync word any.
    void setParams(int sf, double bandwidth, int codingRate, int syncWord);
    void setSpreadingFactor(int sf);
    void setBandwidth(double hz);
    void setSyncWord(int w);
    int spreadingFactor() const { return sf_; }
    double bandwidth() const { return bw_; }
    int syncWord() const { return sync_; }
    // Meshtastic: the preset by name ("LongFast", "MediumSlow" ..., case
    // ignored) sets SF/BW and the sync word 0x2B; "Auto" listens to every
    // preset at once.  False if unknown.
    bool setMeshPreset(const std::string& name);
    const std::string& meshPreset() const { return preset_; }
    // Meshtastic: a channel key, base64 of 0 (no encryption), 1 ("AQ==" =
    // the default key, n = the default key's last byte + n-1), 16 or 32
    // bytes.  Several may be added (tried in turn, the channel hash first);
    // adding one already present does nothing; at most 8.  Kind::Meshtastic
    // starts with "AQ==".
    bool addMeshKey(const std::string& base64);
    // Distance and bearing to Meshtastic positions.
    void setHome(double lat, double lon);
    void clearHome();
    // Also show each packet's bytes in hex.
    void setHexInText(bool on) { hexInText_ = on; }

    void takePackets(std::vector<LoraPacket>& out);
    unsigned packetCount() const { return count_; }

private:
    Kind kind_;
    bool hexInText_;
    unsigned count_;
    std::string text_;
    std::vector<LoraPacket> packets_;
    int sf_;
    double bw_;
    int cr_;
    int sync_;
    std::string preset_;
    struct Impl;
    Impl* impl_;
    void emit(const LoraPacket& p);
    LoraDecoder(const LoraDecoder&);
    LoraDecoder& operator=(const LoraDecoder&);
};

}  // namespace dec

#endif
