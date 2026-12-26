// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dmr.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  DMR (ETSI TS 102 361-1, -2, -4) signalling monitor (Kind::Dmr):
//  repeaters (both slots), mobiles and direct mode.
//
//      #include "decoders/Dmr.h"
//      dec::DmrDecoder d;
//      d.processIq(iq, n, 48000, channelHz, dialHz);   // centred, 48 kS/s
//      std::shared_ptr<const dec::lmr::View> v = d.view();
//      std::string lines; d.takeText(lines);
//
//  Open signalling only: nothing is decrypted, no key is handled, and the
//  voice (AMBE+2) is not decoded.  A call that says it is private is shown
//  as "encrypted".
//
//  Tuning
//  ------
//  Complex IQ at exactly 48000 S/s with the 12.5 kHz channel centred,
//  +-2 kHz.  Any other rate decodes nothing (status().info says so).
//
//  How it works
//  ------------
//  A 48-bit sync gives the place of a burst; from there a burst is read
//  every 30 ms, the slots in turn.  A burst with a data sync has a slot type
//  (Golay(20,8): colour code, data type) and 196 bits of BPTC: voice LC
//  headers, terminators (Reed-Solomon (12,9)), CSBKs (CRC-CCITT).  A burst
//  with a voice sync begins a superframe of six; the next five carry a
//  colour code and the privacy bit (quadratic residue code) and a quarter of
//  the embedded link control each (Hamming (16,11), 5-bit sum), so that a
//  call joined late still gets its talkgroup and source.
//  The slot's number comes from a repeater's CACH, or from the sync in
//  direct mode TDMA; a mobile's does not tell (slot 0).
//
//  A colour code alone is weakly protected: the network is announced only
//  once a message with a checksum passed, or the same code came several times.
//
//  CSBKs read: preamble, Tier III aloha (system identity), channel grants
//  (group and unit voice), BS activation; others are counted.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder; wantsIq() is true.  LandMobile.h has the View.
//  LandMobileEncoders.h transmits (tests).  Standard library only.
//
//  Contributing
//  ------------
//  Not covered: data (only its presence), talker alias, short LC, reverse
//  channel, manufacturer messages.  Run tests/test_landmobile.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_DMR_H
#define TUIRADIO_DECODERS_DMR_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "Decoder.h"
#include "LandMobile.h"

namespace dec {

struct DmrCounters {
    DmrCounters() : bursts(0), headers(0), terminators(0), embedded(0), controlBlocks(0), privacyHeaders(0), idles(0), dataBursts(0) {}
    unsigned bursts;           // with a sync or a valid embedded signalling field
    unsigned headers;          // voice LC headers
    unsigned terminators;
    unsigned embedded;         // embedded link controls
    unsigned controlBlocks;    // CSBK
    unsigned privacyHeaders;
    unsigned idles;
    unsigned dataBursts;       // data headers and blocks (not read)
};

class DmrDecoder : public Decoder {
public:
    DmrDecoder();
    ~DmrDecoder();

    Kind kind() const { return Kind::Dmr; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // ignored: IQ only
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds);

    std::shared_ptr<const lmr::View> view() const;
    DmrCounters counters() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    DmrDecoder(const DmrDecoder&);
    DmrDecoder& operator=(const DmrDecoder&);
};

namespace dmr {

enum Sync { kBaseVoice, kBaseData, kMobileVoice, kMobileData, kDirect1Voice, kDirect1Data, kDirect2Voice, kDirect2Data, kSyncs };
extern const std::uint64_t kSyncWords[kSyncs];
enum DataType { kPrivacyHeader = 0, kVoiceHeader = 1, kTerminator = 2, kControlBlock = 3, kDataHeader = 6, kIdle = 9 };

const int kBurstBits = 264, kCachBits = 24;
const int kInfoBits = 196, kHalfInfo = 98, kHalfSlotType = 10, kSyncAt = 108;
extern const int kTactAt[7];          // where the TACT's bits are in the CACH

const unsigned kHeaderMask = 0x969696, kTerminatorMask = 0x999999;    // on the Reed-Solomon parity
const unsigned kControlMask = 0xA5A5, kPrivacyMask = 0x6969;          // on the CRC

// Block product turbo code (196,96).  Decoding: false when rows and
// columns do not agree in the end; fixed counts the bits corrected.
lmr::Bits bptcEncode(const lmr::Bits& data96);
bool bptcDecode(const lmr::Bits& air196, lmr::Bits& data96, int& fixed);
// 72 bits of link control -> 96 with the masked parity, and back.
lmr::Bits linkControlEncode(const lmr::Bits& lc72, unsigned mask);
bool linkControlDecode(const lmr::Bits& block96, unsigned mask, lmr::Bits& lc72);
// 80 bits -> 96 with the masked CRC; a check of such a block.
lmr::Bits controlEncode(const lmr::Bits& block80, unsigned mask);
bool controlCheck(const lmr::Bits& block96, unsigned mask);
// 72 bits of link control -> the 128 bits spread over four bursts, and back.
lmr::Bits embeddedEncode(const lmr::Bits& lc72);
bool embeddedDecode(const lmr::Bits& air128, lmr::Bits& lc72);

}  // namespace dmr
}  // namespace dec

#endif
