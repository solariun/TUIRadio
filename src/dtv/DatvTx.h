// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/DatvTx.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  A DVB-S / DVB-S2 modulator, for the tests: TS packets in, complex
//  baseband out at any sample rate (any number of samples per symbol, not
//  only whole ones), root-raised-cosine shaped.
//
//    DVB-S   packets in groups of eight (the first sync byte inverted,
//            0xB8; energy dispersal) -> RS(204,188) -> Forney interleaver
//            (I = 12, M = 17) -> the K = 7 code punctured to the rate ->
//            QPSK.
//    DVB-S2  packets -> BB frames (the CRC-8 of each packet in place of the
//            next one's sync byte, BBHEADER, optional null-packet deletion)
//            -> BB scrambling -> BCH -> LDPC -> bit interleaver -> the
//            MODCOD's constellation -> slots, pilot blocks, PL scrambling
//            (Gold code n) -> PL header.  Optional dummy PL frames.
//
//  Short of packets, it sends null packets.  Hooks change the PLS code or
//  the BBHEADER sent (hostile-signal tests).
// ============================================================================
#ifndef TUIRADIO_DTV_DATVTX_H
#define TUIRADIO_DTV_DATVTX_H

#include "Datv.h"
#include "Dvbt2.h"
#include "Fec.h"

#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace dtv {
namespace datv {

struct DatvTxConfig {
    Standard standard = Standard::DvbS2;
    double symbolRate = 333000;
    double sampleRate = 1000000;
    double rollOff = 0.35;  // 0.35, 0.25 or 0.20 (S2 signals it in the BBHEADER)
    // DVB-S
    CodeRate dvbsRate = CodeRate::R1_2;
    // DVB-S2
    int modcod = 4;  // QPSK 1/2
    bool shortFrame = false;
    bool pilots = true;
    int goldN = 0;
    bool nullDeletion = false;
    int dummyEvery = 0;  // a dummy PL frame after every n frames (0: none)
    std::function<void(int& plsCode)> tamperPls;
    std::function<void(t2::BbHeader&)> tamperBb;
};

class DatvTx {
public:
    explicit DatvTx(const DatvTxConfig& c);
    bool valid() const { return valid_; }
    const std::string& why() const { return why_; }

    // Packets of 188 bytes, 0x47 first.
    void push(const std::uint8_t* ts, std::size_t bytes);
    // Appends the next n samples (unit power per symbol).
    void generate(std::size_t n, std::vector<Cf>& out);

    long long symbolsMade() const { return symBase_ + static_cast<long long>(sym_.size()); }
    int framesSent() const { return frames_; }  // S2: PL frames (dummy ones too)
    long long packetsTaken() const { return packets_; }

private:
    void more();  // appends the next stretch of symbols to sym_
    void dvbsGroup(bool send);  // (false: only through the interleaver)
    void s2Frame();
    void takePacket(std::uint8_t* p);
    void bbFrame(int kbch, std::vector<std::uint8_t>& bits);
    std::uint8_t nextUnitByte();

    DatvTxConfig cfg_;
    bool valid_ = false;
    std::string why_;
    std::deque<std::uint8_t> ts_;
    long long packets_ = 0;
    int frames_ = 0;

    // the symbols not yet shaped away: sym_[0] is symbol symBase_
    std::deque<Cf> sym_;
    long long symBase_ = 0;
    long long sampleIndex_ = 0;
    std::vector<float> pulse_;  // the RRC pulse, kPhases per symbol

    // DVB-S
    ReedSolomon rs_;
    ConvInterleaver il_;
    ConvEncoder conv_;
    std::vector<unsigned char> pendingBits_;

    // DVB-S2 mode adaptation: the byte stream of user packets
    std::deque<std::uint8_t> unit_;  // the rest of the current unit
    int unitLen_ = 0;
    std::uint8_t crc_ = 0;
    int deletedNulls_ = 0;
};

}  // namespace datv
}  // namespace dtv

#endif
