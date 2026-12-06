// Dvbt2Tx.h - a DVB-T2 modulator (T2-base, SISO, type-1 PLPs) for the tests:
// TS packets -> BB frames (normal or high-efficiency mode) -> BCH + LDPC ->
// bit interleaving -> constellation (rotated, Q delayed) -> cell and time
// interleaving -> the frame (P1, P2 with L1-pre / L1-post, data and
// frame-closing symbols, dummy cells) -> frequency interleaving, pilots,
// IFFT and guard.  Output: complex baseband at 64/7 MS/s (8 MHz channel).

#ifndef TUIRADIO_DTV_DVBT2TX_H
#define TUIRADIO_DTV_DVBT2TX_H

#include "Dvbt2.h"

#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace dtv {
namespace t2 {

struct TxPlp {
    int id = 0;
    int mod = Qam256;
    CodeRate rate = CodeRate::R3_5;
    FecSize size = FecSize::Normal;
    bool rotated = true;
    bool hem = true;      // high-efficiency mode (else normal mode)
    int blocks = 4;       // FEC blocks per T2 frame
    int tiBlocks = 1;     // TI blocks per frame (0: no time interleaving)
};

struct TxConfig {
    FrameShape shape;     // fft, extended, guard, pp, dataSymbols (papr: none)
    int l1Mod = 3;        // L1-post: 0 BPSK, 1 QPSK, 2 16QAM, 3 64QAM
    int numT2Frames = 2;
    int cellId = 0, networkId = 1, t2SystemId = 0;
    std::uint32_t frequency = 642000000u;
    std::vector<TxPlp> plps;
    // Tests of hostile signalling: changes each frame's L1 before it is
    // coded (the cells stay where the honest L1 put them).
    std::function<void(L1Pre&, L1Post&)> tamper;
    std::function<void(BbHeader&)> tamperBb;  // each BB frame's header
};

class Dvbt2Tx {
public:
    explicit Dvbt2Tx(const TxConfig& c);
    bool valid() const { return valid_; }
    const std::string& why() const { return why_; }
    const FrameShape& shape() const { return f_; }
    const L1Pre& l1pre() const { return pre_; }

    // Packets (188 bytes each, 0x47 first) for PLP index p; a PLP short of
    // packets sends null packets.
    void push(std::size_t p, const std::uint8_t* ts, std::size_t bytes);
    // The next T2 frame: P1 + symbols, appended to out.
    void frame(std::vector<Cf>& out);
    int framesSent() const { return frameIdx_; }
    // The last frame's cells (frame order, before frequency interleaving).
    const std::vector<Cf>& lastCells() const { return last_; }

private:
    struct PlpState {
        TxPlp cfg;
        std::deque<std::uint8_t> ts;
        int count = 0;            // position in the current packet (0: at a sync byte)
        std::uint8_t crc = 0;     // normal mode: CRC-8 of the current packet
        int cellsPerBlock = 0;
        int start = 0;
    };
    void bbFrame(PlpState& p, std::vector<std::uint8_t>& bits);
    void plpCells(PlpState& p, std::vector<Cf>& cells);
    void symbol(int l, const std::vector<Cf>& frameCells, std::vector<Cf>& out);

    TxConfig cfg_;
    FrameShape f_;
    L1Pre pre_;
    std::vector<PlpState> plps_;
    int postCells_ = 0;
    CellLayout layout_;
    bool valid_ = false;
    std::string why_;
    int frameIdx_ = 0;
    std::vector<Cf> last_;
};

}  // namespace t2
}  // namespace dtv

#endif
