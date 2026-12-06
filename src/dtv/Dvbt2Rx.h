// Dvbt2Rx.h - a DVB-T2 receiver (ETSI EN 302 755, T2-base, SISO): complex
// baseband at 64/7 MS/s (an 8 MHz channel, centred) in, MPEG-TS packets out.
//
//   search   P1 (the C-A-B correlation): timing, the frequency offset (the
//            fraction from the correlation, whole 1K bins from its carriers),
//            S1 / S2 (FFT size, SISO, FEF).
//   L1       the guard from the P2 symbols' cyclic prefix, the fine offset
//            from its phase; P2 equalised from its pilots; L1-pre (BPSK) and
//            L1-post decoded (LDPC, BCH, CRC-32).
//   locked   each symbol is resampled (the sample clock's error: with a
//            tuner and an ADC on one crystal, as the HackRF, it follows the
//            frequency offset; then measured from frame to frame) and
//            derotated; the channel comes from the scattered pilots, each
//            carrier's smoothed over time (a raw pilot's noise costs about
//            1.4 dB), against a phase line over the carriers (the common
//            phase and the timing drift's slope) tracked by the continual
//            pilots; cells
//            are frequency de-interleaved into the frame.  At the frame's end
//            the chosen PLP is time and cell de-interleaved, demapped (rotated
//            constellations: the Q delay undone), bit de-interleaved, LDPC and
//            BCH decoded, descrambled, and its BB frames turned back into TS
//            packets (normal and high-efficiency modes, null-packet deletion).
//
// Not handled (said in the status): MISO, T2-Lite, FEFs' content (skipped),
// type-2 PLPs, PLPs interleaved over several frames.

#ifndef TUIRADIO_DTV_DVBT2RX_H
#define TUIRADIO_DTV_DVBT2RX_H

#include "Dvbt2.h"

#include <memory>
#include <string>
#include <vector>

namespace dtv {
namespace t2 {

struct Dvbt2Status {
    enum State { Searching = 0, Signalling, Locked };
    int state = Searching;
    P1Info p1;
    FrameShape shape;
    bool l1 = false;
    L1Pre pre;
    L1Post post;
    int plp = -1;               // the PLP being decoded (its id)
    double cfoHz = 0;           // carrier offset
    double clockPpm = 0;        // sample clock error
    float mer = 0;              // dB, PLP cells
    float ldpcIterations = 0;   // average per block, last frame
    long frames = 0;
    long fecOk = 0, fecBad = 0, bchFixed = 0;
    long bbBad = 0;             // BB headers failing their CRC
    long packets = 0, tsCrcBad = 0;
    std::string why;            // why nothing decodes (when nothing does)
};

class Dvbt2Rx {
public:
    Dvbt2Rx();
    ~Dvbt2Rx();
    void reset();
    // The tuned frequency: with it, the clock error is guessed from the
    // carrier offset (one crystal) before it is measured.  0: unknown.
    void setRfHz(double hz);
    // FEC workers (threads); 0 / 1: inline.  With workers, a frame's blocks
    // are decoded while the next frame is demodulated, so its TS comes out
    // a frame or two later (flush() waits for it).
    void setWorkers(int n);
    // The PLP to decode (its id); -1: the first carrying TS.
    void selectPlp(int id);

    // The LDPC's most iterations per block (default 30; fewer when the
    // computer is short of time: near the threshold a few blocks more fail).
    void setFecIterations(int n);
    // The samples before the next process() do not follow the last ones
    // (some were thrown away): the next P1 is searched from them, with the
    // offset, clock and frame shape kept, so it relocks at the next frame.
    // Frames being decoded still come out.
    void restart();

    void process(const Cf* x, std::size_t n);
    void takeTs(std::vector<std::uint8_t>& out);   // whole 188-byte packets
    void flush();  // finishes the frames the workers are decoding
    void takeLog(std::vector<std::string>& lines);
    Dvbt2Status status() const;
    // A sample of the last frame's PLP cells (equalised, rotation undone).
    void constellation(std::vector<Cf>& pts) const;
    // The last whole frame's equalised cells (frame order; for the tests).
    void frameCells(std::vector<Cf>& cells) const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace t2
}  // namespace dtv

#endif
