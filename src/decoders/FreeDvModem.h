// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDvModem.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  The FreeDV digital-voice modems, from audio to Codec2 frames and back,
//  for the three voice modes on the air today:
//
//    mode   modem                                   FEC            speech codec   frames
//    1600   FDMDV: 16 DQPSK carriers + pilot,       Golay (23,12)  Codec2 1300    1 x 52 bits / 40 ms
//           50 Bd, 75 Hz apart, 1.1 kHz wide        on 12 bits
//    700D   OFDM: 17 QPSK carriers, 20 ms symbols,  LDPC (224,112) Codec2 700C    4 x 28 bits / 160 ms
//           pilots every 8th symbol, 1.1 kHz wide   HRA_112_112
//    700E   OFDM: 21 QPSK carriers, 20 ms symbols   LDPC (112,56)  Codec2 700C    2 x 28 bits / 80 ms
//           (6 ms prefix), pilots every 4th, 1.5 kHz HRA_56_56
//
//  All centred on 1500 Hz, 8 kHz sample rate, real (USB) audio.  Rx takes
//  the audio and gives Codec2 frames packed as codec2_decode() wants them
//  (MSB first, 7 bytes for 1300, 4 for 700C), the text channel (varicode),
//  sync, SNR in 3 kHz and the frequency offset.  Tx makes the signal from
//  Codec2 frames and text, for tests and a demo station.  Not here: the
//  speech codec itself (src/codecs), 2020/2020B (LPCNet), RADE, 700C.
//
//  What a frame comes with (FrameInfo), and what FreeDV does with it:
//    - 1600: freedv_api passes every frame to the codec; there is no check
//      beyond the Golay code, so `ok` means Golay found nothing to correct in
//      its 12 protected bits (`corrected` = bits it fixed); the other 40
//      bits travel uncoded;
//    - 700D/E: every packet received in sync is decoded and passed on.
//      `ok` = the decoded codeword satisfies all LDPC parity checks.
//      `fdvBitErrors` is freedv_api's FREEDV_RX_BIT_ERRORS exactly: the
//      decoder's own parity count, taken one half-iteration behind and not
//      updated when it stops early, so it sometimes reports errors in a
//      frame that came out clean (about 1 frame in 4 near threshold).
//      FreeDV's squelch: frames received in `trialSync` are played only
//      without fdvBitErrors (its anti-burble rule); in solid sync, when
//      `snrDb` is above its threshold (0 dB for 700D/E, 2 dB for 1600).
//  Frames are queued when their modem frame completes: 1 per 40 ms (1600),
//  4 every 160 ms (700D), 2 every 80 ms (700E); on average real time.
//
//  Ported from codec2 (David Rowe VK5DGR and contributors, LGPL-2.1):
//  fdmdv.c, freedv_1600.c, ofdm.c, ofdm_mode.c, freedv_700.c, freedv_api.c,
//  interldpc.c, ldpc_codes.c, mpdecode_core.c, gp_interleaver.c, golay23.c,
//  varicode.c, phi0.c, filter.c.  Internals: FreeDvInternal.h.
// ============================================================================
#ifndef TUIRADIO_DECODERS_FREEDVMODEM_H
#define TUIRADIO_DECODERS_FREEDVMODEM_H

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace dec {
namespace freedv {

enum class Mode { Fdv1600, Fdv700D, Fdv700E };

const char* modeName(Mode m);              // "1600", "700D", "700E"
const char* codec2ModeName(Mode m);        // "1300" or "700C"
int codecBits(Mode m);                     // bits in one Codec2 frame: 52 or 28
int codecBytes(Mode m);                    // packed: 7 or 4
int codecFramesPerModemFrame(Mode m);      // 1, 4, 2
int samplesPerModemFrame(Mode m);          // at 8 kHz: 320, 1280, 640

struct FrameInfo {
    bool ok;            // the FEC found the frame clean (see above)
    bool trialSync;     // 700D/E: received during trial sync
    int corrected;      // bits the FEC changed (Golay: in the 23-bit word; LDPC: in the codeword)
    int iterations;     // LDPC iterations (0 for 1600)
    bool fdvBitErrors;  // 700D/E: freedv_api's FREEDV_RX_BIT_ERRORS (never set for 1600, as there)
    float snrDb;        // Rx::snrDb() when this frame was demodulated
    FrameInfo() : ok(false), trialSync(false), corrected(0), iterations(0), fdvBitErrors(false), snrDb(0.0f) {}
};

class Rx {
public:
    explicit Rx(Mode mode);
    ~Rx();
    Rx(const Rx&) = delete;
    Rx& operator=(const Rx&) = delete;

    Mode mode() const;
    int rate() const { return 8000; }

    // Audio at rate(), full scale +/-1.0 (Tx's output peaks near 0.5); any
    // length.  NaN / infinite samples count as 0, beyond full scale clips.
    void process(const float* x, std::size_t n);

    // The next Codec2 frame (codecBytes() bytes, MSB first), oldest first.
    bool takeFrame(std::vector<unsigned char>& codecBits, FrameInfo* info = 0);
    std::size_t pendingFrames() const;

    bool sync() const;           // the demodulator is in sync (700D/E: trial or synced)
    float snrDb() const;         // SNR in 3 kHz, as FreeDV shows it (-5 while 700D/E search)
    float freqOffsetHz() const;  // where the signal is relative to 1500 Hz
    std::string takeText();      // text-channel characters since the last call (raw bytes)
    void reset();                // forget everything (new frequency, new station)

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

class Tx {
public:
    explicit Tx(Mode mode);
    ~Tx();
    Tx(const Tx&) = delete;
    Tx& operator=(const Tx&) = delete;

    Mode mode() const;
    int rate() const { return 8000; }

    // Text sent over and over in the text channel ("" sends none), like
    // FreeDV's text box.
    void setText(const std::string& text);
    // 700D/E: the Hilbert clipper (on by default, as in codec2's 700D/E
    // configuration); the band-pass filter stays on.
    void setClip(bool on);

    // One Codec2 frame (codecBytes() bytes, codec2_encode()'s packing).
    // When a modem frame's worth is in, its samples (peak about 0.5, the
    // real part of codec2's complex output / 32768) are appended to out.
    // Returns the number of samples appended (0 or samplesPerModemFrame()).
    std::size_t putFrame(const unsigned char* codecBits, std::vector<float>& out);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace freedv
}  // namespace dec

#endif
