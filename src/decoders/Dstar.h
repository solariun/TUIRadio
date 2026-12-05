// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dstar.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  D-STAR digital voice receiver (Kind::Dstar), from the stick's IQ with the
//  dial on the channel: the radio header (MY / UR / RPT1 / RPT2 calls), the
//  slow data (the 20-character message, GPS / D-PRS positions, the header
//  repeated) and the end of each transmission.  (The voice itself is AMBE,
//  a proprietary codec: not decoded.)
//
//      #include "decoders/Dstar.h"
//      dec::DstarDecoder ds;
//      ds.setHome(53.48, -2.24);                  // optional: distance, bearing
//      ds.processIq(iq, n, 2.4e6, centerHz, dialHz);
//      std::string t; ds.takeText(t);             // the lines below
//      std::vector<dec::DstarHeader> h; ds.takeHeaders(h);   // as structs
//      std::vector<dec::DstarHeard> l = ds.heard();          // last heard
//
//  The text, one line per event (the header only when its CRC is right):
//
//      D-STAR MY M0ABC /ID51 → UR CQCQCQ via RPT1 GB3XX  B RPT2 GB3XX  G · flags 40 00 00 (repeater)
//        message: Hello from Bolton
//        position: 53.4750°N 2.2300°W · 12 km/h, course 45° · 21 km, bearing 279°
//        D-PRS: M0ABC-7>API51,DSTAR*:!5328.50N/00213.80W>Bolton
//        APRS car: 53.4750°N 2.2300°W · Bolton
//        end · 12.3 s · 615 frames · BER est 0.4%
//
//  A transmission joined after its header (tuned in late) is followed from
//  its sync frames: the message, positions and (from the header repeated
//  in the slow data, "(from slow data)") the calls still appear.
//
//  Tuning (what the radio must deliver)
//  ------------------------------------
//  Complex IQ from the stick at any rate from about 48 kS/s up (250 kS/s,
//  1.024, 2.048, 2.4 MS/s, HackRF 2-10 MS/s tested or expected); `dialHz`
//  on the D-STAR channel (e.g. 145.375 MHz), anywhere within ±48% of the
//  rate of `centerHz`.  A transmitter up to about ±2.5 kHz off frequency is
//  followed.  IQ scale does not matter.  A change of rate or dial restarts
//  the receiver.
//
//  How it works
//  ------------
//  The channel mixed to 0 Hz (an NCO), summed in blocks to ~240 kS/s, low-
//  passed (64 taps, 12 kHz) and kept every 5th sample (~48 kS/s, 10 samples
//  a bit).  There the carrier offset is measured (the angle of the mean
//  product of each sample with the one two before: power-weighted, and
//  not pulled to 0 Hz by the noise, which is nearly uncorrelated two
//  samples apart; fast while hunting, slow in a transmission) and turned
//  out, before the channel filter (95 taps, 3 kHz).  Then a one-bit
//  differential detector (the phase turned over one bit: about ±90° for
//  GMSK with h = 0.5); the DC left is the plain mean while hunting, the
//  midpoint of the 1 and 0 levels in a transmission.  A bit clock pulled by
//  each zero crossing; bits sliced at mid-bit (soft values kept).  Both
//  polarities are tried (patterns matched straight or inverted).  A frame
//  sync is accepted with up to 2 errors in its 15 bits and 4 with the bit
//  sync's last 16, and only when the soft values look like a signal (mean
//  |value| under 1.45 rad: noise's is about pi/2); its header is collected
//  while hunting goes on (up to 4 at once), so a false sync in noise does
//  not hide the real one.  In a test (tests/test_decoders_dstar.cpp, carrier
//  up to ±1 kHz off, SNR in 6 kHz) about 60-80% of headers decode at 6 dB,
//  all at 8 dB and up; the raw bit error rate is about 3% at 6 dB, 1% at
//  8 dB, 0.2% at 10 dB.
//
//  The frame (JARL D-STAR air interface; bytes go least significant bit
//  first): bit sync 1010..., frame sync 111011001010000, the 660-bit radio
//  header (41 bytes: 3 flags, RPT2, RPT1, UR, MY 8 each, MY suffix 4,
//  CRC-CCITT (reflected 0x8408, init FFFF, inverted, low byte first) + 2
//  tail bits, convolutionally coded K = 3 (1+D+D², 1+D²), interleaved
//  (24-column walk) and scrambled (x^7+x^4+1, seed all ones)); here it is
//  descrambled, deinterleaved and Viterbi-decoded from the soft bits.  Then
//  voice frames of 96 bits (72 AMBE + 24 slow data), 50 a second; every
//  21st frame's data is the sync 55 2D 16 (the receiver locks, and joins
//  mid-stream, on it; quality = its bit errors).  The other 20 frames'
//  data, XOR 70 4F 93, make ten 6-byte blocks a superframe: the first
//  byte's high nibble the type (4 = message part n, 3 = GPS data with n
//  bytes, 5 = header with n bytes, 6 = filler).  GPS data is NMEA lines
//  ($GPRMC, $GPGGA read) or D-PRS ("$$CRCxxxx,CALL>API...:" an APRS
//  packet, read by the AX.25 decoder's APRS interpreter, Ax25.h).  The end
//  pattern (32 bits 1010... then 000100110101111) closes a transmission;
//  three missed syncs in a row (1.3 s), or three frames that look like
//  noise, end it as lost.
//
//  Status: locked in a transmission (its header's CRC right, or a sync
//  frame where expected); snrDb the channel's power against the noise
//  heard between transmissions (in about 6 kHz; before any noise was heard,
//  the eye's mean² / variance); quality from the bit errors in the sync
//  frames and those the Viterbi decoder corrected in the header.
//
//  Everything from the air goes through safeText(); buffers are bounded;
//  NaN / Inf samples count as 0.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder (Decoder.h): wantsIq() is true, call processIq()
//  (process() with audio does nothing).  DstarEncoders.h builds whole
//  transmissions' bits and their GMSK IQ (tests).  Standard library only
//  (plus aprsParse() from Ax25Aprs.cpp).
//
//  Contributing
//  ------------
//  No allocation per sample; strict C++11.  Uncertain against the spec
//  (checked only against our own encoder): the interleaver's direction,
//  the D-PRS CRC's span (accepted with or without the final CR; a line
//  failing both is still shown, marked "crc bad").  Run
//  tests/test_decoders_dstar.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_DSTAR_H
#define TUIRADIO_DECODERS_DSTAR_H

#include <complex>
#include <cstddef>
#include <string>
#include <vector>

#include "Decoder.h"

namespace dec {

// The D-STAR CRC (CRC-CCITT reflected, poly 0x8408, init 0xFFFF, result
// inverted): the header's last two bytes are crc & 0xFF, crc >> 8.
unsigned dstarCrc(const unsigned char* p, std::size_t n);

// A radio header as received (CRC right).
struct DstarHeader {
    DstarHeader() : time(0), fromSlowData(false) {
        flags[0] = flags[1] = flags[2] = 0;
    }
    unsigned char flags[3];
    std::string rpt2, rpt1, ur, my, suffix;   // as sent, trailing spaces removed (safeText)
    double time;                              // seconds of IQ since reset()
    bool fromSlowData;                        // read from the slow data's header repeat
    // flags[0]'s bits named: "data", "repeater", "interrupted", "control",
    // "urgent", and the low 3 bits ("relay unavailable", "no response",
    // "ack", "resend", "auto reply", "repeater control"); "" when none.
    std::string flagText() const;
};

// One station in the last-heard list.
struct DstarHeard {
    DstarHeard() : lat(0), lon(0), hasPos(false), firstSeen(0), lastSeen(0), transmissions(0) {}
    std::string my, suffix, ur, rpt1, rpt2;
    std::string message;   // the last 20-character message
    double lat, lon;       // the last position (hasPos)
    bool hasPos;
    double firstSeen, lastSeen;   // seconds of IQ since reset()
    unsigned transmissions;
};

class DstarDecoder : public Decoder {
public:
    DstarDecoder();
    ~DstarDecoder();

    Kind kind() const { return Kind::Dstar; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // ignored: IQ only
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);

    // The headers (CRC right) since the last call.
    void takeHeaders(std::vector<DstarHeader>& out);
    // Last heard, most recent first (at most 64 stations).
    std::vector<DstarHeard> heard() const;
    // Counters since reset(): headers read, headers failing their CRC,
    // transmissions ended (end pattern or lost).
    unsigned headersOk() const;
    unsigned headersBad() const;
    unsigned transmissions() const;

    // --- settings (kept by reset()) ---
    void setHome(double lat, double lon);
    void setSlowDataRaw(bool on) { raw_ = on; }  // the slow data's bytes in hex too

private:
    bool raw_;
    std::string text_;
    struct Impl;
    Impl* impl_;
    DstarDecoder(const DstarDecoder&);
    DstarDecoder& operator=(const DstarDecoder&);
};

}  // namespace dec

#endif
