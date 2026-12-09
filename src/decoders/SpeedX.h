// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/SpeedX.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  A SpeedX monitor (Kind::SpeedX): every SpeedX burst heard, what its
//  header says, its codewords, the short bursts (ACKs and the link's
//  control messages), and the datagrams the link carries (AX.25 frames
//  among them) rebuilt from the slots, as a third station listening in:
//
//      #include "decoders/SpeedX.h"
//      dec::SpeedxDecoder sx;
//      sx.setProfile("hf2750");               // or fm-voice, fm-data, sdr-25/50/100
//      sx.process(usbAudio, n, 48000);        // the audio profiles: demodulated sound
//      sx.processIq(iq, n, rate, centreHz, dialHz);  // the SDR profiles: the stick's IQ
//      std::string t; sx.takeText(t);         // a line per burst and per datagram
//      std::vector<dec::SpeedxBurstInfo> b; sx.takeBursts(b);
//      std::vector<dec::SpeedxDatagram> d; sx.takeDatagrams(d);
//
//  SpeedX is Gustavo Campos's open HF/VHF data protocol and modem
//  (github.com/solariun/SpeedX, MIT): OFDM levels 2-14 and floor levels
//  F0-F4 on the HF-2750 grid, FM-voice and FM-data profiles for an FM radio's
//  audio, and SDR profiles (sdr-25, sdr-50, sdr-100) as complex baseband.
//  The physical layer and its streaming receiver are SpeedX's own code
//  (external/SpeedX: libspeedx, src/link, src/live/StreamReceiver), linked
//  as they are; this file adds the listening station:
//
//    - the input brought to the profile's form: audio resampled to 48 kHz;
//      for an SDR profile the stick's IQ mixed so the dial is at 0 Hz,
//      filtered to the profile's positive band and resampled to its rate,
//      then its real form (the IQ's real part), as SpeedX's own HackRF link
//      hears it;
//    - sxlive::StreamReceiver finds each burst as it begins and decodes it
//      once when it ends;
//    - the link layer read as docs/PROTOCOL.md §5.2 describes it: header
//      flags (data, ACK, broadcast, control; increment), ACKs (next slot,
//      bitmap, SNR), control messages (CALL, ACCEPT, RESET, BYE with the
//      callsign and session), data codewords' slots placed per direction and
//      the datagram stream ([length 2][bytes]) rebuilt from a session's start
//      (a CALL / ACCEPT heard, or slot 0), IR-HARQ increments added to the
//      soft values kept from the codewords that failed, broadcasts'
//      entries; callsigns learned from CALL / ACCEPT name the 12-bit hashes.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder (Decoder.h).  wantsIq() follows the profile: the
//  program gives both the receiver's audio and the IQ (Radio.cpp), and the
//  decoder takes the one its profile needs.  Depends on libspeedx (MIT,
//  external/SpeedX) and libtuiradio-dsp's resampler.
//
//  Contributing
//  ------------
//  Do not change SpeedX's code here: it is a submodule (fix it upstream).
//  Every count from the air is bounded (datagrams 65535 bytes, slots held
//  128 ahead, tables capped); text from the air through safeText.  Run
//  tests/test_speedx.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_SPEEDX_H
#define TUIRADIO_DECODERS_SPEEDX_H

#include "Decoder.h"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dec {

// The profiles by name, as SpeedX names them.
std::vector<std::string> speedxProfiles();  // hf2750, fm-voice, fm-data, sdr-25, sdr-50, sdr-100
// True when the profile is an SDR one (complex baseband: the stick's IQ).
bool speedxProfileIsIq(const std::string& name);

// One burst heard.
struct SpeedxBurstInfo {
    SpeedxBurstInfo();
    double time;               // when it ended: seconds of input since reset(), or Unix after setTimestamp()
    bool floor;                // a floor burst (F0-F4), else OFDM
    bool headerOk;             // its header's CRC held (else nothing more is known)
    bool isShort;              // a short burst (12 bytes: an ACK or a control message)
    bool shortOk;              // ... and its CRC held
    int level;                 // the header's level (2-14, or 0-4 for floor bursts)
    std::string levelName;     // "16QAM 1/2", "F2 BPSK 1/16" ...
    int kind;                  // 0 data, 1 ACK, 2 broadcast, 3 control (flags bits 0-1)
    bool increment;            // flag kIncrement: IR-HARQ increments first
    unsigned source, destination;  // 12-bit station hashes (0xFFF: everyone)
    int codewords, codewordsOk;    // in the header / whose CRC-32 held (after increments)
    double snrDb, offsetHz;
    std::vector<std::uint8_t> shortData;  // the 12 bytes (shortOk)
    std::string what;          // the line's detail: "ACK next 12, 5 more", "CALL N0CALL session 37" ...
};

// One datagram rebuilt from the link (or a broadcast's entry).
struct SpeedxDatagram {
    SpeedxDatagram() : time(0), source(0), destination(0), broadcast(false), ax25(false) {}
    double time;
    unsigned source, destination;
    bool broadcast;
    std::vector<std::uint8_t> bytes;
    bool ax25;                 // the bytes parse as an AX.25 frame (as a KISS client sends)
    std::string text;          // the AX.25 monitor line (+ APRS), else the printable bytes
};

// A station heard.
struct SpeedxStation {
    SpeedxStation() : hash(0), bursts(0), lastHeard(0), snrDb(0) {}
    unsigned hash;
    std::string callsign;      // from its CALL / ACCEPT ("" until heard)
    unsigned bursts;
    double lastHeard, snrDb;
};

// A SpeedX conversation made by SpeedX's own link engines (sxlink::Engine,
// HF-2750), for tests and the demo band: station `a` sends `ab` to `b`,
// `b` sends `ba` to `a`, `a` broadcasts `broadcast` (if not empty), then
// `a` closes the session (BYE).  Each burst either engine sends is rendered
// (sxlink::Phy) onto one track of 48 kHz audio at the time it is sent; the
// other engine hears it perfectly, as if at `snrDb` (its rate choice).
// floor: the engines start at the floor level F4 as SpeedX does by default
// (CALLs and broadcasts as floor bursts); false: at the first OFDM level
// (OFDM bursts only: much less work for a receiver, used by the demo).
struct SpeedxConversation {
    SpeedxConversation() : bursts(0), seconds(0), delivered(false) {}
    std::vector<float> audio;   // 48 kHz, peak about 0.5; silence before, between and after
    unsigned bursts;
    double seconds;
    bool delivered;             // every datagram reached the other engine
    std::vector<std::vector<std::uint8_t> > gotByB, gotByA;  // what the engines delivered
};
SpeedxConversation speedxConversation(const std::string& a, const std::string& b, const std::vector<std::vector<std::uint8_t> >& ab,
                                      const std::vector<std::vector<std::uint8_t> >& ba, const std::vector<std::uint8_t>& broadcast,
                                      double snrDb = 15, unsigned seed = 1, bool floor = true);

class SpeedxDecoder : public Decoder {
public:
    SpeedxDecoder();
    ~SpeedxDecoder();

    Kind kind() const { return Kind::SpeedX; }
    void reset();                          // forgets the stations, streams and what was heard
    // Audio profiles: the receiver's demodulated sound (USB for HF-2750, the
    // FM radio's audio for fm-voice / fm-data), any rate from 8 kHz.
    void process(const float* audio, std::size_t n, double rate);
    // SDR profiles: the stick's IQ; the dial is the SpeedX station's
    // frequency (its band lies above it: e.g. +2 to +26.8 kHz for sdr-25).
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    bool wantsIq() const;
    // Its input (D48): an audio profile the receiver's sound (NFM above
    // 30 MHz, USB below); an SDR profile IQ at the profile's rate r_p, the
    // band dial .. dial + r_p/2 centred (channel dial + r_p/4, r_p/2 wide).
    InputSpec input(double dialHz) const;
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const;
    void setTimestamp(double unixSeconds);

    // --- settings (kept by reset(); a new profile starts the receiver again) ---
    // "hf2750" (default), "fm-voice", "fm-data", "sdr-25", "sdr-50", "sdr-100";
    // false (nothing changed) for an unknown name.
    bool setProfile(const std::string& name);
    std::string profile() const;
    // Look for floor bursts too (HF-2750 only; default on).
    void setFloor(bool on);
    // Text: each datagram's bytes in hex too (default off); every burst
    // (default) or only datagrams and control messages.
    void setHexDump(bool on) { hex_ = on; }
    void setBurstLines(bool on) { burstLines_ = on; }

    // --- results ---
    void takeBursts(std::vector<SpeedxBurstInfo>& out);
    void takeDatagrams(std::vector<SpeedxDatagram>& out);
    std::vector<SpeedxStation> stations() const;
    // "N0CALL" or "#A3F" (the hash) for a station.
    std::string stationName(unsigned hash) const;
    unsigned burstCount() const;
    unsigned datagramCount() const;

    // --- the receiver's thread ---
    // SpeedX's receiver can take seconds over one burst (a floor burst's
    // search), so by default it runs on a thread of its own: process() /
    // processIq() only queue the samples (at most 30 s; older ones are
    // dropped, see secondsBehind()) and results appear when it gets there.
    // false: everything on the caller's thread (process() returns when done).
    void setThreaded(bool on);
    // Waits until every sample given so far has been through the receiver.
    void finish();
    // How far the receiver is behind the samples given (queued + dropped), s.
    double secondsBehind() const;

private:
    struct Impl;
    SpeedxDecoder(const SpeedxDecoder&);
    SpeedxDecoder& operator=(const SpeedxDecoder&);
    void push(const float* x, std::size_t n);  // the profile's form, at its rate
    void work(const float* x, std::size_t n);  // ... through the receiver (the worker)
    std::string nameOf(unsigned hash) const;   // (with the lock held)
    std::unique_ptr<Impl> impl_;
    bool hex_, burstLines_;
    unsigned bursts_, datagrams_;
};

}  // namespace dec

#endif
