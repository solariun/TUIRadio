// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Adsb.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  Mode S / ADS-B receiver on 1090 MHz (Kind::Adsb): aircraft replies and
//  extended squitters decoded from the stick's IQ samples, an aircraft
//  table with positions, tracks and trails:
//
//      #include "decoders/Adsb.h"
//      dec::AdsbDecoder adsb;
//      adsb.setHome(52.30, 4.76);                 // the receiver (optional)
//      // the stick centred on 1090 MHz at 2 or 2.4 MS/s (any rate >= 2 MS/s):
//      adsb.processIq(iq, n, 2.4e6, 1090e6, 1090e6);
//      std::vector<dec::AdsbAircraft> a = adsb.aircraft();   // the table
//      std::vector<dec::ModeSMessage> m; adsb.takeMessages(m); // each frame
//      std::string t; adsb.takeText(t);           // events: new aircraft,
//                                                 // callsigns, squawks, ...
//
//  Messages decoded (ICAO Annex 10 Vol. IV; RTCA DO-260B):
//    DF0/16  short / long air-air surveillance: altitude
//    DF4/20  surveillance altitude reply (DF20 Comm-B: BDS 2,0 callsign)
//    DF5/21  surveillance identity reply: the squawk (DF21 Comm-B as DF20)
//    DF11    all-call reply: the address, capability
//    DF17/18 extended squitter (ADS-B, TIS-B/ADS-R): identification and
//            category (TC 1-4), surface position (5-8), airborne position
//            with barometric (9-18) or GNSS height (20-22), velocity (19:
//            ground speed or air speed and heading, vertical rate), aircraft
//            status (28: emergency and squawk), target state (29: selected
//            altitude, heading), operational status (31: version)
//  Positions: CPR global decoding from an even and an odd frame less than
//  10 s apart, then local decoding from the aircraft's last position; with
//  setHome(), a single frame is decoded locally from the receiver (valid
//  within 180 NM, about the horizon of any 1090 MHz receiver).  Altitudes:
//  25 ft steps (Q bit) and Gillham (Mode C) 100 ft steps.  CRC-24 with
//  one-bit error correction on DF11/17/18; the address-parity replies
//  (DF0/4/5/16/20/21) are kept only from aircraft heard in DF11/17/18.
//
//  Tuning (what the radio must deliver)
//  ------------------------------------
//  Complex IQ (any scale) at 2 MS/s or more with the stick centred on
//  1090 MHz (planDecoder centres it: the 1 us pulses spread about 1 MHz
//  each side).  2 MS/s gives two samples a bit, as dump1090; other rates
//  (2.048, 2.4, 2.56, 3.2 MS/s on an RTL-SDR, 2-20 MS/s on a HackRF) are
//  read by integrating each half bit over the samples it covers (a
//  fraction of a sample at its edges), with the frame's start tried at
//  steps of at most 1/6 us (three phases a sample at 2-2.9 MS/s), the
//  best-timed first; rates of 8 MS/s and above are first summed down to
//  4-8 MS/s.  `dialHz`
//  is not needed.
//
//  How it works
//  ------------
//  |IQ| per sample, a running prefix sum; at every phase step, a preamble
//  test (pulses at 0, 1, 3.5, 4.5 us, quiet 1.5-3.5 and 5-7.5 us, well
//  above the block's noise), the phases that pass ranked by how dark the
//  two short gaps (0.5-1, 4-4.5 us) are, then 56 or 112 bits (by the DF)
//  sliced by comparing the energy of each bit's two halves, CRC-24
//  (generator 0xFFF409); a bit is mended only when no phase gives a clean
//  frame.  The message parsing follows "The 1090 MHz
//  Riddle" (Junzi Sun, TU Delft, 2021, CC BY-SA), whose worked examples are
//  this decoder's test vectors (tests/test_decoders_adsb.cpp).  Written for
//  TUIRadio; not a port.
//
//  How it fits in
//  --------------
//  Implements dec::Decoder (Decoder.h): wantsIq() is true, call processIq().
//  AdsbEncoders.h builds frames and synthesises their IQ (tests, demo).
//  Standard library only.  Everything a frame says is hostile: callsigns
//  are A-Z 0-9 space by construction, every table is bounded.
//
//  Contributing
//  ------------
//  No allocation per sample; strict C++11.  Run tests/test_decoders_adsb.cpp.
// ============================================================================
#ifndef TUIRADIO_DECODERS_ADSB_H
#define TUIRADIO_DECODERS_ADSB_H

#include "Decoder.h"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dec {

// Where to tune for ADS-B (Hz).
const double kAdsbFrequency = 1090e6;

// Numbers a message did not give are NaN: test them with adsbHas().
inline bool adsbHas(double v) { return v == v; }

// ---------------------------------------------------------------------------
// The bits.
// ---------------------------------------------------------------------------
// The CRC-24 remainder of `bits` bits of `msg` (MSB first) over all but its
// last 24 bits, XORed with those 24 bits: 0 for a good DF11/17/18 frame; the
// aircraft's address for DF0/4/5/16/20/21 (address/parity).
std::uint32_t modesCrc(const std::uint8_t* msg, int bits);
// The CRC-24 of `bits` bits (the parity a transmitter appends).
std::uint32_t modesChecksum(const std::uint8_t* msg, int bits);
// The length of a message by its downlink format: 56 or 112 bits.
int modesBits(int df);
// Mends one wrong bit of a 112-bit DF17/18 (or a 56-bit DF11) message in
// place when its remainder points at one (never in the first 5 bits, the DF).
// Returns the bit fixed (0-based) or -1.
int modesFixOneBit(std::uint8_t* msg, int bits);

// Altitude fields: the 13-bit AC field (DF0/4/16/20) and the 12-bit
// field of an airborne position (TC 9-18).  Feet; NaN when not available
// (0, metres, an invalid Gillham code).
double modesAltitude13(unsigned ac13);
double modesAltitude12(unsigned ac12);
// The squawk of a 13-bit identity field (DF5/21, TC 28) as its four octal
// digits read as a decimal number (7700 = 7700).
int modesSquawk(unsigned id13);
// The 100-ft Gillham (Mode C) altitude of a Mode A-style code given as
// 0xABCD (each nibble an octal digit, bits A4 A2 A1 B4 ... D1): hundreds of
// feet, or -9999 when the code is not an altitude.
int modesGillham(unsigned modeA);

// CPR (compact position reporting): NL(lat), the number of longitude zones.
int cprNL(double lat);
// Global airborne decoding from an even (fEven = 0) and odd frame (17-bit
// latitude and longitude); `oddNewest` picks which one's position is
// returned.  False when the two lie in different longitude zone counts.
bool cprGlobal(int latEven, int lonEven, int latOdd, int lonOdd, bool oddNewest, double& lat, double& lon);
// Local decoding of one frame (odd = 1) from a reference position within
// 180 NM (airborne) or 45 NM (surface = true).
void cprLocal(int latCpr, int lonCpr, int odd, double refLat, double refLon, bool surface, double& lat, double& lon);
// Encodes a position as 17-bit CPR (odd = 0/1; surface: the 19-bit form's
// low 17 bits), for the encoders and tests.
void cprEncode(double lat, double lon, int odd, bool surface, int& latCpr, int& lonCpr);

// Great-circle distance (km) and initial bearing (degrees) from 1 to 2.
void adsbDistance(double lat1, double lon1, double lat2, double lon2, double& km, double& deg);

// ---------------------------------------------------------------------------
// One message.
// ---------------------------------------------------------------------------
enum class AdsbKind {
    Identification,   // TC 1-4: callsign, category
    SurfacePosition,  // TC 5-8
    AirbornePosition, // TC 9-18, 20-22
    Velocity,         // TC 19
    Status,           // TC 28: emergency, squawk
    TargetState,      // TC 29
    Operational,      // TC 31
    Altitude,         // DF0/4/16/20: an altitude reply
    Identity,         // DF5/21: a squawk
    AllCall,          // DF11
    Other             // anything else (the bits are kept)
};
const char* adsbKindName(AdsbKind k);

struct ModeSMessage {
    ModeSMessage();
    int df;                    // downlink format 0..24
    int bits;                  // 56 or 112
    std::uint8_t bytes[14];    // MSB first
    std::uint32_t icao;        // 24-bit address
    bool crcOk;                // parity held (or, address/parity: a known aircraft)
    int fixedBit;              // a bit mended (-1 none)
    double time;               // seconds of IQ since reset(), or Unix seconds after setTimestamp()
    double signalDb;           // the pulses' power over the block's noise, dB
    AdsbKind kind;
    int tc;                    // DF17/18 type code (0 otherwise)
    int capability;            // CA (DF11/17), CF (DF18), FS (DF4/5/20/21)
    // results (NaN / empty / -1 when not in this message)
    std::string callsign;      // up to 8, trailing spaces dropped
    int category;              // TC 1-4: the emitter category set and number (e.g. 0xA3), -1 none
    double altitudeFt;         // barometric
    double gnssAltitudeFt;     // TC 20-22 (feet)
    bool onGround;             // TC 5-8, or the flight status says so
    int cprOdd;                // 0 even, 1 odd, -1 not a position
    int cprLat, cprLon;        // the raw 17-bit CPR values
    double lat, lon;           // as decoded when the message arrived (NaN until known)
    double groundSpeedKt, trackDeg;      // TC 19 subtypes 1-2, TC 5-8
    double airspeedKt, headingDeg;       // TC 19 subtypes 3-4 (heading NaN when not given)
    bool trueAirspeed;
    double verticalRateFpm;    // + climbing
    bool verticalRateGnss;     // the rate is GNSS (else barometric)
    int squawk;                // -1 none
    int emergency;             // TC 28: 0 none, 1 general, 2 medical, 3 fuel, 4 no comms, 5 unlawful, 6 downed, -1 n/a
    double selectedAltitudeFt; // TC 29
    int adsbVersion;           // TC 31: 0, 1, 2 (-1 n/a)
    // The message as dump1090's raw ("AVR") line: "*8D4840D6202CC371C32CE0576098;"
    std::string avr() const;
};

// Parses a message's fields (ICAO, kind, results; not crcOk / time / lat /
// lon).  False when the DF is not one of those this decoder reads.
bool modesParse(const std::uint8_t* bytes, int bits, ModeSMessage& out);
// A readable line for a message ("4840D6 KLM1023 ident, category A0").
std::string modesDescribe(const ModeSMessage& m);

// ---------------------------------------------------------------------------
// One aircraft in the table.
// ---------------------------------------------------------------------------
struct AdsbTrackPoint {
    double lat, lon, altitudeFt, time;
};

struct AdsbAircraft {
    AdsbAircraft();
    std::uint32_t icao;
    std::string callsign;
    int category;              // -1 unknown
    int squawk;                // -1 unknown
    int emergency;             // 0 none (TC 28), or squawk 7500/7600/7700 seen (5 / 4 / 1)
    double altitudeFt, gnssAltitudeFt;
    double groundSpeedKt, trackDeg, airspeedKt, headingDeg, verticalRateFpm;
    bool onGround;
    double lat, lon;           // NaN until known
    double positionTime;       // when the position was last updated
    bool positionFromHome;     // the first fix came from the receiver (local decoding)
    double firstSeen, lastSeen;
    unsigned messages;
    double signalDb;           // of the last message
    int adsbVersion;
    bool adsb;                 // heard in DF17/18 (else Mode S only)
    std::vector<AdsbTrackPoint> trail;   // oldest first, at most AdsbDecoder::setTrailLength()
    double distanceKm, bearingDeg;       // from setHome() (NaN otherwise)
    // The direction the aircraft points: the track, else the heading (NaN unknown).
    double direction() const;
    // "KLM1023" or the address "4840D6".
    std::string name() const;
};
// "4840D6".
std::string adsbIcaoText(std::uint32_t icao);
// "Light", "Small", "Large", "High vortex", "Heavy", "High perf.",
// "Rotorcraft", "Glider", "Balloon", "Parachutist", "Ultralight", "UAV",
// "Space", "Emergency vehicle", "Service vehicle", "Obstacle", "" (none).
const char* adsbCategoryName(int category);
// "general emergency", "medical", "minimum fuel", "no communications",
// "unlawful interference", "downed aircraft", "" (0 / unknown).
const char* adsbEmergencyName(int emergency);

// ---------------------------------------------------------------------------
// The decoder (Kind::Adsb).
// ---------------------------------------------------------------------------
class AdsbDecoder : public Decoder {
public:
    AdsbDecoder();
    ~AdsbDecoder();

    Kind kind() const { return Kind::Adsb; }
    void reset();                          // forgets the aircraft too
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    // iq at `rate` (>= 2 MS/s; below that nothing is decoded and status()
    // says so); centerHz and dialHz are not used.
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    // The computer's clock (Unix seconds) at the first sample of the next
    // processIq(); times are then Unix seconds.
    void setTimestamp(double unixSeconds);

    // --- settings (kept by reset()) ---
    // The receiver's position: distances, bearings, and local CPR decoding
    // of an aircraft's first position frame (see setLocalFromHome).
    void setHome(double lat, double lon);
    void clearHome();
    bool home(double& lat, double& lon) const;
    // Decode a single position frame from the receiver's position when no
    // even/odd pair is there yet (default true; needs setHome()).
    void setLocalFromHome(bool on) { localFromHome_ = on; }
    // Text: every message's line (true), or only events (default false: a
    // new aircraft, a callsign, a squawk or emergency, a first position).
    void setAllMessagesInText(bool on) { allInText_ = on; }
    // Text: each message's raw AVR line too ("*8D...;", default false).
    void setRawInText(bool on) { rawInText_ = on; }
    // Fix one bad bit in DF11/17/18 frames (default true).
    void setFixErrors(bool on) { fixErrors_ = on; }
    // Preamble threshold: how far (dB) the pulses must stand above the
    // block's noise (default 6; lower finds weaker frames and more noise).
    void setThresholdDb(double db);
    // An aircraft not heard for this long leaves the table (default 300 s).
    void setForgetSeconds(double s) { forgetSeconds_ = s > 10 ? s : 10; }
    // Positions kept per aircraft (default 400).
    void setTrailLength(std::size_t n) { trailLength_ = n; }
    // How many aircraft the table keeps (default 2000; the least recently
    // heard go first) and how many messages messages() keeps (500).
    void setMaxAircraft(std::size_t n) { maxAircraft_ = n ? n : 1; }
    void setMaxMessages(std::size_t n) { maxMessages_ = n; }

    // --- results ---
    // The table: the most recently heard first.
    std::vector<AdsbAircraft> aircraft() const;
    bool aircraft(std::uint32_t icao, AdsbAircraft& out) const;
    void clearAircraft();
    // The last messages (oldest first) / those since the last call.
    std::vector<ModeSMessage> messages() const;
    void takeMessages(std::vector<ModeSMessage>& out);
    // Counts since reset(): frames with good parity, preambles tried,
    // frames with a bit mended.
    unsigned messageCount() const { return count_; }
    unsigned preambleCount() const { return preambles_; }
    unsigned fixedCount() const { return fixed_; }
    // Messages per second over the last few seconds.
    double messageRate() const { return rate_; }
    // The time base (the last sample decoded): seconds since reset() or Unix.
    double now() const { return now_; }
    // Feed one message as bytes (from another receiver, a file of AVR lines,
    // a test): checked, parsed and put in the table as if heard at `time`.
    // False when its parity fails (and it cannot be mended).
    bool feed(const std::uint8_t* bytes, int bits, double time, double signalDb = 0);
    // The same from an AVR line ("*8D...;" or "8D..." in hex).
    bool feedAvr(const std::string& line, double time);

private:
    struct Impl;
    AdsbDecoder(const AdsbDecoder&);
    AdsbDecoder& operator=(const AdsbDecoder&);
    void demodulate(double t0);
    bool accept(ModeSMessage& m, bool mend);
    void update(ModeSMessage& m);
    void forget();

    std::unique_ptr<Impl> impl_;
    bool haveHome_, localFromHome_, allInText_, rawInText_, fixErrors_;
    double homeLat_, homeLon_;
    double thresholdDb_, forgetSeconds_;
    std::size_t trailLength_, maxAircraft_, maxMessages_;
    unsigned count_, preambles_, fixed_;
    double rate_, now_;
    std::string text_;
};

}  // namespace dec

#endif
