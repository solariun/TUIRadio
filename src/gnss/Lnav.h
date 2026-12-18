// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Lnav.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  The legacy navigation message (LNAV, IS-GPS-200 section 20.3), both ways:
//    - lnavParity(): the (32,26) Hamming check of one 30-bit word, with the
//      last two bits of the word before (D29*, D30*);
//    - LnavDecoder: hard bits in (one per 20 ms, with the code epoch each
//      started on), subframes out: finds the preamble 10001011 in either
//      polarity, accepts a subframe only when all ten words pass parity;
//    - decodeEphemeris / decodeAlmanac / decodeIonoUtc: the fields of
//      subframes 1-3, the almanac pages, page 18; every field range-checked
//      (over-the-air data is hostile, spec D31): a page out of range is
//      refused whole;
//    - the encoders (lnavEncodeWord, encodeSubframe*): the same message
//      built from values, for the simulator and the tests.
//
//  How it fits in
//  --------------
//  A tracking channel feeds LnavDecoder; the receiver hands its subframes
//  to an EphemerisAssembler per satellite and to the almanac / iono / UTC
//  tables.  The simulator encodes with the same layout.
//
//  Contributing
//  ------------
//  Field positions are 1-based bit numbers within a word's 24 data bits,
//  as IS-GPS-200 Figures 20-1 / 20-2 give them.  Fuzzed in
//  tests/test_security_decoders.cpp; round trips in tests/test_gnss.cpp.
// ============================================================================
#ifndef TUIRADIO_GNSS_LNAV_H
#define TUIRADIO_GNSS_LNAV_H

#include <cstdint>
#include <deque>

#include "gnss/Gnss.h"

namespace gnss {

// ---- words
// `word` holds D1..D30 in its low 30 bits (D1 the most significant).  True
// and data24 = the 24 source data bits (d1 the MSB) when the parity holds.
bool lnavParity(std::uint32_t word, bool d29Star, bool d30Star, std::uint32_t& data24);
// The 30 transmitted bits of `data24` after a word ending in D29*, D30*.
std::uint32_t lnavEncodeWord(std::uint32_t data24, bool d29Star, bool d30Star);
// Words 2 and 10: data bits 23-24 chosen so the word ends in D29 = D30 = 0.
std::uint32_t lnavEncodeWordZeroTail(std::uint32_t data24, bool d29Star, bool d30Star);

const std::uint32_t kLnavPreamble = 0x8B;  // 10001011
const int kSvIdIonoUtc = 56;               // subframe 4 page 18
const int kSvIdHealth = 51;                // subframe 5 page 25
const int kSvIdDummy = 57;

// One subframe: its ten words' data bits (the TLM and HOW included).
struct LnavSubframe {
    LnavSubframe();
    int id;               // 1..5 (HOW)
    long towCount;        // HOW: GPS time of the NEXT subframe's start, 6-s units
    std::uint32_t data[kWordsPerSubframe];
    long long msStart;    // the code epoch its first bit started on
};
// The SV ID of subframe 4 / 5 (word 3 bits 3-8).
int lnavSvId(const LnavSubframe& sf);

class LnavDecoder {
public:
    LnavDecoder();
    void reset();
    // One bit as received (true = 1), whose first code epoch is msIndex.
    void push(bool bit, long long msIndex);
    // The next decoded subframe, oldest first.
    bool take(LnavSubframe& sf);
    bool synced() const { return synced_; }
    unsigned parityFailures() const { return parityFailures_; }
    unsigned subframes() const { return subframes_; }

private:
    bool tryAt(std::size_t start, LnavSubframe& sf) const;
    std::deque<std::uint8_t> bits_;
    std::deque<long long> ms_;
    std::deque<LnavSubframe> out_;
    bool synced_;
    std::size_t next_;
    int misses_;
    unsigned parityFailures_, subframes_;
};

// ---- fields
// Ephemeris from subframes 1, 2, 3 (any order in the array is refused: sf[0]
// must be subframe 1 ...).  False when a field is out of range or the issues
// of data disagree.  `weekHint`: a full week number near now (0: keep the
// 10-bit week).
bool decodeEphemeris(int prn, const LnavSubframe sf[3], int weekHint, Ephemeris& eph);
// An almanac page (SV ID 1..32 in subframe 4 or 5).
bool decodeAlmanac(const LnavSubframe& sf, int weekHint, Almanac& alm);
// Subframe 4 page 18.
bool decodeIonoUtc(const LnavSubframe& sf, Iono& iono, Utc& utc);
// The 10-bit week of subframe 1.
int lnavWeek(const LnavSubframe& sf1);
// A 10-bit (or 8-bit, modulus 256) week resolved to the full week nearest weekHint.
int resolveWeek(int truncated, int modulus, int weekHint);

// Collects subframes 1-3 of one satellite until they agree.
class EphemerisAssembler {
public:
    EphemerisAssembler();
    void reset();
    // True and eph filled when this subframe completes a consistent set.
    bool add(int prn, const LnavSubframe& sf, int weekHint, Ephemeris& eph);
    unsigned refused() const { return refused_; }

private:
    LnavSubframe sf_[3];
    bool have_[3];
    unsigned refused_;
};

// ---- encoders (simulator, tests)
// The ten data words of a subframe: TLM, HOW (towCount = next subframe's
// start / 6, id) and the eight data words given (words 3..10, data bits).
void lnavFrame(int id, long towCount, const std::uint32_t words3to10[8], LnavSubframe& sf);
// Subframes 1, 2, 3 of an ephemeris (data words 3..10 of each).  False when
// a value does not fit its field.
bool encodeEphemeris(const Ephemeris& eph, std::uint32_t sf1[8], std::uint32_t sf2[8], std::uint32_t sf3[8]);
bool encodeAlmanac(const Almanac& alm, std::uint32_t words[8]);
bool encodeIonoUtc(const Iono& iono, const Utc& utc, std::uint32_t words[8]);
// A page with nothing for this receiver (SV ID 57, alternating bits).
void encodeDummyPage(std::uint32_t words[8]);
// The 300 transmitted bits of a subframe (D29* = D30* = 0 before it, as
// after every word 10), bit 0 first.
void lnavSubframeBits(const LnavSubframe& sf, std::uint8_t bits[kSubframeBits]);

}  // namespace gnss

#endif
