// ============================================================================
//  VARA-Modem - a sound-card and SDR data modem for amateur radio, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/modem/VaraTx.h
//  Layer:  Modem (VARA HF transmit)
//
//  What this file does
//  -------------------
//  The VARA HF transmitter, the receiver's steps run backwards
//  (docs/VARA-HF.md §5-§8):
//    dataFrame()      payload -> a frame of the level's size: field
//                     (payload, 0x14, marker, zero padding), control byte,
//                     CRC-16/GENIBUS big-endian (§7.3);
//    rawBroadcast()   bytes or 7-bit text -> a broadcast block (§10.3);
//    beaconRecord(), cqRecord()  the chat-program records (§10.4);
//    onAirBits()      frame -> whitening -> turbo code -> channel
//                     interleaver: the level's N on-air bits (§6, §7.1);
//    fskTones()       on-air bits -> the tone bin of every symbol, pilots
//                     included (§5.4, §8.2);
//    fskAudio()       tone bins -> 48 kHz audio: phase-continuous tones,
//                     the frame's ends ramped over 2 ms;
//    pskAudio(), ofdmAudio()  the PSK and OFDM levels (§8.3, §8.4);
//    encodeFrame()    all of it for one level and bandwidth.
//
//  How it fits in
//  --------------
//  Uses the receiver's own tables (decoders/vara/VaraCore: the generator,
//  levels, turbo encoder, whitening, CRC), so what it sends is what the
//  receiver expects; tests/test_tx.cpp decodes every level it sends.  Not
//  known about real VARA (§12.2), so chosen here: the pulse shape (plain
//  tones, no filtering), the amplitude, and no lead-in before the first
//  symbol; PSK uses the receiver's matched filter as its pulse.
// ============================================================================
#ifndef VMODEM_MODEM_VARATX_H
#define VMODEM_MODEM_VARATX_H

#include <cstdint>
#include <string>
#include <vector>

#include "decoders/vara/VaraCore.h"
#include "decoders/vara/VaraTypes.h"

namespace modem {

using dec::vara::Audio;
using dec::vara::Level;

// The seeds every VARA HF station heard so far uses (docs/VARA-HF.md §3).
const std::uint32_t kTableSeed = 0xC04586;
const std::uint32_t kWhiteSeed = 0x007286;

// The control byte's bits (§7.3).
const std::uint8_t kControlFull = 0x01;        // the payload fills the field
const std::uint8_t kControlNextLevel = 0x02;   // the field's last byte is a level offered
const std::uint8_t kControlCompressed = 0x20;  // text-compressed payload

// How many payload bytes a frame of this level carries at most (with the
// terminator and marker: frameBytes - 5; filling the field: frameBytes - 3).
std::size_t payloadCapacity(const Level& level);

// A whole frame (level.frameBytes bytes).  A payload shorter than the field
// gets the 0x14 terminator, `marker` and zero padding; one exactly as long
// as the field is sent "full".  false + error when it does not fit.
bool dataFrame(const Level& level, const std::vector<std::uint8_t>& payload, std::vector<std::uint8_t>& frame,
               std::string& error, std::uint8_t control = 0, std::uint8_t marker = 0);

// A raw broadcast block (command 2): header 0x20 (bytes) or 0x21 (7-bit
// text, packed MSB first, padded to a byte with the complement of the
// last bit).  Text: printable ASCII only.
std::vector<std::uint8_t> rawBroadcast(const std::vector<std::uint8_t>& bytes);
std::vector<std::uint8_t> textBroadcast(const std::string& text);

// The 20-character chat-program records (§10.4): a beacon with its station
// flags (1 EmComm, 2 e-mail gateway, 4 AI gateway, 8 BBS) and a CQ in a
// slot (two characters).  The callsign is upper-cased, at most 7 characters;
// the locator 4 or 6 characters.  "" when they are not valid.
std::string beaconRecord(const std::string& callsign, const std::string& locator, int flags = 0, char rank = '0');
std::string cqRecord(const std::string& callsign, const std::string& locator, const std::string& slot = "00");

// Frame bytes -> the level's N on-air bits (whitened, turbo coded, interleaved).
std::vector<std::uint8_t> onAirBits(const Level& level, const std::vector<std::uint8_t>& frame,
                                    std::uint32_t whiteSeed = kWhiteSeed);

// On-air bits -> the tone bin of each of the level's S - 1 symbols.
std::vector<int> fskTones(const Level& level, const std::vector<std::uint8_t>& bits);

// Tone bins -> audio at 48 kHz (peak `amplitude`), each symbol 16 x sps
// samples, the tone at bin x 3000 / sps Hz.
Audio fskAudio(const Level& level, const std::vector<int>& tones, float amplitude = 0.5f);

// On-air bits -> 48 kHz audio for PSK levels (§8.3: differential PSK per
// carrier with markers and the phase table, the receiver's pulse, carrier
// delays) and OFDM levels (§8.4: 1024-point symbols with a 128-sample
// prefix; PSK cells differential in time, QAM cells against pilots).
// Peak `amplitude`.
Audio pskAudio(const Level& level, const std::vector<std::uint8_t>& bits, std::uint32_t whiteSeed = kWhiteSeed,
               float amplitude = 0.5f);
Audio ofdmAudio(const Level& level, const std::vector<std::uint8_t>& bits, std::uint32_t whiteSeed = kWhiteSeed,
                float amplitude = 0.5f);

// A frame of `bandwidth` (500, 2300, 2750) level `number` as 48 kHz audio
// (centred on 1500 Hz, for USB), any modulation.  false + error for a
// frame of the wrong size.
bool encodeFrame(int bandwidth, int number, const std::vector<std::uint8_t>& frame, Audio& out, std::string& error,
                 float amplitude = 0.5f, std::uint32_t tableSeed = kTableSeed, std::uint32_t whiteSeed = kWhiteSeed);

// ---- control frames (§9) ------------------------------------------------------
// The tone bins (23.4375 Hz grid) of a control codeword drawn from generator
// `state`: format 0 (31 symbols, 1 tone), 1 (15, 1) or 2 (7, 2 tones); tone
// family 1 (500 Hz sessions), 2 (2300) or 3 (2750).  Empty when not valid.
std::vector<std::vector<int> > controlCodeword(std::uint32_t state, int format, int family);
// A codeword as 48 kHz audio: 2048-sample symbols, phase-continuous tones.
Audio controlAudio(const std::vector<std::vector<int> >& codeword, float amplitude = 0.5f);
// The fixed broadcast announcement every station sends before a broadcast
// block (format 0, family 1, state 0x343BD0; §9.9).
const std::uint32_t kBroadcastAnnouncement = 0x343BD0;

// A whole broadcast as sent on air: the announcement, a 40 ms pause, then
// the block in a 500 Hz level 1, 2 or 4 frame (the smallest it fits unless
// `level` is given).  false + error when it does not fit.
bool broadcastAudio(const std::vector<std::uint8_t>& block, Audio& out, std::string& error, int level = 0,
                    float amplitude = 0.5f);

// The level object for (bandwidth, number), or null when there is none.
const Level* levelOf(int bandwidth, int number, std::uint32_t tableSeed = kTableSeed);

}  // namespace modem

#endif
