// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraOptions.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  Every setting of the VARA HF decoder, in one struct, with the parsing
//  and checking of their text forms (the command line, the settings file
//  and the Settings panel all go through it):
//
//    levels      which levels to look for (1-17)            "1,2,3" / "1-17"
//    bandwidths  which tables (500, 2300, 2750 Hz)           "500,2300,2750"
//    seeds       the table and whitening generator states,
//                to skip learning them from the air         "c04586,007286"
//    receiver    OFDM frames plain demodulation cannot read:
//                give up (plain), retry with the trellis
//                demodulator (trellis), or let it exchange
//                beliefs with the decoder (loop, default)
//    control     look for control frames, CQ callsign frames, Morse and
//                the tuning tone (default on)
//    window      live: seconds of audio examined at a time (default 8;
//                a look every quarter of it, at least every 2 s)
//    phrases     the text-compression phrase list file (default: in the
//                settings folder, learned once from the lesson recording)
//    lessons     the lesson recording the phrase list is learned from
//    raw         also show every frame's bytes and every control frame's tones
//    brief       one line per frame, without its contents
//    saveFolder  write what was received there: each connected
//                transmission's data, files sent in it, the broadcasts
//    threads     cores for the seed and control searches (0 = all)
//
//  How it fits in
//  --------------
//  The options of vara-by-ear's command line (MIT), with TUIRadio's names.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARAOPTIONS_H
#define TUIRADIO_DECODERS_VARA_VARAOPTIONS_H

#include <cstdint>
#include <string>
#include <vector>

namespace dec {
namespace vara {

struct VaraOptions {
    VaraOptions();
    std::vector<int> levels;      // ascending, 1..17
    std::vector<int> bandwidths;  // 500, 2300, 2750
    bool haveSeeds;
    std::uint32_t tableSeed, whiteSeed;
    std::string receiver;         // "plain", "trellis", "loop"
    bool control;
    double window;                // seconds, 6..60
    std::string phrases;          // file ("" = the default place)
    std::string lessons;          // file ("" = the copy shipped with TUIRadio)
    bool raw, brief;
    std::string saveFolder;       // "" = do not save
    int threads;                  // 0 = every core

    bool wants(int bandwidth, int level) const;  // bandwidth and level both asked for
};

// The text forms; false + error (what is wrong, in words) when not valid.
bool parseLevels(const std::string& text, std::vector<int>& out, std::string& error);       // "1,2,5-9"
bool parseBandwidths(const std::string& text, std::vector<int>& out, std::string& error);   // "500,2300"
bool parseSeeds(const std::string& text, std::uint32_t& table, std::uint32_t& white, std::string& error);  // "c04586,007286"
bool parseReceiver(const std::string& text, std::string& out, std::string& error);          // plain / trellis / loop
std::string formatLevels(const std::vector<int>& levels);          // "1-17", "1,2,5-9"
std::string formatBandwidths(const std::vector<int>& bandwidths);  // "500,2300,2750"
std::string formatSeeds(std::uint32_t table, std::uint32_t white); // "c04586,007286"
// The whole set, checked together (e.g. some asked level exists at some
// asked bandwidth, unless control frames are on).
bool checkOptions(const VaraOptions& o, std::string& error);

}  // namespace vara
}  // namespace dec

#endif
