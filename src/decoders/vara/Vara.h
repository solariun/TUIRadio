// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/Vara.h
//  Layer:  Decoders (VARA HF) - the public side
//
//  What this file does
//  -------------------
//  The VARA HF receiver as the program uses it:
//    decodeAll()      everything in one stretch of 48 kHz USB audio (the
//                     signal centred on 1500 Hz): data frames of every
//                     level asked for, callsign frames, control frames,
//                     Morse identification, the tuning tone; then the
//                     broadcasts, messages and files they carry;
//    decodeRecording() a whole recording (WAV or FLAC, any rate): the seeds
//                     learned unless given, then decodeAll(), then the
//                     transmissions and the files saved when asked;
//    VaraDecoder      the live decoder (dec::Decoder): it examines the last
//                     `window` seconds every half window on a worker thread
//                     of its own, learns the seeds from the first tone-shift
//                     frames it hears, and reports each thing once;
//    VaraView         what the decoder panel draws, published as an
//                     immutable snapshot (timeline, frames with their tone
//                     traces and constellations, the seed search, the last
//                     look's spectrogram).
//  docs/VARA-HF.md describes the protocol; VaraOptions.h every setting.
//
//  How it fits in
//  --------------
//  A C++11 port of vara-by-ear (github.com/whatthebaud/vara-by-ear, MIT):
//  VaraCore (generator, tables, code), VaraFsk (tone-shift levels, seeds),
//  VaraPsk / VaraOfdm (PSK and OFDM levels), VaraControl (control frames,
//  Morse, tuning tone), VaraPayload (what frames carry), VaraPhrases (the
//  text-compression phrase list, learned from a lesson recording).
//
//  Threading
//  ---------
//  decodeAll and decodeRecording are pure (any thread).  VaraDecoder's
//  process/takeText/status run on the program's decoder thread; the heavy
//  looks run on its own worker; view() may be called from any thread.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARA_H
#define TUIRADIO_DECODERS_VARA_VARA_H

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../Decoder.h"
#include "VaraOptions.h"
#include "VaraTypes.h"

namespace dec {
namespace vara {

class Phrases;

// ---- what the panel draws ---------------------------------------------------
struct VaraView {
    VaraView() : seedsKnown(false), tableSeed(0), whiteSeed(0), seedLevel(0), looks(0), behind(false), heardSeconds(0),
                 spectrumFirstHz(0), spectrumBinHz(0), spectrumStepSeconds(0), spectrumColumns(0) {}
    bool seedsKnown;
    std::uint32_t tableSeed, whiteSeed;
    std::string state;               // "learning the seeds", "listening" ...
    std::vector<int> seedHits;       // the last seed search: 65,536 candidates' pilot agreement (empty: none)
    int seedLevel;                   // the level that search used
    std::vector<Event> events;       // everything reported, oldest first (at most kMaxEvents)
    unsigned looks;                  // looks made
    bool behind;                     // the last look took longer than the audio it covered
    double heardSeconds;             // audio heard so far (event times are on this clock)
    // The last look's spectrogram, 0-3 kHz: rows of `spectrumColumns`
    // values (dB), one row per spectrumStepSeconds, the last row = now.
    std::vector<float> spectrum;
    double spectrumFirstHz, spectrumBinHz, spectrumStepSeconds;
    int spectrumColumns;
    static const std::size_t kMaxEvents = 400;
};

// ---- one stretch ------------------------------------------------------------
// The events in x (48 kHz), times in seconds from x's start.  progress, when
// given, is told each stage ("500 Hz level 7, OFDM" ...).
std::vector<Event> decodeAll(const Audio& x, const VaraOptions& options, std::uint32_t tableSeed, std::uint32_t whiteSeed,
                             const Phrases* phrases, std::function<void(const std::string&)> progress = std::function<void(const std::string&)>());

// ---- a recording ------------------------------------------------------------
// The whole of a WAV or FLAC file, its lines written to say() as the
// original prints them (seed learning, each event, the transmissions, the
// files saved, the totals).  false + error when the file cannot be read or
// the seeds cannot be learned.
bool decodeRecording(const std::string& path, const VaraOptions& options, std::function<void(const std::string&)> say,
                     std::string& error);

// ---- the phrase list --------------------------------------------------------
// The text-compression phrases the decoders use: loaded from options.phrases
// (or the settings folder's vara-phrases.bin), else learned once from the
// lesson recording (options.lessons, or the copy shipped with TUIRadio) and
// saved.  Null when none is available (compressed text then shows as bytes).
std::shared_ptr<const Phrases> phrasesFor(const VaraOptions& options, std::function<void(const std::string&)> say,
                                          const std::string& settingsFolder);

// learn_phrases' frames_in(): the 2300 Hz OFDM frames (levels 10-14) of a
// lesson recording at 48 kHz, in order (its seeds learned from it).
bool lessonFramesFrom(const Audio& recording, std::vector<std::vector<std::uint8_t> >& frames,
                      std::function<void(const std::string&)> say, std::string& error);

// A file shipped with TUIRadio in data/vara ("lessons.flac", "sample.flac"):
// where TUIRADIO_DATA says, beside the program (a build tree), or installed
// (share/tuiradio/vara).  "" when not found.
std::string dataFile(const std::string& name);

// ---- the live decoder ---------------------------------------------------------
class VaraDecoder : public Decoder {
public:
    VaraDecoder();
    ~VaraDecoder();

    // Settings (the decoder thread).  A change of seeds, levels or bandwidths
    // starts the looks again; the rest applies from the next look.
    void setOptions(const VaraOptions& options);
    const VaraOptions& options() const { return options_; }
    // Where the phrase list is kept (the settings folder).
    void setSettingsFolder(const std::string& folder) { settingsFolder_ = folder; }

    Kind kind() const;
    void reset();
    void process(const float* audio, std::size_t n, double rate);
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 1500; }
    // The wall clock of the block about to be processed (event times of day).
    void setTimestamp(double unixSeconds);

    // The panel's snapshot (any thread).
    std::shared_ptr<const VaraView> view() const;
    // True once a frame or a control frame proved a VARA signal (AUTO's
    // confirmation).
    bool confirmed() const;

private:
    VaraDecoder(const VaraDecoder&);
    VaraDecoder& operator=(const VaraDecoder&);
    void worker();
    void look(const Audio& piece, double origin, bool final);

    VaraOptions options_;
    std::string settingsFolder_;
    // decoder thread
    std::vector<float> pending_;      // at 48 kHz
    double rateIn_;
    double heard_;                    // seconds heard
    double clock0_;                   // Unix time of heard_ = 0 (NaN until known)
    double lastTimestamp_;
    // shared with the worker (mutex_)
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<std::pair<Audio, double> > jobs_;  // (audio piece, its start time)
    std::string text_;
    std::shared_ptr<const VaraView> view_;
    bool quit_, confirmed_, busy_;
    unsigned generation_;
    std::thread thread_;
    // worker only
    Audio heard48_;                   // the window being examined
    double keptFrom_;                 // its start time
    std::vector<std::pair<std::string, long> > seen_;  // reported (kind + text, half-seconds) to report once
    bool backlog_;                    // the seeds were just learned: decode what was kept, once
    std::shared_ptr<const Phrases> phrases_;
    bool phrasesTried_;
    std::uint32_t table_, white_;     // the seeds in use (worker)
    bool seeds_;
    VaraOptions workerOptions_;       // a copy the worker reads (taken with each job)
};

}  // namespace vara
}  // namespace dec

#endif
