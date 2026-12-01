// ============================================================================
//  VARA-Modem - a sound-card and SDR data modem for amateur radio, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/modem/LiveReceiver.h
//  Layer:  Modem (VARA HF live receive)
//
//  What this file does
//  -------------------
//  modem::LiveReceiver decodes VARA HF from a live audio stream (USB audio,
//  the signal centred on 1500 Hz) with little delay:
//    - push() takes blocks of audio from any thread (a sound card's
//      callback, an SDR's demodulator); 48 kHz, or any rate (resampled);
//    - a worker of its own examines the last `window` seconds every `hop`
//      seconds (default 8 and 2: one look costs about 0.6 s at 500 Hz and
//      1.2 s for all three bandwidths on a 2024 laptop);
//    - each data frame, callsign frame, control frame, Morse ID or tuning
//      tone is reported once, through the handler, with its time on the
//      stream's clock (seconds since start()) and the wall clock;
//    - control frames wait until `hold` seconds have been heard after them
//      (their meaning can depend on the frame that follows);
//    - while learning the seeds, a search runs at most every 6 s (one
//      costs about a second on a minute of audio);
//    - a frame is reported from the first look that holds all of it: on
//      the handler at most hop + one look after it ends.
//  The seeds default to the ones every VARA station uses (modem::kTableSeed,
//  kWhiteSeed); with options.haveSeeds false they are learned from the air
//  first (two tone-shift frames), and frames heard before that are decoded
//  once they are known.
//
//  Threading
//  ---------
//  push() and stats() from any thread; the handler runs on the worker (keep
//  it short, or hand the event on).  stop() (and the destructor) waits for
//  the worker.  flush() examines what is left at once and waits (tests,
//  the end of a recording).
// ============================================================================
#ifndef VMODEM_MODEM_LIVERECEIVER_H
#define VMODEM_MODEM_LIVERECEIVER_H

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "decoders/vara/VaraOptions.h"
#include "decoders/vara/VaraTypes.h"

namespace dec {
namespace vara {
class Phrases;
}
}  // namespace dec

namespace modem {

// One thing heard, as the handler gets it.
struct Heard {
    Heard() : at(0), wallClock(0) {}
    dec::vara::Event event;  // event.when: seconds on the stream's clock
    double at;               // = event.when (kept for convenience)
    double wallClock;        // Unix seconds (UTC) of event.when
};

struct LiveStats {
    LiveStats() : heardSeconds(0), looks(0), lastLookMs(0), behind(false), seedsKnown(false), dropped(0), reported(0) {}
    double heardSeconds;   // audio taken so far
    unsigned looks;        // looks made
    double lastLookMs;     // how long the last look took
    bool behind;           // looks take longer than the hop: the receiver is falling behind
    bool seedsKnown;
    std::uint32_t tableSeed, whiteSeed;
    unsigned dropped;      // pieces dropped because the worker fell behind
    unsigned reported;     // events given to the handler
};

// What one look saw (for a display: a spectrogram of the window, the seed
// search while the seeds are being learned).  Pointers valid during the call.
struct Look {
    Look() : window(0), start(0), seedsKnown(false), seedHits(0), seedLevel(0), ms(0), events(0) {}
    const std::vector<float>* window;  // the audio examined (48 kHz), oldest first
    double start;                      // its first sample on the stream's clock
    bool seedsKnown;
    const std::vector<int>* seedHits;  // the last seed search (65,536 candidates' pilot agreement), or null
    int seedLevel;                     // the level that search used
    double ms;                         // how long the look took
    unsigned events;                   // events reported by it
};

class LiveReceiver {
public:
    struct Config {
        Config();
        dec::vara::VaraOptions options;  // levels, bandwidths, seeds, receiver, control ...
        double window;                   // seconds examined at a time (6..60, default 8)
        double hop;                      // seconds between looks (0.5..window/2, default 2)
        double hold;                     // control frames wait this long after their end (default 2)
        std::string settingsFolder;      // where the phrase list is kept (""= do not learn it)
    };
    typedef std::function<void(const Heard&)> Handler;
    typedef std::function<void(const Look&)> LookHandler;

    LiveReceiver();
    ~LiveReceiver();

    // false + error when the configuration is not valid.  Call before start().
    bool configure(const Config& config, std::string& error);
    const Config& config() const { return config_; }
    void setHandler(Handler handler);
    // Called after every look (on the worker, after the events of that look).
    void setLookHandler(LookHandler handler);
    // The phrase list for compressed text (optional; null: shown as bytes).
    void setPhrases(std::shared_ptr<const dec::vara::Phrases> phrases);

    // Starts the worker; the stream's clock starts at 0 (wallClock: the
    // Unix time of the first sample, 0 = now).
    void start(double wallClock = 0);
    void stop();
    bool running() const;

    // Audio in (mono, any rate; 48000 is used as it is).
    void push(const float* audio, std::size_t n, double rate);
    // Examines everything pushed so far, including the tail, and waits.
    void flush();

    LiveStats stats() const;

private:
    LiveReceiver(const LiveReceiver&);
    LiveReceiver& operator=(const LiveReceiver&);
    void worker();
    void look(bool final);
    bool seen(const dec::vara::Event& e);

    Config config_;
    Handler handler_;
    LookHandler lookHandler_;
    std::shared_ptr<const dec::vara::Phrases> phrases_;
    mutable std::mutex mutex_;
    std::condition_variable wake_, done_;
    std::vector<float> incoming_;     // pushed, not yet taken by the worker (48 kHz)
    bool quit_, running_, flushing_, busy_;
    double wallClock0_;
    LiveStats stats_;
    std::thread thread_;
    // worker only
    std::vector<float> buffer_;       // the window being examined
    double bufferStart_;              // its first sample on the stream's clock
    double sinceLook_;                // seconds taken since the last look
    double lastLearn_;                // stream time of the last seed search (learning)
    std::vector<int> seedHits_;
    int seedLevel_;
    std::uint32_t table_, white_;
    bool seeds_;
    struct Reported {
        std::string kind, signature;
        double at;
    };
    std::deque<Reported> reported_;
};

}  // namespace modem

#endif
