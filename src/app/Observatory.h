// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Observatory.h
//  Layer:  Application (no user interface, no radio: numbers and decisions)
//
//  What this file does
//  -------------------
//  The Observatory's model (spec 6r): the bands worth looking at in every
//  region, the tour that visits them one after another, what each visit saw,
//  and the log of what is new.
//
//      obs::Observatory o;
//      o.setRegion(emergency::kRegion1);
//      o.setReach(1e6, 6e9);
//      obs::Order order = o.step(now, sampleRate);   // tune here, run this decoder
//      o.spectrum(now, bins, centerHz, spanHz);      // what the receiver shows
//
//  How it works
//  ------------
//  A visit sweeps the band (one tuning after another, the middle of each
//  spectrum kept, average and highest), then, if the band has a decoder,
//  stays a few seconds on a carrier with it: a fixed one, the strongest on
//  the band's raster, or for LTE and 5G (whose decoders find the carriers in
//  13 MHz themselves) the next stretch of the band.  Successive visits go on
//  where the last one stopped.  Hold stays on one band.
//
//  After the idea of esp32-space-observatory by Keven Crick (GPL-3.0): one
//  receiver visiting the bands in turn and one page showing them together.
//
//  How it fits in
//  --------------
//  Ui carries out the orders and feeds the spectra and the decoders' views;
//  ObservatoryPanel shows the result.  tests/test_observatory.cpp.
// ============================================================================
#ifndef TUIRADIO_APP_OBSERVATORY_H
#define TUIRADIO_APP_OBSERVATORY_H

#include <cstddef>
#include <deque>
#include <set>
#include <string>
#include <vector>

#include "../decoders/Decoder.h"

namespace app {
namespace obs {

enum class Group { Broadcast, Air, Sea, Safety, Pager, Mobile, Space, Sensors, Wifi, Amateur };
const char* groupName(Group g);

// The groups that matter when things go wrong: air, sea, emergency services,
// pagers, and whether the mobile networks still stand.
bool crisisGroup(Group g);

enum class Pick { None, Fixed, Strongest, Block };  // how the decoder's carrier is chosen

struct Band {
    const char* name;
    double low, high;      // MHz
    int regions;           // emergency::kRegion1 | ...
    Group group;
    const char* decoder;   // "LTE", "" = only the spectrum
    Pick pick;
    double fixed;          // MHz (Pick::Fixed)
    double rasterKhz;      // of the carriers
    const char* what;      // one line: what is there
};
const std::vector<Band>& allBands();
std::vector<Band> bandsOf(int region);  // 0 = every region

// A block of energy: a carrier's middle and width.
struct Block {
    double hz, widthHz, db;  // above the band's floor
};
// The blocks at least minHz wide in a spectrum of dB values, lowHz first.
std::vector<Block> blocks(const std::vector<float>& db, double lowHz, double stepHz, double minHz);
// The strongest carriers on a raster, strongest first, at most `most`.
std::vector<Block> carriers(const std::vector<float>& db, double lowHz, double stepHz, double rasterHz, std::size_t most);

struct BandState {
    BandState() : visited(0), visits(0), floorDb(0), peakDb(0), peakHz(0), occupied(0), heard(0), lastHeard(0), reachable(true), refused(false), next(0) {}
    Band band;
    std::vector<float> average, highest;     // dB, kBins over [low, high]; NaN not yet seen
    std::vector<float> live;                 // dB, the same bins as last seen, while the band is visited
    std::vector<Block> found;                // carriers or blocks
    std::deque<std::vector<float> > history; // earlier averages, newest first
    double visited;                          // Unix seconds, 0 = never
    unsigned visits;
    double floorDb, peakDb, peakHz, occupied;  // occupied: share of the bins 6 dB over the floor
    unsigned long long heard;                // things decoded in it
    double lastHeard;
    bool reachable;
    bool refused;                            // the receiver is too slow for its decoder: swept only
    std::size_t next;                        // the next candidate carrier
    static const std::size_t kBins = 2048, kHistory = 32;
};

struct Event {
    double time;
    Group group;
    std::string text;
    bool urgent;
};

// What the receiver should do now.
struct Order {
    Order() : change(false), hz(0), decode(false), kind(dec::Kind::Lte), band(-1) {}
    bool change;       // something differs from the last order
    double hz;
    bool decode;
    dec::Kind kind;
    int band;          // index in bands(), -1 = nothing to do
};

enum class Mode { Tour, Hold, Pause };

class Observatory {
public:
    Observatory();
    void setRegion(int region);                       // 0 = every region
    int region() const { return region_; }
    void setReach(double lowHz, double highHz);       // what the receiver tunes
    void setMode(Mode m);
    Mode mode() const { return mode_; }
    void setCrisis(bool on);                          // tour only the crisisGroup() bands
    bool crisis() const { return crisis_; }
    // The receiver's clock error is known: until then a tour begins with a
    // mobile band, whose cells tell it (narrow channels are missed without).
    void setClockKnown(bool on) { clockKnown_ = on; }
    // The decoder asked for cannot run on this receiver: the band is swept only.
    void refused(double now);
    void hold(int band);                              // stay there (Mode::Hold)
    void skip(double now);                            // to the next band
    // At most every kStep seconds is enough; sampleRate: the receiver's, for
    // the width of a sweep's steps.
    Order step(double now, double sampleRate);
    // The spectrum (dBFS, DC in the middle) the receiver shows; `serial`
    // changes with each.  While sweeping it makes the band's average; always
    // it brings the band's `live` row up to date.
    void spectrum(double now, const std::vector<float>& db, double centerHz, double spanHz, unsigned serial);
    // Something was decoded in the band being visited: the dwell is worth it.
    void heard(double now, unsigned long long count);
    // Notes what is new: the same key is written once.
    bool event(double now, Group g, const std::string& key, const std::string& text, bool urgent = false);

    const std::vector<BandState>& bands() const { return bands_; }
    int current() const { return current_; }
    bool sweeping() const { return phase_ == Phase::Sweep; }
    double progress(double now) const;                // 0..1 of the visit
    double dialHz() const { return order_.hz; }
    const std::deque<Event>& events() const { return events_; }
    unsigned long long liveRows() const { return liveRows_; }  // changes when `live` does
    unsigned long long eventsTotal() const { return eventsTotal_; }  // ever, also those dropped since
    unsigned long long tours() const { return tours_; }

    static const std::size_t kMaxEvents = 300, kMaxKeys = 5000;

private:
    enum class Phase { Start, Sweep, Decode };
    void begin(int band, double now);
    void finishSweep(double now);
    bool startDecode(double now);
    int following(int from) const;
    int nextBand();
    Order make(double hz, bool decode);

    std::vector<BandState> bands_;
    int region_, current_;
    double low_, high_;
    Mode mode_;
    Phase phase_;
    double phaseStart_, stepStart_, sweepRate_, span_;
    int sweepStep_, sweepSteps_, framesHere_;
    unsigned serial_;
    std::vector<double> sum_;
    std::vector<int> count_;
    std::vector<float> top_;
    Order order_;
    bool changed_, heardHere_, crisis_, clockKnown_, clockFirst_;
    int decodesHere_;
    std::deque<Event> events_;
    std::set<std::string> keys_;
    unsigned long long tours_, eventsTotal_, liveRows_;
};

// ---- the 2.4 GHz channels
struct Occupancy {
    std::string label;  // "Wi-Fi 6", "BLE 37", "Zigbee 15"
    double db;          // above the floor
};
std::vector<Occupancy> channels24(const BandState& b);

}  // namespace obs
}  // namespace app

#endif
