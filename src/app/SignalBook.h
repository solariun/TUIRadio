// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SignalBook.h
//  Layer:  Application (no user interface)
//
//  What this file does
//  -------------------
//  Keeps what the decoders heard while the receiver moves from band to band
//  (a decoder forgets when the next one starts): mobile cells, satellites
//  heard, pager messages, radio networks and their calls, Bluetooth makers,
//  satellite radio carriers.  The Observatory (spec 6r) and the emergency
//  panel (6p) read it.
//
//      SignalBook book;
//      book.take(radio.signalViews(), now, dialHz, observatory);  // a few times a second
//
//  Everything is bounded and lives in memory only: nothing here writes to
//  disk.  Bluetooth addresses never reach it (Ble.h).
// ============================================================================
#ifndef TUIRADIO_APP_SIGNALBOOK_H
#define TUIRADIO_APP_SIGNALBOOK_H

#include <complex>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "Observatory.h"
#include "Radio.h"

namespace app {

struct CellRow {
    CellRow() : hz(0), id(0), snrDb(0), widthMhz(0), offsetHz(0), first(0), last(0), decoded(0), satellite(false) {}
    std::string tech;     // "GSM", "LTE", "LTE TDD", "5G"
    double hz;
    int id;
    double snrDb, widthMhz, offsetHz;
    std::string network;  // "204-04 Vodafone NL", "" = not read
    std::string place;    // "area 1234, station 5678/9", "satellite 11234/7"
    double first, last;
    int decoded;          // 1: sync, 2: MIB, 3: SIB1
    bool satellite;
};

// A direct-to-cell satellite heard once.
struct Passage {
    double time, dopplerHz, snrDb;
    unsigned satellite;   // 0: not read
};

// Something said to people: a page, an alarm, a call.
struct Alert {
    Alert() : time(0), urgent(false) {}
    double time;
    std::string source;   // "FLEX 1600", "TETRA 204-16"
    std::string kind;     // "medical", "fire", "alarm", "call", ""
    std::string who;      // address or talkgroup
    std::string text;
    bool urgent;
};

struct NetworkRow {
    NetworkRow() : hz(0), last(0), calls(0), encrypted(0), alarms(0), good(0), bad(0) {}
    std::string name;     // "TETRA 204-16 CC 1"
    double hz, last;
    unsigned calls, encrypted, alarms, good, bad;
};

struct RadioCarrier {
    RadioCarrier() : hz(0), merDb(0), last(0), found(false) {}
    std::string name;
    double hz, merDb, last;
    bool found;
};

class SignalBook {
public:
    SignalBook();
    void clear();
    // The views as they are now; new things become events of `o` and, when it
    // is `o` that tuned here, count as heard for its band.
    void take(const SignalViews& v, double now, double dialHz, obs::Observatory& o);

    std::vector<CellRow> cells;         // latest first
    std::deque<Passage> passages;       // newest first
    std::deque<Alert> alerts;           // newest first
    std::vector<NetworkRow> networks;   // latest first
    std::vector<RadioCarrier> carriers;
    std::map<std::string, unsigned long long> makers, services;  // Bluetooth
    unsigned long long blePackets, pages, pagesUrgent, sib1s, alertsTotal;  // ever
    int bleDevices;
    double bleRate;
    std::vector<float> bleLevels, bleTrace;
    std::vector<std::pair<double, double> > drones;  // latitude, longitude
    std::vector<std::complex<float> > points;        // the last constellation
    std::string pointsOf;                            // whose
    // The satellites heard since the last call (numbers of "STARLINK-n").
    std::vector<unsigned> takeHeardSatellites();

    // How far off the mobile cells are heard (parts per million, + = too
    // high), once enough of them said the same; their carriers are exact to
    // about 0.1.  This is added to by every search, so after a true answer
    // nothing counts for a moment: searches under way still have the old
    // correction.  To correct, subtract it from the correction in use.
    // sure: from two cells or more (one alone may be anybody's transmitter).
    bool takeClockError(double now, double& ppm, bool& sure);
    void restartClock(double now);  // the correction or the receiver changed

    static const std::size_t kMaxCells = 300, kMaxPassages = 200, kMaxAlerts = 300, kMaxNetworks = 100;

private:
    void lte(const dec::LteView& v, double now, obs::Observatory& o);
    void nr(const dec::nr::View& v, double now, obs::Observatory& o);
    void gsm(const dec::gsm::View& v, double now, obs::Observatory& o);
    void ble(const dec::BleView& v, double now, obs::Observatory& o);
    void pager(const dec::PagerView& v, double now, obs::Observatory& o);
    void land(const dec::lmr::View& v, double now, obs::Observatory& o);
    void sdars(const dec::sdars::View& v, double now, obs::Observatory& o);
    CellRow& cell(const std::string& tech, double hz, int id, double now, bool& fresh);
    void alert(const Alert& a);
    void heard(double now, unsigned long long count, obs::Observatory& o);
    void clockSample(double now, double ppm, int cell);

    SignalViews last_;        // the views last read: a view changes as a whole
    std::map<std::string, unsigned long long> bleMakersBefore_, bleServicesBefore_;
    unsigned long long blePacketsBefore_, pagesBefore_;
    double dialHz_, landEventAt_, lteLast_, nrLast_, gsmLast_;
    std::vector<unsigned> heardSatellites_;
    std::vector<double> clock_;
    std::set<int> clockCells_;
    double clockFrom_;
};

}  // namespace app

#endif
