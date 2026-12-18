// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Gnss.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  GNSS positioning (Kind::Gnss, spec §6q, D62-D67): the GPS L1 C/A
//  receiver of libtuiradio-gnss (gnss::Receiver) as a decoder.  It takes
//  the stick's IQ centred on 1575.42 MHz at 2.048 MS/s, and gives the
//  receiver's View (satellites, the fix, the scopes) to the program, events
//  as text, and the data a warm or hot start needs:
//
//      #include "decoders/Gnss.h"
//      dec::GnssDecoder g;
//      g.load(storeData, "rtl:00000001");     // warm / hot start (optional)
//      g.processIq(iq, n, 2.048e6, 1575.42e6, 1575.42e6);
//      std::shared_ptr<const gnss::View> v = g.view();
//      std::string t; g.takeText(t);          // "PRN 12 tracked, 44 dB-Hz",
//                                             // "First fix in 31.2 s: ..."
//      std::shared_ptr<const gnss::StoreData> s = g.storeSnapshot();
//
//  Tuning (what the radio must deliver)
//  ------------------------------------
//  IQ at exactly 2.048 MS/s (inputFor: 1575.42 MHz, 1.8 MHz kept, the DC
//  inside: the C/A code spreads the signal 1 MHz each side, below the
//  noise, so the stick's DC spur only adds a little noise).  At another
//  rate nothing is decoded and status() says so.  An active antenna needs
//  the bias-tee (TUIRadio turns it on, D63).
//
//  How it fits in
//  --------------
//  Radio runs it on its decoder thread (D18); the gnss::Receiver searches
//  on a worker thread of its own.  The program reads view() and
//  storeSnapshot() (shared pointers, any thread), and writes gnss.ini.
//
//  Contributing
//  ------------
//  Everything about GPS is in src/gnss/; this file only adapts it.
// ============================================================================
#ifndef TUIRADIO_DECODERS_GNSS_H
#define TUIRADIO_DECODERS_GNSS_H

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "Decoder.h"
#include "gnss/Receiver.h"
#include "gnss/Store.h"

namespace dec {

// inputFor(Kind::Gnss): the channel, the band kept, the rate and the block.
const double kGnssRate = 2.048e6;
// The band: the code's main lobe is +-1.023 MHz, but the stick's own 2.048
// MS/s must pass without resampling (band x kInputGuard <= the rate, D49):
// 1.7 MHz keeps all but about 0.3 dB of the correlation.
const double kGnssBand = 1.7e6;
const std::size_t kGnssBlock = 20480;  // 10 ms

class GnssDecoder : public Decoder {
public:
    GnssDecoder();
    ~GnssDecoder();

    Kind kind() const { return Kind::Gnss; }
    void reset();  // a new receiver: what it learnt is kept for a hot start
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds);

    // --- settings (kept by reset()) ---
    // Warm / hot start data (gnss.ini) and the receiver it was measured on
    // (the clock's drift is per device).
    void load(const gnss::StoreData& d, const std::string& deviceId);
    // Deep search: 40 ms per search (about 4 dB weaker satellites, 4 x slower).
    void setDeepSearch(bool on);
    // A rough place (the station's locator, R6q.19) for coarse time and the
    // Doppler predictions until a fix or the store gives a better one.
    void setApproxPosition(double latDeg, double lonDeg);
    // Orbits from a file while running (R6q.20): what was learnt kept, these
    // merged in per PRN, and the receiver restarted hot with them.
    void addOrbits(const std::vector<gnss::Ephemeris>& orbits);
    // The satellite the scopes show (0: the strongest).
    void select(int prn);

    // --- results (any thread) ---
    std::shared_ptr<const gnss::View> view() const;
    // What a warm / hot start needs, refreshed every kStoreSeconds once
    // something new is known (null before).
    std::shared_ptr<const gnss::StoreData> storeSnapshot() const;
    static const double kStoreSeconds;

private:
    void events(const gnss::View& v);
    void makeReceiver(double rate);

    mutable std::mutex mutex_;  // view_, store_, text_, the settings below
    std::unique_ptr<gnss::Receiver> rx_;
    double rate_;
    double timestamp_;
    gnss::StoreData loaded_;
    std::string deviceId_;
    bool deep_;
    bool approxKnown_;
    double approxLat_, approxLon_;
    int selected_;
    std::shared_ptr<const gnss::View> view_;
    std::shared_ptr<const gnss::StoreData> store_;
    double storedAt_;
    std::string text_;
    // events
    std::map<int, bool> tracked_, ephemeris_;
    bool hadFix_;
    unsigned long long lastSerial_;
};

}  // namespace dec

#endif
