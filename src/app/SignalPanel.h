// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SignalPanel.h
//  Layer:  Application (the decoder panel of the signal decoders, spec 6s)
//
//  What this file does
//  -------------------
//  The decoder panel of Bluetooth, LTE, 5G, pagers, satellite radio, TETRA,
//  P25 and DMR: a grid of what was heard (devices, cells, messages, carriers,
//  calls) and, beside or under it, the bytes as `hexdump -C` shows them:
//  every Bluetooth packet as it comes, the SIB1 of each cell, the characters
//  of each page.  Selecting a row shows the bytes of that one only; scrolling
//  up in them holds them still.  Decoders without bytes to show (carriers,
//  calls) have their lines there.
//
//      SignalPanel p;
//      Layout area = p.layout();             // once (it must outlive the layout)
//      p.start(dec::Kind::Ble);              // a decoder was chosen
//      p.update(radio.signalViews(), packets, now, theme);   // every frame
//      p.addText(text, theme);               // its lines
//
//  Contributing
//  ------------
//  No drawing here (make check-no-render): widgets, layouts, numbers.  All of
//  it lives in memory only; what came over the air is shown with
//  dec::safeText, never as markup, and never written anywhere from here.
// ============================================================================
#ifndef TUIRADIO_APP_SIGNALPANEL_H
#define TUIRADIO_APP_SIGNALPANEL_H

#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <graphicx/datagrid.h>
#include <graphicx/layout.h>
#include <graphicx/views.h>

#include "../decoders/Ble.h"
#include "../decoders/Pager.h"
#include "Radio.h"
#include "SignalBook.h"

namespace app {

// `hexdump -C`: offset, bytes in groups of eight, the characters between
// bars ('.' for what does not print).  bytesPerRow: 8 or 16.
std::vector<std::string> hexLines(const std::vector<unsigned char>& bytes, int bytesPerRow);

// "3 s", "12 min", "5 h": how long ago.
std::string agoText(double now, double then);
std::string clockText(double unixSeconds);  // "14:03:59" UTC

// The grid of pages, calls and alarms: on the Observatory and the emergency
// panel.  fillAlerts() rewrites it when `shown` (alertsTotal) is behind.
void setUpAlerts(gfx::ui::DataGrid& g);
void fillAlerts(gfx::ui::DataGrid& g, const SignalBook& b, unsigned long long& shown, const gfx::Theme& t);
gfx::ui::DataGrid::Row pagerRow(const dec::PagerMessage& m, const std::string& key, const gfx::Theme& t);

class SignalPanel {
public:
    SignalPanel();
    static bool handles(dec::Kind kind);
    void start(dec::Kind kind);  // empties everything
    gfx::ui::Layout layout();
    // packets: those that came since the last call (Bluetooth).
    void update(const SignalViews& v, const std::vector<dec::BlePacket>& packets, double now, const gfx::Theme& t);
    void addText(const std::string& text, const gfx::Theme& t);
    void setTitle(const std::string& title) { grid.title = title; }

    gfx::ui::DataGrid grid;
    gfx::ui::TextView bytes;

    static const std::size_t kMaxRecords = 512;  // kept to look back at

private:
    SignalPanel(const SignalPanel&);
    SignalPanel& operator=(const SignalPanel&);
    struct Record {
        std::string key, heading;
        std::vector<unsigned char> bytes;
        bool urgent;
    };
    void add(const Record& r, const gfx::Theme& t);
    void show(const Record& r, const gfx::Theme& t);
    void rebuild(const gfx::Theme& t);
    // The bytes of the row `key` when `what` of them is new or changed.
    void addChanged(const std::string& key, const std::string& what, const std::string& heading, const std::vector<unsigned char>& bytes, const gfx::Theme& t);
    void fillBle(const dec::BleView& v, double now, const gfx::Theme& t);
    void fillLte(const dec::LteView& v, double now, const gfx::Theme& t);
    void fillNr(const dec::nr::View& v, double now, const gfx::Theme& t);
    void fillGsm(const dec::gsm::View& v, double now, const gfx::Theme& t);
    void fillPager(const dec::PagerView& v, const gfx::Theme& t);
    void fillSdars(const dec::sdars::View& v, const gfx::Theme& t);
    void fillLand(const dec::lmr::View& v, double now, const gfx::Theme& t);

    dec::Kind kind_;
    std::deque<Record> records_;
    std::map<std::string, std::vector<unsigned char> > last_;  // addChanged
    std::string shownKey_;     // whose bytes are shown, "" = all
    bool held_;                // scrolled up: what comes waits in records_
    int perRow_;               // bytes in a line now
    double filledAt_;
    unsigned long long pages_; // of them seen (PagerView::received)
};

}  // namespace app

#endif
