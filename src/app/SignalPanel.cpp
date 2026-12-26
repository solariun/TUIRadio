// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SignalPanel.cpp
//  Layer:  Application (the decoder panel of the signal decoders, spec 6s)
//
//  See SignalPanel.h.
// ============================================================================
#include "SignalPanel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "../decoders/Gsm.h"
#include "../decoders/LandMobile.h"
#include "../decoders/Lte.h"
#include "../decoders/Nr.h"
#include "../decoders/Pager.h"
#include "../decoders/Sdars.h"

namespace app {

using namespace gfx;
using namespace gfx::ui;

namespace {

const double kFillSeconds = 0.25;
const double kFreshSeconds = 10;     // heard so lately: bright
const int kWideColumns = 120;        // the bytes beside the grid, else under it
const int kLongRowWindow = 170;      // sixteen bytes in a line beside it
const int kMessageColumns = 28, kNameColumns = 14;  // at least, before other columns go
const int kLongRow = 16, kShortRow = 8;
const int kLongRowColumns = 79;      // what 16 bytes and the frame take
const std::size_t kMaxByteLines = 3000, kMaxByteText = 256 << 10;
const std::size_t kMaxChanged = 512;

std::string fmt(const char* f, double a) {
    char b[96];
    std::snprintf(b, sizeof b, f, a);
    return b;
}
std::string count(unsigned long long n) { return std::to_string(n); }
std::string mhz(double hz, const char* f = "%.1f") { return fmt(f, hz / 1e6); }

std::vector<unsigned char> characters(const std::string& s) { return std::vector<unsigned char>(s.begin(), s.end()); }

std::string ownNetwork(const std::string& mcc, const std::string& mnc) {
    const std::string name = dec::mobileNetworkName(mcc, mnc);
    return dec::safeText(mcc + "-" + mnc + (name.empty() ? "" : " " + name));
}

std::string addressesOf(const dec::PagerMessage& m) {
    if (m.addresses.empty()) return "";
    return count(static_cast<unsigned long long>(m.addresses[0])) + (m.addresses.size() > 1 ? " +" + count(m.addresses.size() - 1) : "");
}
std::string pagerSource(const dec::PagerMessage& m) { return (m.flex ? "FLEX " : "POCSAG ") + std::to_string(m.rate); }

// Bright while fresh.
void age(DataGrid::Row& row, double now, double last, const Theme& t) {
    if (now - last > kFreshSeconds) row.setColor(t.dim);
}

}  // namespace

std::vector<std::string> hexLines(const std::vector<unsigned char>& bytes, int bytesPerRow) {
    std::vector<std::string> out;
    const std::size_t per = static_cast<std::size_t>(bytesPerRow == kShortRow ? kShortRow : kLongRow);
    for (std::size_t at = 0; at < bytes.size(); at += per) {
        char b[12];
        std::snprintf(b, sizeof b, "%04X ", static_cast<unsigned>(at));
        std::string line = b, text;
        for (std::size_t i = 0; i < per; ++i) {
            if (i % 8 == 0) line += ' ';
            if (at + i < bytes.size()) {
                const unsigned c = bytes[at + i];
                std::snprintf(b, sizeof b, "%02X ", c);
                line += b;
                text += c >= 0x20 && c < 0x7F ? static_cast<char>(c) : '.';
            } else line += "   ";
        }
        out.push_back(line + " |" + text + "|");
    }
    return out;
}

std::string agoText(double now, double then) {
    const double s = std::max(0.0, now - then);
    if (!(then > 0)) return "-";
    return s < 60 ? fmt("%.0f s", s) : s < 3600 ? fmt("%.0f min", s / 60) : s < 86400 ? fmt("%.0f h", s / 3600) : fmt("%.0f d", s / 86400);
}

std::string clockText(double t) {
    const std::time_t s = static_cast<std::time_t>(t);
    std::tm tm;
    char b[16] = "";
    if (gmtime_r(&s, &tm)) std::strftime(b, sizeof b, "%H:%M:%S", &tm);
    return b;
}

void setUpAlerts(DataGrid& g) {
    g.title = "Pagers, calls, alarms";
    g.placeholder = "pages, radio calls and alarms, as they are heard; urgent ones in red";
    g.addColumn("Time", 8);
    g.addColumn("From", 12).priority = 1;
    g.addColumn("To", 11).priority = 2;
    g.addColumn("About", 7).priority = 3;
    DataGrid::Column& message = g.addColumn("Message");
    message.wrap = true;
    message.minWidth = kMessageColumns;
}

void fillAlerts(DataGrid& g, const SignalBook& b, unsigned long long& shown, const Theme& t) {
    if (shown == b.alertsTotal && g.rows().size() == b.alerts.size()) return;
    shown = b.alertsTotal;
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < b.alerts.size(); ++i) {
        const Alert& a = b.alerts[i];
        DataGrid::Row row(count(b.alertsTotal - i), {clockText(a.time), dec::safeText(a.source), dec::safeText(a.who), dec::safeText(a.kind), dec::safeText(a.text)});
        if (a.urgent) row.setColor(t.bad).bold = true;
        else if (!a.kind.empty() && a.kind != "radio") row.setColor(t.warn);
        rows.push_back(row);
    }
    g.setRows(rows);
}

DataGrid::Row pagerRow(const dec::PagerMessage& m, const std::string& key, const Theme& t) {
    DataGrid::Row row(key, {clockText(m.time), addressesOf(m), pagerSource(m), m.type, dec::alertName(m.alert), m.lost ? std::to_string(m.lost) : "", dec::safeText(m.text)});
    if (m.urgent) row.setColor(t.bad).bold = true;
    else if (m.alert != dec::AlertKind::None) row.setColor(t.warn);
    return row;
}

SignalPanel::SignalPanel() : kind_(dec::Kind::Ble), held_(false), perRow_(kLongRow), filledAt_(0), pages_(0) {
    bytes.setMarkup(false).setWrap(false).setMaxLines(kMaxByteLines).setMaxBytes(kMaxByteText);
}

bool SignalPanel::handles(dec::Kind k) {
    return k == dec::Kind::Ble || k == dec::Kind::Gsm || k == dec::Kind::Lte || k == dec::Kind::Nr || k == dec::Kind::Pager || k == dec::Kind::Sdars || k == dec::Kind::Tetra ||
           k == dec::Kind::P25 || k == dec::Kind::Dmr;
}

void SignalPanel::start(dec::Kind kind) {
    kind_ = kind;
    records_.clear();
    last_.clear();
    shownKey_.clear();
    held_ = false;
    filledAt_ = 0;
    pages_ = 0;
    bytes.clear();
    grid.clear();
    grid.columns.clear();
    grid.sortBy(-1);
    grid.rowTitle = "#";
    switch (kind) {
        case dec::Kind::Ble:
            grid.placeholder = "listening for devices that say who they are (channels 37, 38 and 39)";
            bytes.title = "Packets";
            grid.addColumn("Address", 17);
            grid.addColumn("Kind", 8).priority = 3;
            grid.addColumn("Name").minWidth = kNameColumns;
            grid.addColumn("Maker", 14).priority = 1;
            grid.addColumn("Service", 14).priority = 5;
            grid.addColumn("dB", 4, Align::Right);
            grid.addColumn("Packets", 7, Align::Right).priority = 2;
            grid.addColumn("Last type", 15).priority = 6;
            grid.addColumn("Since", 8).priority = 4;
            grid.addColumn("Ago", 6, Align::Right);
            break;
        case dec::Kind::Lte:
            grid.placeholder = "looking for LTE cells";
            bytes.title = "SIB1, as sent";
            grid.addColumn("MHz", 7, Align::Right);
            grid.addColumn("Cell", 4, Align::Right);
            grid.addColumn("dB", 4, Align::Right);
            grid.addColumn("Wide", 4, Align::Right).priority = 4;
            grid.addColumn("Type", 4).priority = 5;
            grid.addColumn("Network").minWidth = kNameColumns;
            grid.addColumn("Area", 6, Align::Right).priority = 2;
            grid.addColumn("Station", 11, Align::Right).priority = 2;
            grid.addColumn("Barred", 6).priority = 6;
            grid.addColumn("Off Hz", 6, Align::Right).priority = 7;
            grid.addColumn("Heard", 5, Align::Right).priority = 3;
            grid.addColumn("Ago", 6, Align::Right).priority = 1;
            break;
        case dec::Kind::Nr:
            grid.placeholder = "looking for 5G cells";
            bytes.title = "SIB1, as sent";
            grid.addColumn("MHz", 8, Align::Right);
            grid.addColumn("Cell", 4, Align::Right);
            grid.addColumn("dB", 4, Align::Right);
            grid.addColumn("kHz", 3, Align::Right).priority = 5;
            grid.addColumn("Beam", 5, Align::Right).priority = 4;
            grid.addColumn("Network").minWidth = kNameColumns;
            grid.addColumn("Area", 8, Align::Right).priority = 2;
            grid.addColumn("Identity", 11, Align::Right).priority = 2;
            grid.addColumn("Barred", 6).priority = 6;
            grid.addColumn("Off Hz", 6, Align::Right).priority = 7;
            grid.addColumn("Heard", 5, Align::Right).priority = 3;
            grid.addColumn("Ago", 6, Align::Right).priority = 1;
            break;
        case dec::Kind::Gsm:
            grid.placeholder = "looking for GSM cells";
            bytes.title = "System Information, as sent";
            grid.addColumn("MHz", 6, Align::Right);
            grid.addColumn("ARFCN", 5, Align::Right).priority = 4;
            grid.addColumn("BSIC", 4, Align::Right);
            grid.addColumn("dB", 4, Align::Right);
            grid.addColumn("Network").minWidth = kNameColumns;
            grid.addColumn("Area", 5, Align::Right).priority = 2;
            grid.addColumn("Cell", 5, Align::Right).priority = 2;
            grid.addColumn("Barred", 6).priority = 6;
            grid.addColumn("Off Hz", 6, Align::Right).priority = 7;
            grid.addColumn("Heard", 5, Align::Right).priority = 3;
            grid.addColumn("Ago", 6, Align::Right).priority = 1;
            break;
        case dec::Kind::Pager:
            grid.placeholder = "waiting for messages";
            bytes.title = "Messages, character by character";
            grid.addColumn("Time", 8);
            grid.addColumn("Address", 11, Align::Right).priority = 1;
            grid.addColumn("System", 11).priority = 3;
            grid.addColumn("Type", 7).priority = 4;
            grid.addColumn("About", 7).priority = 2;
            grid.addColumn("Lost", 4, Align::Right).priority = 5;
            grid.addColumn("Message").wrap = true;
            grid.columns.back().minWidth = kMessageColumns;
            break;
        case dec::Kind::Sdars:
            grid.placeholder = "looking for the satellites' carriers";
            bytes.title = "Log";
            grid.rowTitle = "Carrier";
            grid.addColumn("MHz", 9, Align::Right);
            grid.addColumn("State", 8);
            grid.addColumn("MER dB", 6, Align::Right);
            grid.addColumn("MBd", 7, Align::Right).priority = 1;
            grid.addColumn("Off kHz", 7, Align::Right).priority = 2;
            grid.addColumn("Clock ppm", 9, Align::Right).priority = 3;
            grid.addColumn("Clock line", 10, Align::Right).priority = 4;
            grid.addColumn("4th power", 9, Align::Right).priority = 5;
            break;
        default:
            grid.placeholder = "waiting for calls";
            bytes.title = "Log";
            grid.addColumn("Time", 8);
            grid.addColumn("To", 11, Align::Right);
            grid.addColumn("From", 9, Align::Right);
            grid.addColumn("Kind", 5).priority = 3;
            grid.addColumn("Slot", 4, Align::Right).priority = 2;
            grid.addColumn("State", 9);
            grid.addColumn("MHz", 9, Align::Right).priority = 1;
            grid.addColumn("Lasted", 6, Align::Right).priority = 2;
            grid.addColumn("Detail").priority = 4;
            break;
    }
}

Layout SignalPanel::layout() {
    return responsive()
        .when(kLongRowWindow, row().add(grid, flex()).add(bytes, fixed(kLongRowColumns)))
        .when(kWideColumns, row().add(grid, flex(3)).add(bytes, flex(2)))
        .otherwise(column().add(grid, flex(3)).add(bytes, flex(2)));
}

void SignalPanel::addText(const std::string& text, const Theme& t) {
    for (std::size_t at = 0; at < text.size();) {
        const std::size_t end = std::min(text.find('\n', at), text.size());
        Record r = {"", dec::safeText(text.substr(at, end - at)), std::vector<unsigned char>(), false};
        add(r, t);
        at = end + 1;
    }
}

void SignalPanel::show(const Record& r, const Theme& t) {
    bytes.appendLine(r.heading, r.urgent ? t.bad : t.accent);
    const std::vector<std::string> lines = hexLines(r.bytes, perRow_);
    for (std::size_t i = 0; i < lines.size(); ++i) bytes.appendLine(lines[i], t.text);
}

void SignalPanel::rebuild(const Theme& t) {
    bytes.clear();
    held_ = false;
    for (std::size_t i = 0; i < records_.size(); ++i)
        if (shownKey_.empty() || records_[i].key == shownKey_) show(records_[i], t);
}

void SignalPanel::add(const Record& r, const Theme& t) {
    records_.push_back(r);
    if (records_.size() > kMaxRecords) records_.pop_front();
    if (!held_ && (shownKey_.empty() || r.key == shownKey_)) show(r, t);
}

void SignalPanel::addChanged(const std::string& key, const std::string& what, const std::string& heading, const std::vector<unsigned char>& now, const Theme& t) {
    if (now.empty()) return;
    if (last_.size() > kMaxChanged) last_.clear();
    std::vector<unsigned char>& before = last_[key + what];
    if (before == now) return;
    before = now;
    Record r = {key, heading, now, false};
    add(r, t);
}

void SignalPanel::update(const SignalViews& v, const std::vector<dec::BlePacket>& packets, double now, const Theme& t) {
    const bool byteView = kind_ == dec::Kind::Ble || kind_ == dec::Kind::Gsm || kind_ == dec::Kind::Lte || kind_ == dec::Kind::Nr || kind_ == dec::Kind::Pager;
    if (byteView) {
        const int per = bytes.bounds.width <= 0 || bytes.bounds.width >= kLongRowColumns ? kLongRow : kShortRow;
        const bool again = held_ && bytes.following();
        held_ = !bytes.following();
        if (grid.selected() != shownKey_ || per != perRow_ || again) {
            shownKey_ = grid.selected();
            perRow_ = per;
            rebuild(t);
        }
    }
    if (kind_ == dec::Kind::Ble)
        for (std::size_t i = 0; i < packets.size(); ++i) {
            const dec::BlePacket& p = packets[i];
            const int type = p.bytes.empty() ? 0 : p.bytes[0] & 0xF;
            const bool random = !p.bytes.empty() && (p.bytes[0] & 0x40);
            const std::string who = p.address ? dec::bleAddressText(p.address) + (random ? " r" : " p") : std::string();
            Record r = {who, clockText(p.time) + "  " + dec::blePduName(type) + (p.address ? "  " + dec::bleAddressText(p.address) : "") + "  ch " + std::to_string(p.channel) +
                                 fmt("  %.0f dB  ", p.levelDb) + count(p.bytes.size()) + " bytes",
                        p.bytes, false};
            add(r, t);
        }
    if (now - filledAt_ < kFillSeconds && now >= filledAt_) return;
    filledAt_ = now;
    if (kind_ == dec::Kind::Ble && v.ble) fillBle(*v.ble, now, t);
    else if (kind_ == dec::Kind::Lte && v.lte) fillLte(*v.lte, now, t);
    else if (kind_ == dec::Kind::Nr && v.nr) fillNr(*v.nr, now, t);
    else if (kind_ == dec::Kind::Gsm && v.gsm) fillGsm(*v.gsm, now, t);
    else if (kind_ == dec::Kind::Pager && v.pager) fillPager(*v.pager, t);
    else if (kind_ == dec::Kind::Sdars && v.sdars) fillSdars(*v.sdars, t);
    else if ((kind_ == dec::Kind::Tetra || kind_ == dec::Kind::P25 || kind_ == dec::Kind::Dmr) && v.land) fillLand(*v.land, now, t);
    grid.note = held_ ? "bytes held: scroll down to go on" : byteView && !shownKey_.empty() ? "bytes of the selected row; Esc: all" : "";
}

void SignalPanel::fillBle(const dec::BleView& v, double now, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < v.devices.size(); ++i) {
        const dec::BleDevice& d = v.devices[i];
        const std::string address = dec::bleAddressText(d.address);
        DataGrid::Row row(address + (d.random ? " r" : " p"), {address, dec::bleAddressKind(d.address, d.random), dec::safeText(d.name), dec::safeText(d.maker), dec::safeText(d.service), fmt("%.0f", d.levelDb),
                                    count(d.packets), dec::blePduName(d.lastType), clockText(d.firstSeen), agoText(now, d.lastSeen)});
        age(row, now, d.lastSeen, t);
        rows.push_back(row);
    }
    grid.setRows(rows);
}

void SignalPanel::fillLte(const dec::LteView& v, double now, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < v.cells.size(); ++i) {
        const dec::LteCellView& c = v.cells[i];
        const dec::lte::Cell& m = c.cell;
        const bool read = m.haveSib1;
        const std::string key = mhz(c.hz) + "/" + std::to_string(m.id);
        DataGrid::Row row(key, {mhz(c.hz), std::to_string(m.id), fmt("%.0f", m.snrDb), m.haveMib ? fmt("%.3g", m.prb == 6 ? 1.4 : m.prb / 5.0) : "", m.tdd ? "TDD" : "FDD",
                                read ? dec::safeText(c.network) : m.haveMib ? "(frame read)" : "(heard)", read ? std::to_string(m.sib1.areaCode) : "",
                                read ? count(m.sib1.cellIdentity >> 8) + "/" + count(m.sib1.cellIdentity & 0xFF) : "", read ? (m.sib1.barred ? "yes" : "no") : "",
                                fmt("%+.0f", m.offsetHz), std::to_string(c.hits), agoText(now, c.last)});
        age(row, now, c.last, t);
        rows.push_back(row);
        addChanged(key, "", clockText(c.last) + "  SIB1  " + mhz(c.hz) + " MHz, cell " + std::to_string(m.id) + "  " + count(m.sib1Bytes.size()) + " bytes", m.sib1Bytes, t);
    }
    grid.setRows(rows);
}

void SignalPanel::fillNr(const dec::nr::View& v, double now, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < v.cells.size(); ++i) {
        const dec::nr::CellView& c = v.cells[i];
        const dec::nr::Cell& m = c.cell;
        const dec::nr::Access* a = m.haveSib1 && !m.sib1.access.empty() ? &m.sib1.access[0] : 0;
        const std::string key = mhz(m.ssbHz, "%.3f") + "/" + std::to_string(m.id);
        DataGrid::Row row(key, {mhz(m.ssbHz, "%.2f"), std::to_string(m.id), fmt("%.0f", m.snrDb), std::to_string(m.scsKHz), std::to_string(m.blockIndex) + "/" + std::to_string(m.blocks),
                                a && !a->networks.empty() ? ownNetwork(a->networks[0].mcc, a->networks[0].mnc) : m.haveMib ? "(frame read)" : "(heard)", a && a->haveArea ? std::to_string(a->areaCode) : "",
                                a ? count(a->cellIdentity) : "", m.haveMib ? (m.mib.barred ? "yes" : "no") : "", fmt("%+.0f", m.offsetHz), std::to_string(c.hits), agoText(now, c.last)});
        age(row, now, c.last, t);
        rows.push_back(row);
        addChanged(key, "", clockText(c.last) + "  SIB1  " + mhz(m.ssbHz, "%.2f") + " MHz, cell " + std::to_string(m.id) + "  " + count(m.sib1Bytes.size()) + " bytes", m.sib1Bytes, t);
    }
    grid.setRows(rows);
}

void SignalPanel::fillGsm(const dec::gsm::View& v, double now, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < v.cells.size(); ++i) {
        const dec::gsm::CellView& c = v.cells[i];
        const dec::gsm::Cell& m = c.cell;
        const std::string colour = std::to_string(m.ncc) + std::to_string(m.bcc), key = mhz(m.hz) + "/" + colour;
        DataGrid::Row row(key, {mhz(m.hz), m.channel < 0 ? "" : std::to_string(m.channel), colour, fmt("%.0f", m.snrDb), m.haveInfo ? ownNetwork(m.info.mcc, m.info.mnc) : "(frame read)",
                                m.haveInfo ? std::to_string(m.info.area) : "", m.haveInfo && m.info.cell >= 0 ? std::to_string(m.info.cell) : "", m.haveInfo ? (m.info.barred ? "yes" : "no") : "",
                                fmt("%+.0f", m.offsetHz), std::to_string(c.hits), agoText(now, c.last)});
        age(row, now, c.last, t);
        rows.push_back(row);
        for (std::size_t k = 0; k < m.messages.size(); ++k) {
            const std::vector<unsigned char> sent(m.messages[k].begin(), m.messages[k].end());
            // (one type may come in several parts, in turn: each is shown once)
            addChanged(key, std::string(sent.begin(), sent.end()), clockText(c.last) + "  " + dec::gsm::messageName(m.messages[k]) + "  " + mhz(m.hz) + " MHz, BSIC " + colour + "  " + count(sent.size()) + " bytes", sent, t);
        }
    }
    grid.setRows(rows);
}

void SignalPanel::fillPager(const dec::PagerView& v, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    // (a message's number since the decoder started: the same at every fill)
    for (std::size_t i = 0; i < v.messages.size(); ++i) rows.push_back(pagerRow(v.messages[i], count(v.received - i), t));
    grid.setRows(rows);
    if (v.received < pages_) pages_ = 0;
    for (std::size_t i = static_cast<std::size_t>(std::min<unsigned long long>(v.received - pages_, v.messages.size())); i-- > 0;) {
        const dec::PagerMessage& m = v.messages[i];
        if (m.text.empty()) continue;
        Record r = {count(v.received - i), clockText(m.time) + "  " + pagerSource(m) + "  " + addressesOf(m) + "  " + count(m.text.size()) + " bytes", characters(m.text), m.urgent};
        add(r, t);
    }
    pages_ = v.received;
}

void SignalPanel::fillSdars(const dec::sdars::View& v, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < v.carriers.size(); ++i) {
        const dec::sdars::Measurement& m = v.carriers[i];
        const std::string none = "-";
        DataGrid::Row row(m.name, {mhz(m.hz, "%.4f"), m.found ? "heard" : "not here", m.found ? fmt("%.1f", m.merDb) : none, mhz(m.symbolRate, "%.4f"), m.found ? fmt("%+.1f", m.offsetHz / 1e3) : none,
                                   m.found ? fmt("%+.2f", m.clockPpm) : none, fmt("%.0f sigma", m.symbolLine), fmt("%.0f sigma", m.fourthLine)});
        row.setName(m.name).setColor(m.found ? t.good : t.dim);
        rows.push_back(row);
    }
    grid.setRows(rows);
}

void SignalPanel::fillLand(const dec::lmr::View& v, double now, const Theme& t) {
    std::vector<DataGrid::Row> rows;
    for (std::size_t i = 0; i < v.calls.size(); ++i) {
        const dec::lmr::Call& c = v.calls[i];
        const std::string state = c.emergency ? "EMERGENCY" : c.encrypted ? "encrypted" : c.active ? "open" : "ended";
        DataGrid::Row row(fmt("%.3f", c.start) + "/" + std::to_string(c.slot) + "/" + count(c.group) + "/" + count(c.source),
                          {clockText(c.start), c.group ? count(c.group) : "-", c.source ? count(c.source) : "-", c.groupCall ? "group" : "unit", c.slot ? std::to_string(c.slot) : "", state,
                           c.channelHz > 0 ? mhz(c.channelHz, "%.4f") : "", fmt("%.0f s", std::max(0.0, (c.active ? now : c.lastHeard) - c.start)), dec::safeText(c.detail)});
        if (c.emergency) row.setColor(t.bad).bold = true;
        else if (!c.active) row.setColor(t.dim);
        rows.push_back(row);
    }
    grid.setRows(rows);
    bytes.title = v.network.known ? dec::safeText(v.network.name) : "Log";
}

}  // namespace app
