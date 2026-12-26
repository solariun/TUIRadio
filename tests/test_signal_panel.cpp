// ============================================================================
//  TUIRadio - a software-defined radio receiver in the terminal.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_signal_panel.cpp
//  Layer:  Tests
//
//  Checks the panel of the signal decoders (app/SignalPanel, spec 6s): the
//  hex dump, a grid for each decoder, every packet shown once, the bytes of
//  one row, scrolling back, bounds, hostile text, small windows, and the
//  time a busy minute takes.  Its world is made up (ObservatoryDemo.h).
//
//      bin/test_signal_panel            the checks
//      bin/test_signal_panel DIRECTORY  also the README's pictures
// ============================================================================
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include <graphicx/export.h>
#include <graphicx/image_io.h>
#include <graphicx/png.h>
#include <graphicx/testing.h>

#include "ObservatoryDemo.h"
#include "app/SignalPanel.h"

namespace {

int checks = 0, failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++checks;
    failures += !ok;
    std::printf("%s  %s%s\n", ok ? "PASS" : "FAIL", what.c_str(), ok || detail.empty() ? "" : ("  -- " + detail).c_str());
}

std::vector<unsigned char> bytesOf(const std::string& s) { return std::vector<unsigned char>(s.begin(), s.end()); }
std::size_t countOf(const std::string& text, const std::string& what) {
    std::size_t n = 0;
    for (std::size_t at = 0; (at = text.find(what, at)) != std::string::npos; at += what.size()) ++n;
    return n;
}

const double kNow = 1.8e9;

struct Screen {
    explicit Screen(dec::Kind kind, int columns = 180, int rows = 30) : test(make(), columns, rows), now(kNow), kind(kind) { panel.start(kind); }
    gfx::ui::App& make() {
        app.setLayout(panel.layout());
        return app;
    }
    void show(const app::SignalViews& v, const std::vector<dec::BlePacket>& p = std::vector<dec::BlePacket>()) {
        panel.update(v, p, now += 1, app.theme());
        test.frame();
    }
    gfx::ui::App app;
    app::SignalPanel panel;
    gfx::ui::TestScreen test;
    double now;
    dec::Kind kind;
};

void hex() {
    std::vector<std::string> l = app::hexLines(bytesOf("0123456789abcdefXY\x1b"), 16);
    check(l.size() == 2 && l[0] == "0000  30 31 32 33 34 35 36 37  38 39 61 62 63 64 65 66  |0123456789abcdef|" &&
              l[1].substr(0, 15) == "0010  58 59 1B " && l[1].substr(l[1].size() - 5) == "|XY.|" && l[1].find('|') == l[0].find('|'),
          "hex dump as hexdump -C", l[0] + " / " + l[1]);
    l = app::hexLines(bytesOf("0123456789"), 8);
    check(l.size() == 2 && l[0] == "0000  30 31 32 33 34 35 36 37  |01234567|" && l[1].substr(0, 4) == "0008", "eight in a line", l[0]);
    check(app::hexLines(std::vector<unsigned char>(), 16).empty(), "no bytes, no lines");
}

void bluetooth() {
    demo::World w;
    Screen s(dec::Kind::Ble);
    app::SignalViews v = w.views(dec::Kind::Ble, 2402e6, kNow);
    const std::vector<dec::BlePacket> p = demo::World::packets(*v.ble, kNow);
    s.show(v, p);
    s.show(v);
    check(s.test.contains("Address") && s.test.contains("Maker") && s.test.contains("C0:DE:00:00:00:00") && s.test.contains("Example Watch") && s.test.contains("6 rows") && s.test.contains("#"),
          "Bluetooth: the devices, every column with its name", s.test.text());
    check(countOf(s.panel.bytes.text(), "ch 37") == 6 && s.panel.bytes.text().find("|D............Exa|") != std::string::npos, "Bluetooth: every packet once, hex and characters", s.panel.bytes.text());
    s.panel.grid.select("C0:DE:00:00:22:22 r");
    s.show(v, p);
    s.show(v, p);
    check(countOf(s.panel.bytes.text(), "ch 37") == 3 && s.panel.bytes.text().find("Ear") != std::string::npos && s.panel.bytes.text().find("Watch") == std::string::npos,
          "a selected device: its packets only, the earlier ones too", s.panel.bytes.text());
    s.panel.grid.select("");
    s.show(v);
    check(countOf(s.panel.bytes.text(), "ch 37") == 18, "let go: all again", s.panel.bytes.text());
    s.panel.bytes.scrollTo(0);
    s.show(v, p);
    check(countOf(s.panel.bytes.text(), "ch 37") == 18 && s.test.contains("held"), "scrolled up: it stands still");
    s.panel.bytes.follow();
    s.show(v);
    check(countOf(s.panel.bytes.text(), "ch 37") == 24, "at the end again: what came meanwhile is there");
    s.panel.addText("a line of the decoder\x1b[2J\nand one more\n", s.app.theme());
    check(s.panel.bytes.text().find("a line of the decoder") != std::string::npos && s.panel.bytes.text().find('\x1b') == std::string::npos, "the decoder's own lines among them, safe");
    s.panel.grid.select("C0:DE:00:00:22:22 r");
    s.show(v);
    const bool away = s.panel.bytes.text().find("one more") == std::string::npos;
    s.panel.grid.select("");
    s.show(v);
    check(away && s.panel.bytes.text().find("one more") != std::string::npos, "the lines too come back when a row is let go");
    for (int i = 0; i < 400; ++i) s.panel.update(v, p, s.now += 0.05, s.app.theme());
    s.panel.grid.select("C0:DE:00:00:00:00 r");
    s.show(v);
    check(countOf(s.panel.bytes.text(), "ch 37") <= app::SignalPanel::kMaxRecords, "bounded");
    s.panel.start(dec::Kind::Lte);
    check(s.panel.bytes.text().empty() && s.panel.grid.rows().empty() && s.panel.grid.selected().empty(), "another decoder: nothing left of the last");

    // a busy place: 200 devices, 50 packets a second at 30 pictures a second
    Screen busy(dec::Kind::Ble, 220, 60);
    std::shared_ptr<dec::BleView> many(new dec::BleView(*v.ble));
    while (many->devices.size() < 200) {
        many->devices.push_back(many->devices[many->devices.size() % 6]);
        many->devices.back().address += many->devices.size() * 65536;
    }
    v.ble = many;
    const std::chrono::steady_clock::time_point from = std::chrono::steady_clock::now();
    const int kFrames = 900;
    for (int i = 0; i < kFrames; ++i) {
        std::vector<dec::BlePacket> some(p.begin(), p.begin() + 1 + i % 2);
        busy.panel.update(v, some, busy.now += 1.0 / 30, busy.app.theme());
        busy.test.frame();
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count() / kFrames;
    std::printf("      a picture of a busy place: %.1f ms\n", ms);
    check(countOf(busy.panel.bytes.text(), "ch 37") > 400 && busy.test.contains("|"), "a busy place: hundreds of packets to look back at", std::to_string(countOf(busy.panel.bytes.text(), "ch 37")));
    check(ms < 25, "a busy place keeps up", std::to_string(ms) + " ms a picture");
}

void cells() {
    demo::World w;
    Screen s(dec::Kind::Lte);
    app::SignalViews v = w.views(dec::Kind::Lte, 806e6, kNow);
    std::shared_ptr<dec::LteView> l(new dec::LteView(*v.lte));
    dec::LteCellView& c = l->cells[0];
    c.cell.haveMib = c.cell.haveSib1 = true;
    c.cell.sib1.areaCode = 1234;
    c.cell.sib1.cellIdentity = 77 << 8 | 3;
    c.cell.sib1Bytes = bytesOf("SIB1 bytes");
    c.network = "001-01 Test\x1b[31m";
    v.lte = l;
    s.show(v);
    s.show(v);
    check(s.test.contains("Station") && s.test.contains("77/3") && s.test.contains("1234") && s.test.contains("001-01 Test"), "LTE: a cell's row", s.test.text());
    check(countOf(s.panel.bytes.text(), "|SIB1 bytes|") == 1, "LTE: SIB1 once while it stays the same", s.panel.bytes.text());
    l.reset(new dec::LteView(*l));
    l->cells[0].cell.sib1Bytes = bytesOf("SIB1 other");
    v.lte = l;
    s.show(v);
    check(countOf(s.panel.bytes.text(), "|SIB1 ") == 2, "LTE: again when it changed");

    Screen n(dec::Kind::Nr);
    v = w.views(dec::Kind::Nr, 768e6, kNow);
    std::shared_ptr<dec::nr::View> r(new dec::nr::View(*v.nr));
    dec::nr::Cell& m = r->cells[0].cell;
    m.haveSib1 = true;
    dec::nr::Access a;
    dec::nr::Plmn p;
    p.mcc = "001";
    p.mnc = "01";
    a.networks.push_back(p);
    a.haveArea = true;
    a.areaCode = 4321;
    a.cellIdentity = 987654;
    m.sib1.access.push_back(a);
    m.sib1Bytes = bytesOf("5G SIB1");
    v.nr = r;
    n.show(v);
    n.show(v);
    check(n.test.contains("Identity") && n.test.contains("987654") && n.test.contains("4321") && n.test.contains("001-01") && n.test.contains("|5G SIB1|"), "5G: a cell's row and its bytes", n.test.text());
}

void gsmCells() {
    demo::World w;
    Screen s(dec::Kind::Gsm);
    const app::SignalViews v = w.views(dec::Kind::Gsm, 947.4e6, kNow);
    s.show(v);
    s.show(v);
    check(s.test.contains("ARFCN") && s.test.contains("BSIC") && s.test.contains("947.4") && s.test.contains("001-01") && s.test.contains("(frame read)") && s.test.contains("3 rows"), "GSM: a row for each cell",
          s.test.text());
    check(countOf(s.panel.bytes.text(), "  SI3  ") == 2 && countOf(s.panel.bytes.text(), "  SI4  ") == 2 && s.panel.bytes.text().find("49 06 1B") != std::string::npos, "GSM: each System Information once",
          s.panel.bytes.text());
    std::shared_ptr<dec::gsm::View> g(new dec::gsm::View(*v.gsm));
    g->cells[0].cell.info.cell = 7;
    g->cells[0].cell.messages[0] = dec::gsm::buildInfo3(g->cells[0].cell.info);
    app::SignalViews u;
    u.gsm = g;
    s.show(u);
    check(countOf(s.panel.bytes.text(), "  SI3  ") == 3, "GSM: again when it changed");
    s.panel.grid.select(s.panel.grid.row(1).key);
    s.show(u);
    check(countOf(s.panel.bytes.text(), "  SI") == 2, "GSM: the bytes of the selected cell only", s.panel.bytes.text());
}

void messages() {
    demo::World w;
    Screen s(dec::Kind::Pager);
    app::SignalViews v = w.views(dec::Kind::Pager, 169.65e6, kNow);
    std::shared_ptr<dec::PagerView> p(new dec::PagerView(*v.pager));
    p->messages[1].text = std::string(300, 'x') + "\x1b[2J end";
    v.pager = p;
    s.show(v);
    s.show(v);
    check(s.test.contains("Address") && s.test.contains("Message") && s.test.contains("fire alarm") && s.test.contains("FLEX 1600") && s.test.contains("3 rows"), "pagers: messages in a grid", s.test.text());
    check(countOf(s.panel.bytes.text(), " bytes\n") == 3 && s.panel.bytes.text().find("Street") != std::string::npos, "pagers: the characters of each once", s.panel.bytes.text());
    check(s.panel.grid.row(0).bold == p->messages[0].urgent && s.test.text().find('\x1b') == std::string::npos, "pagers: urgent ones stand out, nothing gets through");
    p.reset(new dec::PagerView(*p));
    p->messages.push_front(p->messages[0]);
    p->received = 4;
    s.panel.grid.select("2");
    v.pager = p;
    s.show(v);
    check(s.panel.grid.selected() == "2" && s.panel.grid.rows().size() == 4 && countOf(s.panel.bytes.text(), " bytes\n") == 1, "pagers: a new message moves the others, the selection stays on its own", s.panel.bytes.text());
}

void others() {
    demo::World w;
    Screen s(dec::Kind::Sdars);
    s.show(w.views(dec::Kind::Sdars, 2332.5e6, kNow));
    check(s.test.contains("Carrier") && s.test.contains(dec::sdars::carriers()[0].name) && s.test.contains("not here"), "satellite radio: carriers by their names", s.test.text());
    const dec::Kind land[] = {dec::Kind::Tetra, dec::Kind::P25, dec::Kind::Dmr};
    for (int i = 0; i < 3; ++i) {
        Screen l(land[i]);
        l.show(w.views(land[i], 390e6, kNow));
        check(l.test.contains("From") && l.test.contains("1001") && l.test.contains("1 row"), std::string(dec::kindName(land[i])) + ": a call's row", l.test.text());
    }
    const dec::Kind all[] = {dec::Kind::Ble, dec::Kind::Lte, dec::Kind::Nr, dec::Kind::Pager, dec::Kind::Sdars, dec::Kind::Tetra, dec::Kind::Gsm};
    for (int i = 0; i < 7; ++i) {
        Screen e(all[i]);
        e.show(app::SignalViews());
        check(e.test.contains("0 rows"), std::string(dec::kindName(all[i])) + ": nothing heard yet");
        const int sizes[][2] = {{110, 24}, {60, 12}, {24, 6}, {8, 3}, {1, 1}};
        for (int k = 0; k < 5; ++k) {
            e.test.resize(sizes[k][0], sizes[k][1]);
            const app::SignalViews v = w.views(all[i], 806e6, kNow);
            e.show(v, v.ble ? demo::World::packets(*v.ble, kNow) : std::vector<dec::BlePacket>());
        }
    }
    check(!app::SignalPanel::handles(dec::Kind::Ft8), "other decoders keep their own panels");
}

void pictures(const std::string& directory) {
    const dec::Kind all[] = {dec::Kind::Ble, dec::Kind::Pager};
    for (int i = 0; i < 2; ++i) {
        demo::World w;
        Screen s(all[i], 190, 20);
        s.panel.setTitle(dec::kindTitle(all[i]));
        for (int k = 0; k < 3; ++k) {
            app::SignalViews v = w.views(all[i], 806e6, s.now + 1);
            s.show(v, v.ble ? demo::World::packets(*v.ble, s.now) : std::vector<dec::BlePacket>());
        }
        gfx::ui::ScreenshotOptions big;
        big.cellWidth = 12;
        big.cellHeight = 24;
        std::string error;
        const std::string path = directory + "/signals-" + dec::kindName(all[i]) + ".png";
        check(gfx::savePng(path, gfx::ui::screenshot(s.app, big), error), "picture " + path + error);
    }
}

}  // namespace

int main(int argc, char** argv) {
    hex();
    bluetooth();
    cells();
    gsmCells();
    messages();
    others();
    if (argc > 1) pictures(argv[1]);
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
