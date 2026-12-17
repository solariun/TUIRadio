// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_emergency.cpp
//
//  The emergency panel (D61, spec 6p):
//    - the logic: channels by region, the region from a locator, CRC-16,
//      flmsg's wrap found in text (in pieces, damaged, cut off, too long,
//      CRLF, compressed), received text in lines, the log and form files
//      (hostile names, no overwrite, no symbolic link);
//    - the real interface offscreen (TestScreen, 160 x 50, the demo band):
//      the red button first on the toolbar, the panel, keys 1-9, the region,
//      recording on, the log, the ICS-213 form, a wrapped form received from
//      the demo's PSK125 station on 14.300 MHz, leaving with E and Esc.
//  Run: bin/test_emergency [--dump] (--dump prints the panel's screen).
// ============================================================================
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include <graphicx/actions.h>
#include <graphicx/testing.h>

#include "app/Emergency.h"
#include "app/Options.h"
#include "app/Radio.h"
#include "app/Source.h"
#include "app/Store.h"
#include "app/Ui.h"

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

namespace em = app::emergency;

const unsigned kModbusCheck = 0x4B37;  // CRC-16/MODBUS of "123456789"
const std::time_t kNoon = 1765540800;   // 2025-12-12 12:00:00 UTC
const double kTolHz = 1;

std::string readFile(const std::string& path) {
    std::ifstream in(path.c_str(), std::ios::binary);
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

std::vector<std::string> listDir(const std::string& path) {
    std::vector<std::string> r;
    if (DIR* d = opendir(path.c_str())) {
        while (dirent* e = readdir(d))
            if (e->d_name[0] != '.') r.push_back(e->d_name);
        closedir(d);
    }
    return r;
}

bool hasChannel(const std::vector<em::Channel>& c, double hz) {
    for (size_t i = 0; i < c.size(); ++i)
        if (std::abs(c[i].hz - hz) < kTolHz) return true;
    return false;
}

void testChannels() {
    {
        // An HF + 6 m transceiver (IC-7300: up to 74.8 MHz): what it tunes first, the rest after.
        std::size_t reach = 0;
        const std::vector<em::Channel> all = em::channels(em::kRegion1);
        const std::vector<em::Channel> r = em::reachableFirst(all, 24e3, 74.8e6, reach);
        bool split = r.size() == all.size() && reach > 0 && reach < r.size();
        for (std::size_t i = 0; i < r.size(); ++i) split = split && ((i < reach) == (r[i].hz <= 74.8e6));
        check(split && r[0].hz == 14300000 && r[reach].hz == 145500000, "channels: a receiver's reach first (14.300), 145.500 after it",
              std::to_string(reach) + " of " + std::to_string(r.size()));
    }
    const std::vector<em::Channel> all = em::channels(0), r1 = em::channels(em::kRegion1), r2 = em::channels(em::kRegion2),
                                   r3 = em::channels(em::kRegion3);
    check(all.size() == em::channels(em::kAllRegions).size() && all.size() > r1.size(), "channels: all regions = the whole table");
    check(r1[0].hz == 14300000 && r2[0].hz == 14300000 && r3[0].hz == 14300000 && r1[0].mode == dsp::Mode::USB,
          "channels: 14.300 USB first everywhere");
    check(hasChannel(r1, 145500000) && !hasChannel(r1, 146520000) && hasChannel(r2, 146520000) && !hasChannel(r2, 145500000),
          "channels: 2 m calling 145.500 in R1, 146.520 in R2");
    check(hasChannel(r1, 7110000) && hasChannel(r3, 7110000) && hasChannel(r2, 7060000) && !hasChannel(r2, 7110000), "channels: 40 m CoA per region");
    bool firstNine = r2.size() >= 9;
    for (size_t i = 0; i < 9 && i < r2.size(); ++i) firstNine = firstNine && r2[i].what && *r2[i].what;
    check(firstNine && hasChannel(std::vector<em::Channel>(r2.begin(), r2.begin() + 9), 162550000) &&
              hasChannel(std::vector<em::Channel>(r2.begin(), r2.begin() + 9), 121500000),
          "channels: R2's first nine hold NOAA WX1 and 121.5");
    bool aprs = false;
    for (size_t i = 0; i < r1.size(); ++i)
        if (r1[i].hz == 144800000) aprs = std::string(r1[i].decoder) == "AX25";
    check(aprs, "channels: APRS 144.800 names the AX.25 decoder");
}

void testRegion() {
    check(em::regionOf(52.4, 4.9) == em::kRegion1 && em::regionOf(55.7, 37.6) == em::kRegion1 && em::regionOf(55.0, 83.0) == em::kRegion1,
          "region: Amsterdam, Moscow, Novosibirsk = R1");
    check(em::regionOf(-23.5, -46.6) == em::kRegion2 && em::regionOf(21.3, -157.8) == em::kRegion2 && em::regionOf(40.7, -74.0) == em::kRegion2,
          "region: Sao Paulo, Honolulu, New York = R2");
    check(em::regionOf(-33.9, 151.2) == em::kRegion3 && em::regionOf(35.7, 139.7) == em::kRegion3 && em::regionOf(28.6, 77.2) == em::kRegion3,
          "region: Sydney, Tokyo, Delhi = R3");
    check(em::regionFor("auto", "JO22") == em::kRegion1 && em::regionFor("auto", "GG66") == em::kRegion2 && em::regionFor("auto", "") == 0,
          "region: auto from the locator; none = all");
    check(em::regionFor("r3", "JO22") == em::kRegion3 && em::regionFor("all", "JO22") == 0 && em::regionFor("junk", "GG66") == em::kRegion2,
          "region: a choice wins; an unknown one is auto");
    check(em::regionName(em::kRegion2) == "Region 2" && em::regionName(0) == "All regions", "region: names");
}

void testWrap() {
    check(em::crc16("123456789") == kModbusCheck && em::crc16Hex("123456789") == "4B37", "crc16: the CRC-16/MODBUS check value");
    check(em::crc16Hex(std::string("\xFF\x80", 2)).size() == 4, "crc16: bytes over 0x7F stay 4 hex digits");
    const std::string body = "<flmsg>4.0.20\n:inc:5 FLOOD\n:sb:4 HELP\n:mg:12 NEED WATER\n";
    const std::string w = em::wrap("ics213.k2s", body);
    check(w.find("[WRAP:beg][WRAP:lf][WRAP:fn ics213.k2s]") == 0 && w.find("[WRAP:end]") == w.size() - 10, "wrap: flmsg's markers");
    {
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        const std::string air = "CQ CQ de TEST\n" + w + "\nk\n";
        for (size_t i = 0; i < air.size(); ++i) s.feed(air.substr(i, 1), out);
        check(out.size() == 1 && out[0].ok && out[0].name == "ics213.k2s" && out[0].body == body && !out[0].compressed,
              "wrap: found one character at a time, checksum good, name and body");
        check(s.buffered() < 16, "wrap: little kept between blocks", std::to_string(s.buffered()));
    }
    {
        std::string bad = w;
        bad[bad.find("WATER")] = 'V';
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        s.feed(bad, out);
        check(out.size() == 1 && !out[0].ok, "wrap: a damaged byte fails the checksum");
    }
    {
        std::string crlf = w;  // checksum over LF; the air brought CRLF
        for (size_t p = crlf.find('\n'); p != std::string::npos; p = crlf.find('\n', p + 2)) crlf.insert(p, "\r");
        std::string lower = w;
        const size_t s0 = lower.find("[WRAP:chksum ") + 13;
        for (size_t i = s0; i < s0 + 4; ++i) lower[i] = static_cast<char>(std::tolower(lower[i]));
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        s.feed(crlf + lower, out);
        check(out.size() == 2 && out[0].ok && out[1].ok, "wrap: CRLF read again without \\r (as flmsg); lower-case checksum");
    }
    {
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        s.feed(w.substr(0, w.size() / 2) + w, out);
        check(out.size() == 1 && out[0].ok, "wrap: a block cut off by a new [WRAP:beg] is dropped, the next read");
    }
    {
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        s.feed("[WRAP:beg][WRAP:lf][WRAP:fn big]", out);
        s.feed(std::string(em::kWrapMaxBytes + 10, 'A'), out);
        s.feed("[WRAP:chksum 0000][WRAP:end]" + w, out);
        check(out.size() == 1 && out[0].ok && s.buffered() <= em::kWrapMaxBytes, "wrap: a block over 64 KiB dropped, memory bounded");
    }
    {
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        s.feed(em::wrap("x.b2s", "[b64:start]QUJD[b64:end]") + "[WRAP:beg][WRAP:lf]no checksum[WRAP:end]", out);
        check(out.size() == 2 && out[0].ok && out[0].compressed && out[0].hasSum && !out[1].ok && !out[1].hasSum,
              "wrap: compressed marked; no checksum = not good (and not a form)");
    }
    {
        // Noise between [WRAP:lf] and [WRAP:fn: the checksum starts at [WRAP:fn (flmsg).
        std::string noisy = w;
        noisy.insert(noisy.find("[WRAP:fn"), "\n~");
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        s.feed(noisy, out);
        check(out.size() == 1 && out[0].ok && out[0].name == "ics213.k2s", "wrap: noise before [WRAP:fn does not spoil it");
    }
    {
        // Hostile: 64 KiB of markers in one piece is read in one pass, bounded.
        std::string flood;
        while (flood.size() < em::kWrapMaxBytes) flood += "[WRAP:beg][WRAP:beg][WRAP:end]";
        em::WrapScanner s;
        std::vector<em::WrapBlock> out;
        const std::clock_t c0 = std::clock();
        s.feed(flood + "[WRAP:beg]" + std::string(1000, 'x'), out);
        const double ms = 1000.0 * (std::clock() - c0) / CLOCKS_PER_SEC;
        bool none = true;
        for (size_t i = 0; i < out.size(); ++i) none = none && !out[i].hasSum;
        check(none && out.size() > 2000 && ms < 200 && s.buffered() == 1010, "wrap: a flood of markers in one pass (no checksum: no forms)",
              std::to_string(out.size()) + " blocks, " + std::to_string(ms) + " ms, kept " + std::to_string(s.buffered()));
    }
    {
        em::RateLimit r(em::kMaxFormsPerWindow, em::kFormWindowSeconds);
        int ok = 0;
        for (int i = 0; i < 100; ++i) ok += r.allow(10 + i * 0.1) ? 1 : 0;
        const int dropped = r.takeDropped();
        check(ok == em::kMaxFormsPerWindow && dropped == 100 - ok && r.takeDropped() == 0 && r.allow(71), "forms: at most 20 a minute, the rest counted");
    }
}

void testLines() {
    em::LineGatherer g;
    std::vector<std::string> out;
    g.feed("CQ CQ", 0, out);
    g.feed(" de TEST\nnext", 1, out);
    check(out.size() == 1 && out[0] == "CQ CQ de TEST", "lines: a line at its newline");
    g.flush(4, out);
    check(out.size() == 1, "lines: not flushed before 5 s of quiet");
    g.flush(6.5, out);
    check(out.size() == 2 && out[1] == "next", "lines: flushed after 5 s of quiet");
    out.clear();
    g.feed(std::string(450, 'x'), 7, out);
    g.flush(7, out, true);
    check(out.size() == 3 && out[0].size() == em::kRxLineBytes && out[2].size() == 50, "lines: long text cut at 200 bytes");
    out.clear();
    std::string utf;
    for (int i = 0; i < 150; ++i) utf += "\xC3\xA9";  // 300 bytes of e-acute
    g.feed(utf, 8, out);
    check(!out.empty() && out[0].size() == em::kRxLineBytes && (static_cast<unsigned char>(out[0][out[0].size() - 1]) & 0xC0) != 0xC0,
          "lines: never cut inside a character");
}

void testFiles() {
    char dir[] = "/tmp/tuiradio-emg-XXXXXX";
    if (!mkdtemp(dir)) return;
    setenv("TUIRADIO_CONFIG", dir, 1);
    std::string err, path, path2;
    check(em::appendLog("RX", "evil \x1b[31mred\x07 text\nsecond", kNoon, err), "log: written", err);
    const std::string log = readFile(em::logPath(kNoon));
    check(em::logPath(kNoon) == std::string(dir) + "/emergency/emergency-20251212.log", "log: the UTC date's file", em::logPath(kNoon));
    check(log.find("2025-12-12 12:00:00Z RX evil") == 0 && log.find('\x1b') == std::string::npos && log.find('\x07') == std::string::npos &&
              log.find("text second") != std::string::npos,
          "log: stamped, control bytes gone, one line", log);
    check(em::appendLog("RX", std::string(450, 'y'), kNoon, err) && readFile(em::logPath(kNoon)).size() > log.size() + 450, "log: long text in lines");
    check(em::appendLog("OPEN", "", kNoon, err), "log: a tag alone");
    check(em::saveForm("../../etc/passwd", "x", kNoon, path, err) && path.find(em::formsDirectory() + "/20251212-120000-") == 0 &&
              path.substr(em::formsDirectory().size() + 1).find('/') == std::string::npos,
          "forms: a hostile name stays in the forms folder", path);
    check(em::saveForm("../../etc/passwd", "y", kNoon, path2, err) && path2 != path && readFile(path) == "x" && readFile(path2) == "y",
          "forms: the same name twice: a second file, the first kept", path2);
    check(em::saveForm("", "z", kNoon, path, err) && path.find("-form") != std::string::npos, "forms: no name = form");
    // A symbolic link where the log goes: refused, nothing written through it.
    const std::string target = std::string(dir) + "/target";
    { std::ofstream t(target.c_str()); }
    const std::time_t next = kNoon + 86400;
    check(symlink(target.c_str(), em::logPath(next).c_str()) == 0 && !em::appendLog("RX", "x", next, err) && readFile(target).empty(),
          "log: never through a symbolic link", err);
    em::Ics213 f = em::ics213Now(kNoon);
    f.subject = "WATER";
    f.message = "line one\nline two\x1b";
    const std::string t = em::ics213Text(f);
    check(f.date == "2025-12-12" && f.time == "12:00Z" && t.find("Subject: WATER\n") != std::string::npos &&
              t.find("Message: line one\nline two\n") != std::string::npos && t.find('\x1b') == std::string::npos,
          "ics213: date and time filled in, the message keeps its lines, safe", t);
}

// ---- the interface

void run(app::Ui& ui, gfx::ui::TestScreen& screen, double seconds) {
    const int frames = static_cast<int>(seconds * 30);
    for (int i = 0; i < frames; ++i) {
        ui.tick();
        screen.advance(1.0 / 30);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
}

bool sameRgb(const gfx::Rgb& a, const gfx::Rgb& b) { return a.r == b.r && a.g == b.g && a.b == b.b; }

const int kStripRowsSeen = 9;  // the band strip's rows (Ui's kStripRows)
// D72: a window too short for the audio panel under the tone waterfall.
const int kShortRows = 26;

// The screen's rows (TestScreen::text(): one line a row).
std::vector<std::string> rowsOf(gfx::ui::TestScreen& screen) {
    std::vector<std::string> rows;
    std::istringstream in(screen.text());
    std::string line;
    while (std::getline(in, line)) rows.push_back(line);
    return rows;
}

// D72: the sound's spectrum on the right half, under the control bar (its
// lowest dB label "-100"; the S-meter's "-100" is above the control bar).
bool soundOnRight(gfx::ui::TestScreen& screen) {
    int fx = -1, fy = -1;
    if (!screen.find("Freq:", fx, fy)) return false;
    const std::vector<std::string> rows = rowsOf(screen);
    for (size_t y = static_cast<size_t>(fy) + 1; y < rows.size(); ++y) {
        const size_t at = rows[y].find("-100", static_cast<size_t>(screen.columns() / 2));
        if (at != std::string::npos) return true;
    }
    return false;
}

// D72: the band spectrum's dB labels at the left edge, between the control
// bar and the tone waterfall: 4 rows keep 2 or more; squeezed to one, at most 1.
int spectrumLabelRows(gfx::ui::TestScreen& screen) {
    int fx = -1, fy = -1, tx = -1, ty = -1;
    if (!screen.find("Freq:", fx, fy) || !screen.find("Tones  0", tx, ty)) return 0;
    const std::vector<std::string> rows = rowsOf(screen);
    int n = 0;
    for (int y = fy + 1; y < ty && y < static_cast<int>(rows.size()); ++y) {
        const std::string& r = rows[static_cast<size_t>(y)];
        const size_t at = r.find_first_not_of(' ');
        if (at != std::string::npos && at <= 4 && r[at] == '-' && at + 1 < r.size() && r[at + 1] >= '0' && r[at + 1] <= '9') ++n;
    }
    return n;
}

void testInterface(bool dump) {
    char dir[] = "/tmp/tuiradio-emgui-XXXXXX";
    if (!mkdtemp(dir)) return;
    setenv("TUIRADIO_CONFIG", dir, 1);
    const char* args[] = {"tuiradio", "--demo", "--no-audio", "-f", "7.100"};
    app::Options o;
    std::string err = app::parse(5, const_cast<char**>(args), o);
    o.findDevices = false;
    app::Store store;
    store.load(err);
    store.set("locator", "GG66");  // Region 2
    std::unique_ptr<app::Source> source = app::makeDemoSource(o.sampleRate, o.radio.frequency);
    app::Radio radio(std::move(source), audio::AudioOutput::createNull());
    if (!radio.start(o.radio, err)) {
        check(false, "radio start", err);
        return;
    }
    {
        app::Ui ui(radio, o, store);
        gfx::ui::TestScreen screen(ui.app(), 160, 50);
        run(ui, screen, 1.0);
        screen.key(gfx::terminal::KeyEscape);  // (the first-run welcome)
        run(ui, screen, 0.3);
        const gfx::Theme& th = ui.app().theme();
        int bx = -1, by = -1;
        const bool found = screen.find("EMERGENCY", bx, by);
        int dx = -1, dy = -1;
        screen.find("Device", dx, dy);
        check(found && by == dy && bx < dx && sameRgb(screen.at(bx, by).bg, th.bad), "button: EMERGENCY first on the toolbar, red",
              screen.row(by < 0 ? 0 : by));
        screen.key('1');
        run(ui, screen, 0.2);
        check(std::abs(radio.settings().frequency - 7100000) < kTolHz, "keys: 1 outside the panel is the mode key (the dial unchanged)");
        check(!radio.recording(), "recording: off before the panel");
        screen.key('E');
        run(ui, screen, 0.5);
        if (dump) std::printf("%s\n", screen.text().c_str());
        check(screen.contains("Channels") && screen.contains("UTC") && screen.contains("Region 2") && screen.contains("REC") &&
                  screen.contains("Received") && screen.contains("Log"),
              "panel: E opens it (clock, region from the locator, REC, channels, received, log)", screen.text());
        check(!screen.contains("Bands") || !screen.contains("Memories"), "panel: the side lists are gone");
        check(screen.contains("146.520") && !screen.contains("145.500"), "panel: Region 2's channels");
        check(radio.recording(), "recording: started by the panel");
        check(sameRgb(screen.at(bx, by).bg, th.text) && sameRgb(screen.at(bx, by).fg, th.bad), "button: inverted while the panel is shown");
        {
            // The big UTC clock (BigText at scale 2: whole cells in the text colour) and the REC light (red).
            int px = -1, py = -1, clockInk = 0, recInk = 0;
            screen.find("EMERGENCY \xE2\x94\x80", px, py);  // the panel's title on its border
            for (int y = py + 1; py >= 0 && y < py + 7; ++y)
                for (int x = 1; x < screen.columns() - 1; ++x) {
                    if (x < 50 && sameRgb(screen.at(x, y).bg, th.text)) ++clockInk;
                    if (x > screen.columns() - 30 && sameRgb(screen.at(x, y).bg, th.bad)) ++recInk;
                }
            check(py > 0 && clockInk > 40 && recInk > 10, "panel: the big clock and the REC light are drawn", std::to_string(clockInk) + " " + std::to_string(recInk));
            // The band strip over the panel, the sound's spectrum in its right quarter.
            int kx = -1, ky = -1;
            const bool sound = screen.find("2k", kx, ky);
            check(sound && ky < py && ky >= py - kStripRowsSeen && kx >= screen.columns() * 3 / 4 - 2,
                  "panel: the band strip on top, the sound in its right quarter", std::to_string(kx) + "," + std::to_string(ky) + " title row " + std::to_string(py));
        }
        // A channel picked stays marked (the row follows the dial).
        screen.key('6');
        run(ui, screen, 0.5);
        {
            int mx = -1, my = -1, ox = -1, oy = -1;
            screen.find("156.800.000", mx, my);
            screen.find("162.550.000", ox, oy);
            check(std::abs(radio.settings().frequency - 156800000) < kTolHz && my > 0 && oy > 0 && !sameRgb(screen.at(mx, my).bg, screen.at(ox, oy).bg),
                  "keys: 6 tunes 156.800 and its row is marked", std::to_string(radio.settings().frequency));
        }
        screen.key('1');
        run(ui, screen, 0.5);
        app::RadioSettings s = radio.settings();
        check(std::abs(s.frequency - 14300000) < kTolHz && s.mode == dsp::Mode::USB && s.squelchDb < -100,
              "keys: 1 tunes 14.300 USB, squelch open", std::to_string(s.frequency));
        const std::time_t now = std::time(0);
        const std::string log = readFile(em::logPath(now));
        check(log.find(" OPEN") != std::string::npos && log.find(" TUNE 14.300.000 USB") != std::string::npos && log.find(" REC") != std::string::npos,
              "log: OPEN, REC and TUNE written", log);
        // The demo's PSK125 station (its tone 1 kHz up, at 14.301) sends a
        // wrapped ICS-213: A (AUTO, "what is this?") finds it, as an operator would.
        screen.key('A');
        bool form = false;
        for (int i = 0; i < 90 && !form; ++i) {
            run(ui, screen, 0.5);
            form = !listDir(em::formsDirectory()).empty();
        }
        const std::vector<std::string> forms = listDir(em::formsDirectory());
        if (dump) std::printf("%s\n%s\n", screen.text().c_str(), readFile(em::logPath(std::time(0))).c_str());
        check(form && forms[0].find("ics213") != std::string::npos && forms[0].find("damaged") == std::string::npos,
              "forms: the demo's wrapped ICS-213 received, checksum good, saved", forms.empty() ? std::string() : forms[0]);
        run(ui, screen, 0.5);
        check(screen.contains("FORM"), "forms: shown in the panel's log", screen.text());
        check(readFile(em::logPath(std::time(0))).find(" RX ") != std::string::npos, "log: received lines written");
        // The ICS-213 form.
        screen.key('M');
        run(ui, screen, 0.3);
        check(screen.contains("Incident") && screen.contains("Approved by") && screen.contains("[ Save ]"), "ics213: M opens the form", screen.text());
        screen.clickText("[ Save ]");
        run(ui, screen, 0.3);
        bool saved = false;
        const std::vector<std::string> after = listDir(em::formsDirectory());
        for (size_t i = 0; i < after.size(); ++i) saved = saved || after[i].find("ICS213.txt") != std::string::npos;
        check(saved && !screen.contains("Approved by"), "ics213: Save writes it and closes the form");
        // The region button cycles; saved.
        ui.app().trigger("emergency.region");
        run(ui, screen, 0.3);
        check(store.get("emergency_region") == "r1" && screen.contains("145.500") && screen.contains("Region 1"), "region: Auto -> R1, saved");
        // A narrow window: the channels over the received text and the log.
        screen.resize(100, 40);
        run(ui, screen, 0.3);
        int cx = -1, cy = -1, rx = -1, ry = -1;
        check(screen.find("Channels", cx, cy) && screen.find("Received", rx, ry) && ry > cy, "panel: narrow, the channels above the received text");
        screen.resize(160, 50);
        run(ui, screen, 0.3);
        // Leave with E: nothing changes.
        const double before = radio.settings().frequency;
        screen.key('E');
        run(ui, screen, 0.3);
        check(!screen.contains("Channels") && radio.recording() && std::abs(radio.settings().frequency - before) < kTolHz,
              "leave: E; the frequency and the recording stay");
        screen.key('E');
        run(ui, screen, 0.3);
        screen.key(gfx::terminal::KeyEscape);
        run(ui, screen, 0.3);
        check(!screen.contains("Channels"), "leave: Esc too");
        // Tones off, a window too short for the audio panel: the band view
        // keeps the sound in its right quarter (the strip's form).
        screen.key('y');
        run(ui, screen, 0.3);
        {
            int kx = -1, ky = -1;
            screen.find("2k", kx, ky);
            check(kx >= 0 && kx < screen.columns() / 2, "minimal: tones off, room for it: the audio panel under the band", std::to_string(kx));
            screen.resize(160, 30);
            run(ui, screen, 0.3);
            // (the band view's quarter: the side lists keep the window's right; its axis
            // may show only 0 and the span, D72, so its "-100" is looked for)
            check(soundOnRight(screen), "minimal: tones off, a short window: the sound in the band view's right quarter", screen.text());
            screen.resize(160, 50);
            screen.key('y');
            run(ui, screen, 0.3);
        }
        // D72: Tones on, the minimal view is the DVB-T2 strip too.
        {
            check(!soundOnRight(screen), "minimal: tones on, room for it: the sound in the audio panel", screen.text());
            screen.resize(160, kShortRows);
            run(ui, screen, 0.5);
            check(soundOnRight(screen), "minimal: tones on, a short window: the sound in the band view's right quarter", screen.text());
            check(spectrumLabelRows(screen) >= 2, "minimal: tones on, a short window: the spectrum keeps its trace (4 rows)",
                  std::to_string(spectrumLabelRows(screen)) + "\n" + screen.text());
            screen.resize(160, 50);
            run(ui, screen, 0.3);
            const double back = radio.settings().frequency;
            radio.tune(14074000);
            ui.app().trigger("decoder.FT8");
            run(ui, screen, 1.0);
            ui.app().trigger("ftx.dashboard");
            run(ui, screen, 1.0);
            check(screen.contains("FT8 dashboard") && soundOnRight(screen), "minimal: FT8 dashboard, tones on: the strip carries the sound",
                  screen.text());
            // (the quarter's frequency axis: round labels kept apart, not "0 5001k1.5k..." nor "875")
            check(!screen.contains("5001k") && !screen.contains("875 ") && !screen.contains("1.75k"),
                  "minimal: the strip's sound axis, round labels with room between them", screen.text());
            ui.app().trigger("ftx.dashboard");
            ui.app().trigger("decoder.off");
            radio.tune(back);
            run(ui, screen, 0.3);
        }
    }
    radio.stop();
}

}  // namespace

int main(int argc, char** argv) {
    const bool dump = argc > 1 && std::strcmp(argv[1], "--dump") == 0;
    testChannels();
    testRegion();
    testWrap();
    testLines();
    testFiles();
    testInterface(dump);
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
