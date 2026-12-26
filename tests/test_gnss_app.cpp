// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_gnss_app.cpp
//  Layer:  Tests (GNSS in the application, D63-D66)
//
//  What this file checks
//  ---------------------
//  - the GNSS decoder on a simulated sky: its events, status and view, a
//    wrong rate refused, the store snapshot;
//  - the GNSS screen (GnssPanel) from a known view: the sky markers, the
//    bars, the table, the position panel (locator, DOP, CEP), the scatter's
//    circles, the map, the heatmap, a click selecting a satellite;
//  - NMEA out: the targets parsed, TCP (sentences arrive, at most
//    kNmeaMaxClients, a gone client dropped, nothing read from clients),
//    the PTY (a reader gets the sentences; nobody reading never blocks).
// ============================================================================
#include <arpa/inet.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <fstream>
#include <ctime>
#include <cstdlib>
#include <functional>
#include <future>
#include <chrono>
#include <sys/stat.h>
#include <vector>

#include "app/GnssLink.h"
#include "app/GnssPanel.h"
#include "app/Options.h"
#include "app/Radio.h"
#include "audio/AudioOutput.h"
#include "app/NmeaOut.h"
#include "decoders/Gnss.h"
#include "gnss/Nmea.h"
#include "gnss/Rinex.h"
#include "app/DecoderPlan.h"
#include "gnss/SkySimulator.h"

using namespace gnss;

namespace {

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failed;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string fmt(const char* f, double a) {
    char b[160];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

const double kDeg = kGpsPi / 180;
const int kWeek = 2345;
const double kToe = 309600;
const double kTow = 309510 - 3;
const int kTestPortFirst = 41000, kTestPortCount = 200;

SimConfig sky() {
    SimConfig c;
    c.receiver.lat = -23.55052 * kDeg;
    c.receiver.lon = -46.63331 * kDeg;
    c.receiver.height = 762;
    c.week = kWeek;
    c.tow = kTow;
    c.ppm = 1.5;
    c.iono = SkySimulator::typicalIono();
    std::vector<Ephemeris> all = SkySimulator::constellation(kWeek, kToe);
    c.almanacSource = all;
    c.satellites = SkySimulator::visible(all, c, 8, 45);
    return c;
}

void testDecoder() {
    std::printf("\n== The GNSS decoder on a simulated sky\n");
    dec::GnssDecoder d;
    std::vector<std::complex<float> > buf(dec::kGnssBlock);
    // a wrong rate: refused, saying so
    d.processIq(&buf[0], buf.size(), 2.4e6, gnss::kL1Hz, gnss::kL1Hz);
    check(d.status().info.find("2.048 MS/s") != std::string::npos && d.view()->tracked == 0 && d.view()->runSeconds == 0,
          "2.4 MS/s: no receiver (an empty view), the status says why",
          d.status().info);
    SkySimulator s(sky());
    d.setTimestamp(1.7e9);
    std::string text;
    const int blocks = 400;  // 4 s
    for (int i = 0; i < blocks; ++i) {
        s.generate(&buf[0], buf.size());
        d.processIq(&buf[0], buf.size(), dec::kGnssRate, gnss::kL1Hz, gnss::kL1Hz);
        std::string t;
        d.takeText(t);
        text += t;
    }
    std::shared_ptr<const View> v = d.view();
    check(v && v->tracked >= 4, "4 s of 8 satellites at 45 dB-Hz: at least 4 tracked", v ? fmt("%.0f tracked", v->tracked) : "no view");
    check(text.find("GPS ") != std::string::npos && text.find(" tracked, ") != std::string::npos, "the events name each satellite tracked",
          text.substr(0, 80));
    check(d.status().info.find("tracked") != std::string::npos, "the status counts them", d.status().info);
}

View knownView() {
    View v;
    v.serial = 1;
    v.runSeconds = 42;
    const int prns[] = {3, 7, 12, 25, 31};
    const SatState states[] = {SatState::Used, SatState::Used, SatState::Frame, SatState::PullIn, SatState::Predicted};
    for (int i = 0; i < 5; ++i) {
        SatView s;
        s.prn = prns[i];
        s.state = states[i];
        s.inChannel = states[i] != SatState::Predicted;
        s.used = states[i] == SatState::Used;
        s.positionKnown = true;
        s.azimuth = (40 + 70 * i) * kDeg;
        s.elevation = (15 + 15 * i) * kDeg;
        s.cn0 = 30 + 4 * i;
        s.doppler = -2000 + 1000 * i;
        s.codePhase = 100.5 * i;
        s.lockMetric = 0.9;
        s.residual = s.used ? 1.5 : 0;
        v.satellites.push_back(s);
    }
    v.tracked = 3;
    v.used = 2;
    v.haveFix = true;
    v.fix.valid = true;
    v.fix.geo.lat = -23.55052 * kDeg;
    v.fix.geo.lon = -46.63331 * kDeg;
    v.fix.geo.height = 762;
    geodeticToEcef(v.fix.geo, v.fix.ecef);
    v.fix.used = 5;
    v.fix.hdop = 1.2;
    v.fix.vdop = 1.9;
    v.fix.pdop = 2.2;
    v.fix.tdop = 1.1;
    v.fix.gdop = 2.5;
    v.fix.cep = 2.4;
    v.fix.drms2 = 5.9;
    v.fix.sigma = 3;
    v.ttff = 31.5;
    v.start = "cold";
    v.timeKnown = true;
    v.week = kWeek;
    v.tow = kTow;
    v.unixUtc = 1.7e9;
    v.leapFromSatellite = true;
    v.driftKnown = true;
    v.driftPpm = 1.5;
    for (int i = 0; i < 10; ++i) {
        HistoryPoint h;
        for (int k = 0; k < 3; ++k) h.ecef[k] = v.fix.ecef[k] + (i % 3 - 1) * 1.5;
        h.seconds = i;
        v.history.push_back(h);
    }
    v.scope.prn = 3;
    for (int i = 0; i < 100; ++i) v.scope.prompts.push_back(std::complex<float>(i % 2 ? 1.0f : -1.0f, 0.05f));
    v.scope.early = 0.5f;
    v.scope.prompt = 1.0f;
    v.scope.late = 0.5f;
    v.scope.dll.assign(20, 0.01f);
    v.scope.carrierHz = -1234.5;
    v.scope.codeHz = kChipRate + 0.8;
    v.acquisition.prn = 7;
    v.acquisition.found = true;
    v.acquisition.doppler = 1500;
    v.acquisition.metric = 9;
    v.acquisition.threshold = 4;
    v.acquisition.gridColumns = 64;
    v.acquisition.gridRows = 40;
    v.acquisition.gridDopplerLow = -10000;
    v.acquisition.gridDopplerStep = 500;
    v.acquisition.grid.assign(64 * 40, 1.0f);
    v.searches = 5;
    return v;
}

void testPanel() {
    std::printf("\n== The GNSS screen from a known view\n");
    app::GnssPanel p;
    gfx::ui::Layout l = p.layout();
    const View v = knownView();
    const gfx::Theme t = gfx::theme("amber");
    p.update(v, t);
    check(p.sky.markers.size() == 5 && p.sky.markers[0].label == "3" && p.sky.markers[4].filled == false,
          "the sky: every satellite above the horizon, the predicted one hollow", fmt("%.0f markers", p.sky.markers.size()));
    check(p.cn0.bars.size() == 4 && p.cn0.reference == 35, "C/N0 bars for the 4 in a channel, the 35 dB-Hz line",
          fmt("%.0f bars", p.cn0.bars.size()));
    check(p.table.rows.size() == 5 && p.table.rows[0][1] == "USED" && p.table.rows[4][1] == "ALM", "the table: channels first, then predicted");
    check(p.position.value("Locator") == "GG66qk47", "the position panel's locator", p.position.value("Locator"));
    check(p.position.value("DOP").find("H 1.2") == 0 && p.position.value("Accuracy").find("CEP 2.4 m, 2DRMS 5.9 m") == 0,
          "DOP and the CEP / 2DRMS", p.position.value("Accuracy"));
    check(p.position.value("TTFF") == "31.5 s (cold)", "TTFF", p.position.value("TTFF"));
    check(p.positions.points.size() == 10 && p.positions.circles.size() == 2 && p.positions.circles[1].radius == 5.9,
          "the scatter: 10 fixes, CEP and 2DRMS circles");
    check(p.world.map.markers.size() == 1 && p.world.map.markers[0].trail.size() == 10 && std::fabs(p.world.map.centerLat() + 23.55052) < 1e-6,
          "the map: the fix with its trail, centred on it");
    check(p.acquisition.dataRows() == 24 && p.acquisition.dataColumns() == 64 && p.acqLabel.text.find("PRN 7: found") == 0,
          "the heatmap: the 24 Doppler rows around the peak", p.acqLabel.text);
    check(p.iq.points.size() == 100 && p.epl.bars.size() == 3 && p.scopeLabel.text.find("PRN 3") == 0, "the scopes: prompt I/Q and E/P/L");
    int picked = 0;
    p.onSelect = [&](int prn) { picked = prn; };
    p.table.onSelect(2);
    check(picked == 12 && p.selectedPrn() == 12, "a table row selects its satellite");
    p.update(v, t);
    check(p.sky.selected == 2 && p.table.selected == 2, "and the sky and the table show it selected");
    check(p.header.text.find("3D fix, ") == 0, "the header: a normal fix", p.header.text);
    View coarse = v;
    coarse.coarseTime = true;
    p.update(coarse, t);
    check(p.header.text.find("3D fix (coarse time") == 0, "the header: a coarse-time fix says so (R6q.19)", p.header.text);
    View none = v;
    none.haveFix = false;
    none.fix.valid = false;
    none.fix.reason = "3 satellites";
    p.update(none, t);
    check(p.position.value("Fix") == "none: 3 satellites" && p.position.value("Locator").empty(), "no fix: why, and no locator");
    std::vector<std::string> row = app::gnssTableRow(v.satellites[0]);
    check(row.size() == p.table.columns.size() && row[2] == "30", "a table row has every column");
    (void)l;
}

bool readSome(int fd, std::string& out, int ms) {
    pollfd p;
    p.fd = fd;
    p.events = POLLIN;
    if (poll(&p, 1, ms) <= 0) return false;
    char b[4096];
    ssize_t n = read(fd, b, sizeof b);
    if (n <= 0) return false;
    out.append(b, static_cast<std::size_t>(n));
    return true;
}

int connectTo(int port) {
    int c = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in sa;
    std::memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    sa.sin_port = htons(static_cast<uint16_t>(port));
    inet_pton(AF_INET, "127.0.0.1", &sa.sin_addr);
    if (connect(c, reinterpret_cast<sockaddr*>(&sa), sizeof sa) != 0) {
        close(c);
        return -1;
    }
    return c;
}

void testNmea() {
    std::printf("\n== NMEA out\n");
    bool pty = false;
    std::string address, error;
    int port = 0;
    check(app::parseNmeaTarget("pty", pty, address, port, error) && pty, "pty");
    check(app::parseNmeaTarget("tcp:10110", pty, address, port, error) && !pty && port == 10110 && address.empty(), "tcp:10110 (127.0.0.1)");
    check(app::parseNmeaTarget("tcp:0.0.0.0:2947", pty, address, port, error) && address == "0.0.0.0" && port == 2947, "tcp:0.0.0.0:2947");
    const char* bad[] = {"", "tcp:", "tcp:0", "tcp:65536", "tcp:12x", "tcp:host.example:1", "udp:1", "/dev/ttyS0", "tcp::5"};
    int refused = 0;
    for (std::size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) refused += app::parseNmeaTarget(bad[i], pty, address, port, error) ? 0 : 1;
    check(refused == static_cast<int>(sizeof bad / sizeof bad[0]), "bad targets refused (no names, no port 0, nothing but pty / tcp)");
    {  // R6q.20: the output changed while GNSS runs (Settings)
        app::GnssLink link;
        const std::string badNote = link.setNmea("tcp:12x");
        const std::string ptyNote = link.setNmea("pty");
        const bool open = link.nmea().isOpen();
        const std::string offNote = link.setNmea("");
        check(badNote.find("no NMEA output") != std::string::npos && ptyNote.find("NMEA on /dev/") == 0 && open &&
                  offNote == "NMEA output off" && !link.nmea().isOpen(),
              "NMEA reopened from Settings: a bad target said, a pty opened, then closed", badNote + " | " + ptyNote + " | " + offNote);
    }

    const View v = knownView();
    const std::vector<std::string> sentences = nmeaSentences(v);
    app::NmeaOut out;
    int used = 0;
    for (int p = kTestPortFirst; p < kTestPortFirst + kTestPortCount && !used; ++p)
        if (out.open("tcp:" + std::to_string(p), error)) used = p;
    check(used > 0 && out.where() == "127.0.0.1:" + std::to_string(used), "TCP: listening on 127.0.0.1", out.where());
    std::vector<int> c;
    for (int i = 0; i < app::kNmeaMaxClients + 1; ++i) c.push_back(connectTo(used));
    for (int i = 0; i < 100 && out.clients() < app::kNmeaMaxClients; ++i) usleep(10000);
    usleep(50000);
    check(out.clients() == app::kNmeaMaxClients, "at most kNmeaMaxClients at once", fmt("%.0f", out.clients()));
    if (write(c[0], "$PMTK,evil*00\r\n", 15) < 0) {}  // (never read)
    out.send(sentences);
    std::string got;
    while (readSome(c[0], got, 500) && got.size() < 200) {}
    bool allOk = !got.empty();
    std::size_t start = 0, lines = 0;
    while (start < got.size()) {
        std::size_t end = got.find("\r\n", start);
        if (end == std::string::npos) break;
        allOk = allOk && nmeaChecksumOk(got.substr(start, end - start + 2));
        ++lines;
        start = end + 2;
    }
    check(allOk && lines == sentences.size() && got.find("$GPGGA,") != std::string::npos, "a client gets every sentence, checksummed",
          fmt("%.0f lines", static_cast<double>(lines)));
    std::string extra;
    check(!readSome(c.back(), extra, 200) || extra.empty(), "the client over the limit was closed (gets nothing)");
    close(c[1]);
    for (int i = 0; i < 5; ++i) {
        out.send(sentences);
        usleep(20000);
    }
    check(out.clients() == app::kNmeaMaxClients - 1, "a client that went away is dropped at the next send", fmt("%.0f", out.clients()));
    out.close();
    check(!out.isOpen() && connectTo(used) < 0, "closed: the port is free");
    for (std::size_t i = 0; i < c.size(); ++i)
        if (c[i] >= 0 && i != 1) close(c[i]);

    error.clear();
    check(out.open("pty", error), "PTY: opened", error);
    const std::string path = out.where();
    check(path.compare(0, 5, "/dev/") == 0, "its path is printed", path);
    for (int i = 0; i < 2000; ++i) out.send(sentences);  // nobody reading: never blocks, the old ones dropped
    check(true, "2000 seconds of sentences with nobody reading: never blocked");
    int r = ::open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    std::string stale;
    while (readSome(r, stale, 50)) {}
    out.send(sentences);
    std::string fresh;
    readSome(r, fresh, 500);
    check(r >= 0 && fresh.find("$GPGGA,") == 0, "a reader gets fresh sentences, from a sentence's start", fresh.substr(0, 20));
    if (r >= 0) close(r);
    out.close();
}

}  // namespace

// A HackRF as far as the gain stages go (R6q.15): no samples.
class FakeHackRf : public app::Source {
public:
    explicit FakeHackRf(const char* id) : id_(id), rate_(2.048e6), center_(100e6) {
        stages_.lna = 16;
        stages_.vga = 24;
        stages_.amp = false;
        stages_.ampDb = 14;
    }
    bool start(std::string&) { return true; }
    void stop() {}
    std::string name() const { return "HackRF (fake)"; }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        rate_ = hz;
        return true;
    }
    double centerFrequency() const { return center_; }
    bool setCenterFrequency(double hz) {
        center_ = hz;
        return true;
    }
    bool setGain(double) { return true; }
    std::vector<double> gains() const { return std::vector<double>(1, 10.0); }
    bool hasGainStages() const { return true; }
    bool setGainStages(const app::GainStages& g) {
        stages_ = g;
        return true;
    }
    app::GainStages gainStages() const { return stages_; }
    std::string deviceId() const { return id_; }
    app::GainStages stages_;

private:
    std::string id_;
    double rate_, center_;
};

void testGain() {
    std::printf("-- the HackRF's gain for GPS (R6q.15)\n");
    {
        FakeHackRf* rf = new FakeHackRf("hackrf:0000test");
        app::Radio radio(std::unique_ptr<app::Source>(rf), audio::AudioOutput::createNull());
        app::Options o;
        app::GnssLink link;
        const std::string note = link.start(o, radio);
        const app::GainStages g = rf->stages_;
        check(g.amp && g.lna == 32 && g.vga == 50 && note.find("HackRF gain") != std::string::npos,
              "a HackRF: amp on, LNA 32, VGA 50 at the start, said so", note);
        link.stop(radio);
        check(!rf->stages_.amp && rf->stages_.lna == 16 && rf->stages_.vga == 24, "the stop puts the stages back (16 / 24, amp off)");
    }
    {
        FakeHackRf* rf = new FakeHackRf("rtl:0000test");
        app::Radio radio(std::unique_ptr<app::Source>(rf), audio::AudioOutput::createNull());
        app::Options o;
        app::GnssLink link;
        const std::string note = link.start(o, radio);
        check(!rf->stages_.amp && rf->stages_.lna == 16 && note.empty(), "another receiver: its gain left alone");
        link.stop(radio);
    }
}

// --gnss-ephemeris (R6q.19): the orbits nearest to now are taken from a
// RINEX file; an old, broken or missing file is said, never fatal.
const int kFifoWaitSeconds = 2;
const double kTestLatDeg = -23.55, kTestLonDeg = -46.63;  // (GG66qk)
const int kVisibleMin = 4;

int ephemerisCount(const View& v) {
    int n = 0;
    for (std::size_t i = 0; i < v.satellites.size(); ++i) n += v.satellites[i].hasEphemeris ? 1 : 0;
    return n;
}

void testEphemerisFile() {
    char dir[] = "/tmp/tuiradio-gnss-app-XXXXXX";
    if (!mkdtemp(dir)) {
        check(false, "ephemeris file: a temporary folder");
        return;
    }
    setenv("TUIRADIO_CONFIG", dir, 1);
    int week;
    double tow;
    gnss::unixToGps(static_cast<double>(std::time(0)), gnss::kDefaultLeapSeconds, week, tow);
    const double kToeStep = 16;
    const double toe = std::floor(tow / kToeStep) * kToeStep;
    const std::string good = std::string(dir) + "/brdc.nav", old = std::string(dir) + "/old.nav", junk = std::string(dir) + "/junk.nav";
    {
        std::ofstream f(good.c_str());
        f << gnss::formatRinexNav(gnss::SkySimulator::constellation(week, toe), 3);
        std::ofstream o(old.c_str());
        o << gnss::formatRinexNav(gnss::SkySimulator::constellation(week > 0 ? week - 1 : week, toe), 2);
        std::ofstream j(junk.c_str());
        j << "this is not a navigation file\n";
    }
    std::string note;
    std::function<void(dec::Decoder&)> setup = app::gnssSetup("test:1", good, "GG66qk", std::function<void(dec::Decoder&)>(), note);
    check(note.find("32 satellites' orbits from the file") != std::string::npos, "ephemeris file: 32 orbits taken from a fresh file", note);
    dec::GnssDecoder g;
    setup(g);
    app::gnssSetup("test:1", old, "", std::function<void(dec::Decoder&)>(), note);
    check(note.find("none within 4 hours of now") != std::string::npos, "ephemeris file: a week-old file is said to be too old", note);
    app::gnssSetup("test:1", junk, "", std::function<void(dec::Decoder&)>(), note);
    check(note.find("no RINEX header") != std::string::npos, "ephemeris file: a file that is not RINEX is said so", note);
    app::gnssSetup("test:1", std::string(dir) + "/missing.nav", "", std::function<void(dec::Decoder&)>(), note);
    check(note.find("not a file that exists") != std::string::npos, "ephemeris file: a missing file is said so", note);
    // R6q.20: read while GNSS runs (Settings), into a running decoder
    std::vector<gnss::Ephemeris> near;
    check(app::readOrbitFile(good, near, note) && near.size() == 32 && note.find("32 satellites") != std::string::npos,
          "orbit file: 32 orbits read for a running receiver", note);
    check(!app::readOrbitFile(dir, near, note) && near.empty() && note.find("not a file that exists") != std::string::npos,
          "orbit file: a folder is refused", note);
    {  // a FIFO (or a device) must not block the interface: refused at once
        const std::string fifo = std::string(dir) + "/fifo.nav";
        const bool made = mkfifo(fifo.c_str(), 0600) == 0;
        std::future<bool> r = std::async(std::launch::async, [fifo]() {
            std::vector<gnss::Ephemeris> n;
            std::string why;
            return app::readOrbitFile(fifo, n, why);
        });
        const bool quick = r.wait_for(std::chrono::seconds(kFifoWaitSeconds)) == std::future_status::ready;
        if (!quick) {  // (unblock the reader: a writer that opens and closes)
            const int w = open(fifo.c_str(), O_WRONLY | O_NONBLOCK);
            if (w >= 0) close(w);
        }
        const bool refused = !r.get();
        check(made && quick && refused, "orbit file: a FIFO is refused at once, never waited on", quick ? "" : "it blocked");
        std::vector<gnss::Ephemeris> n;
        std::string why;
        check(!app::readOrbitFile("/dev/zero", n, why) && why.find("not a file that exists") != std::string::npos,
              "orbit file: a device (/dev/zero) is refused, not read", why);
        std::remove(fifo.c_str());
    }
    {
        dec::GnssDecoder d;
        std::vector<std::complex<float> > zeros(dec::kGnssBlock);
        d.setTimestamp(static_cast<double>(std::time(0)));
        d.setApproxPosition(kTestLatDeg, kTestLonDeg);  // (the view lists only satellites above the horizon)
        const int kBlocks = 120;  // 1.2 s: a view published
        for (int i = 0; i < kBlocks; ++i) d.processIq(&zeros[0], zeros.size(), dec::kGnssRate, gnss::kL1Hz, gnss::kL1Hz);
        const int before = ephemerisCount(*d.view());
        std::vector<gnss::Ephemeris> orbits;  // (near was emptied by the refusals above)
        app::readOrbitFile(good, orbits, note);
        d.addOrbits(orbits);
        for (int i = 0; i < kBlocks; ++i) d.processIq(&zeros[0], zeros.size(), dec::kGnssRate, gnss::kL1Hz, gnss::kL1Hz);
        const int after = ephemerisCount(*d.view());
        check(before == 0 && after >= kVisibleMin, "orbit file: a running decoder takes them (restarted hot), those above the horizon shown", fmt("%.0f before, ", before) + fmt("%.0f after", after));
    }
    app::gnssSetup("test:1", "", "", std::function<void(dec::Decoder&)>(), note);
    check(note.empty(), "ephemeris file: none asked, nothing said");
    std::remove(good.c_str());
    std::remove(old.c_str());
    std::remove(junk.c_str());
    rmdir(dir);
    unsetenv("TUIRADIO_CONFIG");
}

int main() {
    std::printf("GNSS in the application\n");
    testGain();
    testEphemerisFile();
    testPanel();
    testNmea();
    testDecoder();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
