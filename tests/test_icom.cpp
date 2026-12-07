// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_icom.cpp
//  Layer:  Tests
//
//  What this file does
//  -------------------
//  Self-checking test of the ICOM library (src/icom/):
//    - CI-V: frames built and parsed (split across reads, noise between
//      frames, a collision), BCD frequencies both ways, the S-meter scale,
//      the model table;
//    - the user-name / password encoding: a one-to-one substitution;
//    - IcomLan against a simulated radio on loopback (tests/IcomSim.h):
//      wrong password refused, then a full session (login, capabilities,
//      stream request at the rate asked for, CI-V open, frequency read and
//      set, the radio's own dial change, mode, S-meter, audio of the right
//      tone at the right rate) and a polite goodbye (CI-V closed, token
//      given back, streams disconnected);
//    - the ICOM profiles file (src/icom/Profiles.h): add, rename, delete,
//      names checked, the file private (0600), a password with spaces;
//    - app::IcomSource on the simulated radio: the dial and the mode
//      followed, tuning and the mode sent, the S-meter, sound blocks.
// ============================================================================
#include "../src/icom/Civ.h"
#include "../src/icom/IcomLan.h"
#include "../src/icom/Profiles.h"
#include "../src/app/IcomSource.h"
#include "../src/app/Radio.h"
#include "../src/audio/AudioOutput.h"
#include "IcomSim.h"

#include <cstdlib>
#include <fstream>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace {

int failures = 0, checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
}

void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

template <class F>
bool waitFor(F f, int ms) {
    for (int i = 0; i < ms / 10; ++i) {
        if (f()) return true;
        sleepMs(10);
    }
    return f();
}

void testCiv() {
    using namespace icom;
    const std::vector<unsigned char> f = civFrame(0xA4, kController, CmdSetFreq, freqToBcd(14074000));
    const unsigned char want[] = {0xFE, 0xFE, 0xA4, 0xE0, 0x05, 0x00, 0x40, 0x07, 0x14, 0x00, 0xFD};
    check(f == std::vector<unsigned char>(want, want + sizeof want), "CI-V: set 14.074 MHz frame (BCD, least significant first)");
    double hz = 0;
    check(bcdToFreq(&f[5], 5, hz) && hz == 14074000, "CI-V: BCD back to 14 074 000 Hz");
    const std::vector<unsigned char> g = freqToBcd(1296123456.0, 5);
    check(bcdToFreq(&g[0], 5, hz) && hz == 1296123456.0, "CI-V: 1.296 GHz round trip");
    const unsigned char bad[] = {0x0A, 0x00, 0x00, 0x00, 0x00};
    check(!bcdToFreq(bad, 5, hz), "CI-V: a non-BCD digit refused");
    check(bcdToInt(&intToBcd2(241)[0], 2) == 241, "CI-V: two-byte BCD 241");

    // A stream with noise, a split frame and a collision (FC).
    std::vector<unsigned char> s;
    s.push_back(0x55);
    const std::vector<unsigned char> a = civFrame(kController, 0xA4, CmdReadFreq, freqToBcd(7074000));
    s.insert(s.end(), a.begin(), a.end());
    const unsigned char coll[] = {0xFE, 0xFE, 0xA4, 0xFC, 0xFD};
    s.insert(s.end(), coll, coll + sizeof coll);
    const std::vector<unsigned char> b = civFrame(kController, 0xA4, CmdMeter, std::vector<unsigned char>(1, 0x02));
    s.insert(s.end(), b.begin(), b.end());
    CivParser p;
    std::vector<CivFrame> out;
    p.feed(&s[0], 7, out);
    p.feed(&s[7], s.size() - 7, out);
    check(out.size() == 2, "CI-V parser: two frames from noise, a split and a collision");
    if (out.size() == 2) {
        check(out[0].cmd == CmdReadFreq && out[0].from == 0xA4 && out[0].data.size() == 5, "CI-V parser: first frame fields");
        check(bcdToFreq(&out[0].data[0], 5, hz) && hz == 7074000, "CI-V parser: 7.074 MHz");
        check(out[1].cmd == CmdMeter && out[1].data.size() == 1 && out[1].data[0] == 0x02, "CI-V parser: second frame");
    }
    check(std::fabs(meterToDbm(0) + 127) < 0.01 && std::fabs(meterToDbm(120) + 73) < 0.01 && std::fabs(meterToDbm(241) + 13) < 0.01,
          "S-meter: S0 -127 dBm, S9 -73 dBm, S9+60 -13 dBm");
    check(modelByAddress(0x94) && std::string(modelByAddress(0x94)->name) == "IC-7300", "models: 0x94 is the IC-7300");
    check(modelByName("ic705") && modelByName("ic705")->address == 0xA4, "models: 'ic705' found (case and dash ignored)");
    check(modelByName("IC-7300MKII") && modelByName("IC-7300MKII")->address == 0xB6 && modelByName("ic7300mk2") &&
              modelByName("ic7300mk2")->address == 0xB6 && modelByAddress(0xB6) && std::string(modelByAddress(0xB6)->name) == "IC-7300MK2",
          "models: the IC-7300MK2 (or MKII) at B6, apart from the IC-7300");
    check(std::string(modeName(ModeUsb)) == "USB" && std::string(modeName(0x7E)) == "?", "mode names");
}

void testSwr() {
    check(icom::meterToSwr(0) == 1.0 && icom::meterToSwr(48) == 1.5 && icom::meterToSwr(80) == 2.0 && icom::meterToSwr(120) == 3.0,
          "SWR meter: ICOM's points (0 1.0, 48 1.5, 80 2.0, 120 3.0)");
    check(std::fabs(icom::meterToSwr(64) - 1.75) < 1e-9 && icom::meterToSwr(255) > 3 && icom::meterToSwr(-5) == 1.0, "SWR meter: between, beyond, below");
}

void testPasscode() {
    std::set<std::string> seen;
    bool all = true;
    for (int c = 32; c <= 126; ++c) {
        const std::string e = icom::passcode(std::string(1, static_cast<char>(c)));
        all = all && e.size() == 1 && e[0] >= 32 && e[0] <= 126;
        seen.insert(e);
    }
    check(all && seen.size() == 95, "passcode: a one-to-one substitution of printable ASCII");
    check(icom::passcode("aa")[0] != icom::passcode("aa")[1], "passcode: position shifts the substitution");
    check(icom::passcode(std::string(30, 'x')).size() == 16, "passcode: at most 16 characters");
}

void testLan() {
    IcomSim sim;
    if (!sim.start()) {
        check(false, "simulator: loopback sockets");
        return;
    }
    icom::IcomLan::Settings s;
    s.host = "127.0.0.1";
    s.controlPort = sim.controlPort();
    s.user = "ham";
    s.password = "wrong";
    s.sampleRate = 16000;
    std::string err;
    {
        icom::IcomLan bad;
        check(bad.start(s, err), "LAN: start (wrong password)");
        check(!bad.waitStreaming(5000, err), "LAN: wrong password does not stream");
        check(bad.state() == icom::IcomLan::State::Failed && err.find("password") != std::string::npos, "LAN: says why: " + err);
        check(sim.loginFailed && !sim.loggedIn, "simulator: the login was refused");
    }
    s.password = "secret";
    icom::IcomLan lan;
    std::mutex m;
    std::vector<icom::CivFrame> frames;
    icom::CivParser parser;
    std::atomic<std::size_t> samples(0);
    std::atomic<int> rate(0);
    std::vector<short> audio;
    lan.onCiv = [&](const unsigned char* b, std::size_t n) {
        std::lock_guard<std::mutex> lock(m);
        parser.feed(b, n, frames);
    };
    lan.onAudio = [&](const short* pcm, std::size_t n, int r) {
        std::lock_guard<std::mutex> lock(m);
        samples += n;
        rate = r;
        if (audio.size() < 16000) audio.insert(audio.end(), pcm, pcm + n);
    };
    check(lan.start(s, err), "LAN: start");
    const bool up = lan.waitStreaming(8000, err);
    check(up, "LAN: streaming" + (up ? std::string() : ": " + err));
    if (!up) return;
    check(sim.loggedIn, "simulator: logged in with the encoded user and password");
    check(lan.radioName() == "IC-705" && lan.civAddress() == 0xA4, "LAN: radio name and CI-V address from the capabilities");
    check(sim.streamRequests >= 1 && sim.rate == 16000, "LAN: stream asked for at 16 kHz");
    check(sim.civOpened, "simulator: CI-V data opened");

    auto findFrame = [&](unsigned char cmd, icom::CivFrame& out) {
        std::lock_guard<std::mutex> lock(m);
        for (std::size_t i = 0; i < frames.size(); ++i)
            if (frames[i].cmd == cmd) {
                out = frames[i];
                frames.erase(frames.begin() + static_cast<long>(i));
                return true;
            }
        return false;
    };
    icom::CivFrame f;
    double hz = 0;
    check(waitFor([&]() { return findFrame(icom::CmdFreqTransceive, f); }, 2000) && icom::bcdToFreq(&f.data[0], 5, hz) &&
              hz == 14074000,
          "LAN: the radio's frequency announced (14.074 MHz)");
    lan.sendCiv(icom::civFrame(0xA4, icom::kController, icom::CmdSetFreq, icom::freqToBcd(7074000)));
    check(waitFor([&]() { return findFrame(icom::CmdOk, f); }, 2000) && sim.freqHz == 7074000, "LAN: set 7.074 MHz (OK)");
    lan.sendCiv(icom::civFrame(0xA4, icom::kController, icom::CmdReadFreq));
    // (an earlier answer may still be queued: the client asks a silent radio's dial itself)
    check(waitFor([&]() { return findFrame(icom::CmdReadFreq, f) && f.data.size() >= 5 && icom::bcdToFreq(&f.data[0], 5, hz) && hz == 7074000; }, 2000),
          "LAN: read the frequency back");
    lan.sendCiv(icom::civFrame(0xA4, icom::kController, icom::CmdSetMode, std::vector<unsigned char>(1, icom::ModeAm)));
    check(waitFor([&]() { return findFrame(icom::CmdOk, f); }, 2000) && sim.mode == icom::ModeAm, "LAN: set AM");
    lan.sendCiv(icom::civFrame(0xA4, icom::kController, icom::CmdMeter, std::vector<unsigned char>(1, 0x02)));
    check(waitFor([&]() { return findFrame(icom::CmdMeter, f); }, 2000) && f.data.size() == 3 && icom::bcdToInt(&f.data[1], 2) == 120,
          "LAN: S-meter reading (S9)");
    sim.turnDial(10136000);
    check(waitFor([&]() { return findFrame(icom::CmdFreqTransceive, f); }, 2000) && icom::bcdToFreq(&f.data[0], 5, hz) &&
              hz == 10136000,
          "LAN: the radio's own dial change arrives");

    check(waitFor([&]() { return samples >= 16000; }, 3000), "LAN: audio flowing (" + std::to_string(samples.load()) + " samples)");
    check(rate == 16000, "LAN: audio at 16 kHz");
    {
        std::lock_guard<std::mutex> lock(m);
        // The tone's frequency from zero crossings: 1 kHz.
        int crossings = 0;
        for (std::size_t i = 1; i < audio.size(); ++i)
            if ((audio[i - 1] < 0) != (audio[i] < 0)) ++crossings;
        const double tone = audio.empty() ? 0 : crossings / 2.0 / (audio.size() / 16000.0);
        check(std::fabs(tone - 1000) < 30, "LAN: the 1 kHz tone, byte order right (" + std::to_string(static_cast<int>(tone)) + " Hz)");
    }
    lan.stop();
    check(waitFor([&]() { return sim.civClosed && sim.tokenReturned && sim.disconnects >= 3; }, 2000),
          "LAN: goodbye (CI-V closed, token given back, three disconnects)");
    sim.stop();

    // Nobody there: a clear error, quickly enough.
    icom::IcomLan none;
    s.controlPort = sim.controlPort();  // closed now
    check(none.start(s, err), "LAN: start (no radio)");
    const auto t0 = std::chrono::steady_clock::now();
    check(!none.waitStreaming(12000, err) && err.find("does not answer") != std::string::npos, "LAN: no radio: " + err);
    check(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(12), "LAN: gives up after about 10 s");
}

void testProfiles() {
    char dir[] = "/tmp/tuiradio-icom-XXXXXX";
    if (!mkdtemp(dir)) {
        check(false, "profiles: temporary directory");
        return;
    }
    const std::string path = std::string(dir) + "/icom.ini";
    icom::Profiles ps;
    std::string err;
    check(ps.load(path, err) && ps.all().empty(), "profiles: a missing file is an empty list");
    icom::Profile a;
    a.name = "IC-705 shack";
    a.host = "192.168.1.50";
    a.user = "ham";
    a.password = " pass word ";
    a.model = "IC-705";
    check(a.problem().empty() && a.address() == 0xA4, "profiles: valid; CI-V address from the model");
    check(ps.put("", a, err), "profiles: add");
    icom::Profile b;
    b.name = "ic-705 SHACK";
    b.network = false;
    b.serial = "/dev/cu.usbserial-1";
    check(!ps.put("", b, err), "profiles: a name taken (case ignored) refused: " + err);
    b.name = "IC-7300 USB";
    b.civ = 0x94;
    check(ps.put("", b, err) && ps.all().size() == 2, "profiles: second one");
    icom::Profile bad = a;
    bad.name = "evil]\n[x";
    check(!ps.put("", bad, err), "profiles: a name with [ ] refused");
    check(ps.save(path, err), "profiles: saved");
    struct stat st;
    check(stat(path.c_str(), &st) == 0 && (st.st_mode & 0777) == 0600, "profiles: the file is private (0600)");
    icom::Profiles back;
    check(back.load(path, err) && back.all().size() == 2, "profiles: loaded back");
    {
        std::ifstream in(path.c_str());
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        check(text.find("model = AUTO") != std::string::npos && text.find("civ = AUTO") != std::string::npos && text.find("civ = 94") != std::string::npos,
              "profiles: no model or address is written AUTO");
        if (back.all().size() == 2) check(back.all()[1].model.empty() && back.all()[0].civ == 0, "profiles: AUTO read back as AUTO");
    }
    if (back.all().size() == 2) {
        const icom::Profile& x = back.all()[0];
        check(x.name == "IC-705 shack" && x.network && x.host == "192.168.1.50" && x.user == "ham" && x.password == " pass word ",
              "profiles: fields kept (a password with spaces)");
        const icom::Profile& y = back.all()[1];
        check(!y.network && y.serial == "/dev/cu.usbserial-1" && y.civ == 0x94 && y.address() == 0x94, "profiles: USB fields kept");
    }
    icom::Profile renamed = back.all()[0];
    renamed.name = "IC-705 portable";
    check(back.put("IC-705 shack", renamed, err) && back.find("IC-705 shack") < 0 && back.find("ic-705 portable") == 0,
          "profiles: renamed in place");
    check(back.remove("IC-7300 USB") && back.all().size() == 1, "profiles: deleted");
    check(back.save(path, err) && back.load(path, err) && back.all().size() == 1, "profiles: saved again");
    icom::Profile empty;
    empty.name = "x";
    check(!empty.problem().empty(), "profiles: network without an address is a problem: " + empty.problem());
    std::remove(path.c_str());
    rmdir(dir);
}

// icom::ProfileStore: the file as an API (each change written at once).
void testProfileStore() {
    char dir[] = "/tmp/tuiradio-icomstore-XXXXXX";
    if (!mkdtemp(dir)) {
        check(false, "store: temporary directory");
        return;
    }
    const std::string path = std::string(dir) + "/sub/icom.ini";
    icom::ProfileStore radios(path);
    std::vector<icom::Profile> all;
    std::string err;
    check(radios.list(all, err) && all.empty(), "store: no file, no radios");
    icom::Profile p;
    p.name = "IC-705";
    p.host = "192.168.1.50";
    p.user = "ham";
    p.password = "pw";
    check(radios.add(p, err), "store: add (the folder made)" + (err.empty() ? std::string() : ": " + err));
    struct stat st;
    check(stat(path.c_str(), &st) == 0 && (st.st_mode & 0777) == 0600, "store: written at once, mode 0600");
    check(!radios.add(p, err) && err.find("already") != std::string::npos, "store: the same name again refused: " + err);
    icom::Profile noHost = p;
    noHost.name = "broken";
    noHost.host.clear();
    check(!radios.add(noHost, err) && err.find("address") != std::string::npos, "store: an unusable profile refused: " + err);
    // A second store on the same file (another TUIRadio) sees it, and its
    // change is not undone by the first one's next change.
    icom::ProfileStore other(path);
    icom::Profile q;
    check(other.get("ic-705", q, err) && q.host == "192.168.1.50" && q.password == "pw", "store: get (case ignored), from another store");
    icom::Profile usb;
    usb.name = "IC-7300";
    usb.network = false;
    usb.serial = "/dev/cu.usbserial-1";
    check(other.add(usb, err), "store: add from the other one");
    p.host = "192.168.1.51";
    p.name = "IC-705 portable";
    check(radios.update("IC-705", p, err), "store: update with a rename");
    check(radios.list(all, err) && all.size() == 2 && all[0].name == "IC-705 portable" && all[0].host == "192.168.1.51" &&
              all[1].name == "IC-7300",
          "store: both changes kept, renamed in place");
    check(!radios.update("nope", p, err) && err.find("no profile") != std::string::npos, "store: update of a missing one: " + err);
    check(radios.remove("IC-7300", err) && radios.list(all, err) && all.size() == 1, "store: remove");
    check(!radios.remove("IC-7300", err), "store: remove twice refused: " + err);
    check(!radios.get("IC-7300", q, err), "store: get of a removed one");
    std::remove(path.c_str());
    rmdir((std::string(dir) + "/sub").c_str());
    rmdir(dir);
}

void testSource() {
    IcomSim sim;
    if (!sim.start()) {
        check(false, "source: simulator");
        return;
    }
    icom::Profile p;
    p.name = "sim";
    p.host = "127.0.0.1";
    p.port = sim.controlPort();
    p.user = "ham";
    p.password = "secret";
    p.rate = 24000;
    std::unique_ptr<app::Source> src = app::makeIcomSource(p);
    std::string err;
    const bool up = src->start(err);
    check(up, "source: started" + (up ? std::string() : ": " + err));
    if (!up) return;
    check(src->audioSource() && src->sampleRate() == 24000 && src->deviceId() == "icom:sim", "source: an audio source at 24 kHz, icom:sim");
    check(waitFor([&]() { return src->centerFrequency() == 14074000; }, 2000), "source: the radio's dial (14.074 MHz)");
    double hz = 0;
    std::string mode;
    check(waitFor([&]() {
              double h = 0;
              std::string m;
              if (src->takeRadioChange(h, m)) {
                  if (h > 0) hz = h;
                  if (!m.empty()) mode = m;
              }
              return hz == 14074000 && mode == "USB";
          }, 3000),
          "source: dial and mode reported (" + mode + ")");
    std::vector<std::uint8_t> block;
    check(src->queue().pop(block, 2000) && block.size() == 24000 / 50 * 2, "source: 20 ms sound blocks (" + std::to_string(block.size()) + " bytes)");
    {
        src->queue().pop(block, 2000);
        double sum = 0;
        for (std::size_t i = 0; i + 1 < block.size(); i += 2) {
            const double v = static_cast<short>(block[i] | block[i + 1] << 8);
            sum += v * v;
        }
        const double rms = block.empty() ? 0 : std::sqrt(sum / (block.size() / 2));
        check(std::fabs(rms - 8000 / std::sqrt(2.0)) < 300, "source: the tone's level in the blocks (rms " + std::to_string(static_cast<int>(rms)) + ")");
    }
    src->setCenterFrequency(3573000);
    src->setRadioMode("LSB");
    check(waitFor([&]() { return sim.freqHz == 3573000 && sim.mode == icom::ModeLsb; }, 2000), "source: tuned and LSB set on the radio");
    sleepMs(900);  // (past the time a reply crossing our tuning is ignored)
    sim.turnDial(3575500);
    hz = 0;
    check(waitFor([&]() {
              double h = 0;
              std::string m;
              if (src->takeRadioChange(h, m) && h > 0) hz = h;
              return hz == 3575500;
          }, 3000),
          "source: the radio's own dial turned is followed");
    check(waitFor([&]() { return src->name().find("S9") != std::string::npos; }, 2000), "source: S-meter in the name: " + src->name());
    src->stop();
    check(waitFor([&]() { return sim.tokenReturned.load(); }, 2000), "source: stopped politely");
    sim.stop();
    check(app::icomModeFromName("NFM") == icom::ModeFm && app::icomModeToName(icom::ModeWfm) == "WFM" &&
              app::icomModeFromName("SAM") == icom::ModeAm && app::icomModeToName(0x55).empty(),
          "source: mode names both ways");
}

// An IC-7300MK2 as it comes: CI-V transceive off (silent until asked), at
// B6, with a profile that says IC-7300 (whose address is 94): the source
// still connects, asks, and talks to the address the radio reports.
void testQuietRadio() {
    IcomSim sim;
    sim.name = "IC-7300MK2";
    sim.address = 0xB6;
    sim.quiet = true;
    if (!sim.start()) {
        check(false, "quiet radio: simulator");
        return;
    }
    icom::Profile p;
    p.name = "7300";
    p.host = "127.0.0.1";
    p.port = sim.controlPort();
    p.user = "ham";
    p.password = "secret";
    p.model = "IC-7300";
    std::unique_ptr<app::Source> src = app::makeIcomSource(p);
    std::string err;
    const bool up = src->start(err);
    check(up, "quiet radio: connected" + (up ? std::string() : ": " + err + " opened " + std::to_string(sim.civOpened.load()) + " in " + std::to_string(sim.civFramesIn.load()) + " stream " + std::to_string(sim.streamRequests.load())));
    if (!up) return;
    check(waitFor([&]() { return src->centerFrequency() == 14074000; }, 3000), "quiet radio: its dial read by asking");
    check(src->name().find("IC-7300MK2") != std::string::npos, "quiet radio: named by itself: " + src->name());
    src->setCenterFrequency(7046000);
    check(waitFor([&]() { return sim.freqHz == 7046000; }, 2000), "quiet radio: tuned at B6, not the profile model's 94");
    check(src->hasTuner() && src->startTuner() && src->tunerState() == 1, "ATU: TUNE started");
    check(waitFor([&]() { return sim.tunes == 1; }, 1000), "ATU: the radio got 1C 01 02");
    check(waitFor([&]() { return src->tunerState() == 0; }, 4000), "ATU: done once the radio says so");
    check(std::fabs(src->swr() - 1.5) < 0.01, "ATU: the SWR read while it tuned (15 12: 48 = 1.5), kept after: " + std::to_string(src->swr()));
    sim.atu = false;
    check(src->startTuner() && waitFor([&]() { return src->tunerState() == -1; }, 2000), "ATU: a radio without one refuses (NG)");
    // The band scope: turned on, +-500 kHz around the dial; a sweep's peak
    // 100 kHz above it.
    check(waitFor([&]() { return sim.scopeOut && sim.scopeHalfSpan == 500000; }, 2000), "scope: on, data out, +-500 kHz");
    app::Source::ScopeFrame sf;
    check(waitFor([&]() { return src->takeScope(sf); }, 2000) && sf.db.size() == 475 && sf.spanHz == 1e6 && sf.centerHz == sim.freqHz,
          "scope: a whole sweep, 475 levels, 1 MHz around the dial");
    if (sf.db.size() == 475) {
        const std::size_t top = static_cast<std::size_t>(std::max_element(sf.db.begin(), sf.db.end()) - sf.db.begin());
        const double hz = sf.centerHz - sf.spanHz / 2 + (top + 0.5) * sf.spanHz / 475;
        check(std::fabs(hz - (sim.freqHz + 100000)) < 3000 && sf.db[top] - sf.db[0] > 30, "scope: the peak where the radio drew it");
    }
    // Another width: 100 kHz (+-50 kHz) sent at once, the sweeps follow; one
    // the radio does not have is refused.
    check(src->scopeSpans().size() == 8 && src->scopeSpan() == 1e6, "scope span: 8 widths, 1 MHz at first");
    check(src->setScopeSpan(100e3) && waitFor([&]() { return sim.scopeHalfSpan == 50000; }, 2000), "scope span: 100 kHz sent (27 15 00, +-50 kHz)");
    check(waitFor([&]() { return src->takeScope(sf) && sf.spanHz == 100e3; }, 2000), "scope span: the sweeps are 100 kHz wide");
    check(!src->setScopeSpan(123e3) && src->scopeSpan() == 100e3, "scope span: a width the radio lacks refused");
    // The REF level: the radio's -9.5 dB leaves the sweep nearly all 0 (a flat
    // line, weak signals flickering); it is raised until the noise floor shows,
    // the levels shown do not move with it, and the radio's own comes back at
    // the end.
    src->setScopeSpan(1e6);
    auto peakDb = [&]() {
        app::Source::ScopeFrame f;
        if (!waitFor([&]() { return src->takeScope(f) && f.spanHz == 1e6; }, 2000) || f.db.empty()) return -999.0f;
        return *std::max_element(f.db.begin(), f.db.end());
    };
    check(waitFor([&]() { return sim.scopeRef >= -5 && sim.scopeRef <= -2.5; }, 8000), "scope REF: raised until the noise floor shows (-9.5 -> " +
                                                                                       std::to_string(sim.scopeRef.load()) + " dB)");
    sleepMs(1500);
    const double settled = sim.scopeRef;
    check(sim.scopeRef == settled && std::fabs(peakDb() - (-55)) < 1.5, "scope REF: settled, a signal's level unchanged by it (-55 dB)");
    src->stop();
    check(sim.scopeRef == -9.5, "scope REF: the radio's own put back at the end");
    sim.stop();
}

// A radio that ignores the first scope commands (just connected) and keeps
// sweeping as the last session left it (100 kHz): the width and the REF
// level are asked again until they hold.
void testScopeLateRadio() {
    IcomSim sim;
    sim.scopeOut = true;
    sim.scopeHalfSpan = 50000;
    sim.deafMs = 1500;
    if (!sim.start()) {
        check(false, "late scope: simulator");
        return;
    }
    icom::Profile p;
    p.name = "sim";
    p.host = "127.0.0.1";
    p.port = sim.controlPort();
    p.user = "ham";
    p.password = "secret";
    std::unique_ptr<app::Source> src = app::makeIcomSource(p);
    std::string err;
    if (!src->start(err)) {
        check(false, "late scope: started: " + err);
        return;
    }
    check(waitFor([&]() { return sim.scopeHalfSpan == 500000 && sim.scopeRef > -9; }, 8000),
          "late scope: the width and REF level sent again until the radio takes them");
    src->stop();
    check(sim.scopeRef == -9.5, "late scope: the radio's REF level put back");
    sim.stop();
}

// The whole receiver on the simulated radio: TUIRadio's dial follows the
// radio's, the 1 kHz tone shows 1 kHz above it (and not below) when the
// radio has no band scope, tuning and the mode go to the radio.
void testRadio() {
    IcomSim sim;
    sim.hasScope = false;
    if (!sim.start()) {
        check(false, "radio: simulator");
        return;
    }
    icom::Profile p;
    p.name = "sim";
    p.host = "127.0.0.1";
    p.port = sim.controlPort();
    p.user = "ham";
    p.password = "secret";
    app::Radio radio(app::makeIcomSource(p), audio::AudioOutput::createNull());
    app::RadioSettings rs;
    rs.frequency = 100e6;  // (an FM station before: the radio's own dial wins)
    rs.mode = dsp::Mode::WFM;
    std::string err;
    const bool up = radio.start(rs, err, false);
    check(up, "radio: started on the ICOM source" + (up ? std::string() : ": " + err));
    if (!up) return;
    check(waitFor([&]() { return radio.settings().frequency == 14074000 && radio.settings().mode == dsp::Mode::USB; }, 3000),
          "radio: dial and mode from the radio (14.074 MHz USB)");
    check(sim.freqHz == 14074000, "radio: the radio was not retuned to the old 100 MHz");
    app::Snapshot sn;
    const bool peak = waitFor([&]() {
        radio.snapshot(sn);
        if (sn.spectrum.size() < 64 || sn.sampleRate <= 0) return false;
        const double binHz = sn.sampleRate / sn.spectrum.size();
        const std::size_t mid = sn.spectrum.size() / 2, up1k = mid + static_cast<std::size_t>(1000 / binHz + 0.5),
                          down1k = mid - static_cast<std::size_t>(1000 / binHz + 0.5);
        std::size_t best = 0;
        for (std::size_t i = 0; i < sn.spectrum.size(); ++i)
            if (sn.spectrum[i] > sn.spectrum[best]) best = i;
        return (best + 1 >= up1k && best <= up1k + 1) && sn.spectrum[best] - sn.spectrum[down1k] > 30;
    }, 3000);
    {
        std::size_t best = 0;
        for (std::size_t i = 0; i < sn.spectrum.size(); ++i)
            if (sn.spectrum[i] > sn.spectrum[best]) best = i;
        const double binHz = sn.spectrum.empty() ? 0 : sn.sampleRate / sn.spectrum.size();
        check(peak, "radio: the 1 kHz tone at dial + 1 kHz in the spectrum, its mirror 30 dB down (peak " +
                        std::to_string(static_cast<int>((static_cast<double>(best) - sn.spectrum.size() / 2.0) * binHz)) + " Hz, " +
                        std::to_string(sn.spectrum.size()) + " bins)");
    }
    check(sn.centerHz == 14074000 && sn.spectrumSpanHz == 0, "radio: the spectrum's centre is the dial (the sound's: no scope)");
    radio.tune(7074000);
    radio.setMode(dsp::Mode::LSB);
    check(waitFor([&]() { return sim.freqHz == 7074000 && sim.mode == icom::ModeLsb; }, 2000), "radio: tuning and LSB sent to the radio");
    sleepMs(900);
    sim.turnDial(7076000);
    check(waitFor([&]() { return radio.settings().frequency == 7076000; }, 3000), "radio: the radio's dial turned, TUIRadio follows");
    check(radio.sourceName().find("ICOM IC-705 (network 127.0.0.1)") == 0, "radio: name " + radio.sourceName());
    radio.stop();
    sim.stop();
}

// A radio with a band scope: the spectrum is its scope, 1 MHz around the
// dial, not the sound's few kHz.
void testRadioScope() {
    IcomSim sim;
    if (!sim.start()) {
        check(false, "radio scope: simulator");
        return;
    }
    icom::Profile p;
    p.name = "sim";
    p.host = "127.0.0.1";
    p.port = sim.controlPort();
    p.user = "ham";
    p.password = "secret";
    app::Radio radio(app::makeIcomSource(p), audio::AudioOutput::createNull());
    app::RadioSettings rs;
    std::string err;
    if (!radio.start(rs, err, false)) {
        check(false, "radio scope: started: " + err);
        return;
    }
    app::Snapshot sn;
    check(waitFor([&]() {
              radio.snapshot(sn);
              return sn.spectrumSpanHz == 1e6 && sn.spectrumCenterHz == 14074000 && sn.spectrum.size() == 475;
          }, 4000),
          "radio scope: the spectrum is the radio's scope, 1 MHz around the dial, 475 points");
    radio.stop();
    sim.stop();
}

}  // namespace

int main() {
    testCiv();
    testPasscode();
    testSwr();
    testLan();
    testProfiles();
    testProfileStore();
    testSource();
    testQuietRadio();
    testRadio();
    testRadioScope();
    testScopeLateRadio();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
