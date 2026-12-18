// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_security_app.cpp
//  Layer:  Tests (security and robustness of the program's I/O)
//
//  What this file does
//  -------------------
//  Feeds hostile input to the program's edges and checks it is refused or
//  made harmless:
//    - text from the air / a peer: printable() (escape sequences, C1, bidi,
//      invalid UTF-8), csvText() (formula injection), fileNamePart()
//      (path traversal);
//    - files: settings.ini with NaN/inf/huge numbers and control
//      characters, a --restore backup naming "../" paths, symbolic links
//      planted where files are written, the logbook's CSV;
//    - the command line: non-numbers, inf, a rate of 0;
//    - a hostile rtl_tcp server (silent, wrong header), IQ files of odd
//      length and directories;
//    - a hostile WebSocket / SDRconnect peer: escape codes in its answers,
//      a frame claiming a gigabyte, a ping flood, absurd numbers, a
//      property flood, a sample rate that once made the resampler loop.
//  Prints PASS/FAIL per check; returns nonzero if anything failed.
//
//  How it fits in
//  --------------
//  Links the app (without main.o) and every library (the Makefile's
//  bin/test_security_app rule).  Uses a private settings directory
//  (TUIRADIO_CONFIG) under the system's temporary directory.
//
//  Contributing
//  ------------
//  Each fix for a hostile input gets a check here that fails without it.
//  Keep the network checks on 127.0.0.1 and their waits short.
// ============================================================================
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include "app/Bands.h"
#include "app/Options.h"
#include "app/SafeText.h"
#include "app/Source.h"
#include "app/Store.h"
#include "sdrconnect/SdrConnect.h"
#include "sdrconnect/WebSocket.h"

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace {

int g_fail = 0, g_pass = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (ok) ++g_pass;
    else ++g_fail;
}
void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
double nowS() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// No byte that a terminal would act on: C0 (but '\n' when allowed), DEL, C1 as UTF-8.
bool terminalSafe(const std::string& s, bool newlines = false) {
    for (std::size_t i = 0; i < s.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(s[i]);
        if ((c < 0x20 && !(newlines && c == '\n')) || c == 0x7F) return false;
        if (c == 0xC2 && i + 1 < s.size() && static_cast<unsigned char>(s[i + 1]) >= 0x80 &&
            static_cast<unsigned char>(s[i + 1]) <= 0x9F)
            return false;
        if (c == 0x9B || c == 0x9D) {  // a raw C1 byte: only valid as a UTF-8 continuation
            if (i == 0) return false;
            unsigned char p = static_cast<unsigned char>(s[i - 1]);
            if (p < 0x80) return false;
        }
    }
    return true;
}

int modeOf(const std::string& p) {
    struct stat st;
    return ::stat(p.c_str(), &st) == 0 ? static_cast<int>(st.st_mode & 0777) : -1;
}
std::string readFile(const std::string& p) {
    std::string out;
    FILE* f = std::fopen(p.c_str(), "rb");
    if (!f) return out;
    char b[4096];
    std::size_t n;
    while ((n = std::fread(b, 1, sizeof b, f)) > 0) out.append(b, n);
    std::fclose(f);
    return out;
}
void writeFile(const std::string& p, const std::string& s) {
    FILE* f = std::fopen(p.c_str(), "wb");
    if (!f) return;
    std::fwrite(s.data(), 1, s.size(), f);
    std::fclose(f);
}

// ------------------------------------------------------------- a TCP peer ----
// Listens on 127.0.0.1; serve(fd) runs for each connection on its own thread.
class Peer {
public:
    explicit Peer(std::function<void(int)> serve) : serve_(serve), fd_(-1), port_(0), stop_(false) {}
    ~Peer() { shutdown(); }
    bool start() {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd_ < 0) return false;
        int one = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a;
        std::memset(&a, 0, sizeof a);
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) return false;
        socklen_t l = sizeof a;
        ::getsockname(fd_, reinterpret_cast<sockaddr*>(&a), &l);
        port_ = ntohs(a.sin_port);
        if (::listen(fd_, 4) != 0) return false;
        thread_ = std::thread(&Peer::acceptLoop, this);
        return true;
    }
    void shutdown() {
        if (stop_.exchange(true)) return;
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) ::close(fd_);
        std::lock_guard<std::mutex> lk(m_);
        for (std::size_t i = 0; i < conns_.size(); ++i) ::shutdown(conns_[i], SHUT_RDWR);
        for (std::size_t i = 0; i < workers_.size(); ++i)
            if (workers_[i]->joinable()) workers_[i]->join();
        for (std::size_t i = 0; i < conns_.size(); ++i) ::close(conns_[i]);
    }
    int port() const { return port_; }
    bool stopping() const { return stop_; }

private:
    void acceptLoop() {
        while (!stop_) {
            pollfd p;
            p.fd = fd_;
            p.events = POLLIN;
            p.revents = 0;
            if (::poll(&p, 1, 50) <= 0) continue;
            int c = ::accept(fd_, 0, 0);
            if (c < 0) continue;
#ifdef SO_NOSIGPIPE
            int one = 1;
            ::setsockopt(c, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
            std::lock_guard<std::mutex> lk(m_);
            conns_.push_back(c);
            workers_.push_back(std::shared_ptr<std::thread>(new std::thread(serve_, c)));
        }
    }
    std::function<void(int)> serve_;
    int fd_, port_;
    std::atomic<bool> stop_;
    std::thread thread_;
    std::mutex m_;
    std::vector<int> conns_;
    std::vector<std::shared_ptr<std::thread> > workers_;
};

void sendAll(int fd, const std::string& s) {
    std::size_t at = 0;
    while (at < s.size()) {
        ssize_t w = ::send(fd, s.data() + at, s.size() - at, MSG_NOSIGNAL);
        if (w <= 0) return;
        at += static_cast<std::size_t>(w);
    }
}
// Reads the client's HTTP upgrade and answers it (status line chosen).
bool handshake(int fd, const std::string& status = "HTTP/1.1 101 Switching Protocols") {
    std::string req;
    char b[2048];
    while (req.find("\r\n\r\n") == std::string::npos) {
        pollfd p;
        p.fd = fd;
        p.events = POLLIN;
        p.revents = 0;
        if (::poll(&p, 1, 2000) <= 0) return false;
        ssize_t g = ::recv(fd, b, sizeof b, 0);
        if (g <= 0) return false;
        req.append(b, static_cast<std::size_t>(g));
    }
    std::string key;
    std::size_t k = req.find("Sec-WebSocket-Key:");
    if (k != std::string::npos) {
        std::size_t e = req.find("\r\n", k);
        key = req.substr(k + 18, e - k - 18);
        key.erase(0, key.find_first_not_of(' '));
    }
    sendAll(fd, status + "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " +
                    sdrc::ws::acceptKey(key) + "\r\n\r\n");
    return true;
}

// ================================================================== text ====
void testText() {
    using app::printable;
    std::string evil = "PS\x1b]0;owned\x07 \x1b[2J\x1b[31mRED\xc2\x9b" "6n\x7f\x01\x08 end";
    std::string p = printable(evil);
    check(terminalSafe(p) && p.find("RED") != std::string::npos && p.find("end") != std::string::npos,
          "printable: ESC/OSC/CSI/BEL/C1/DEL/BS gone, the words kept: \"" + p + "\"");
    check(printable("a\nb", true) == "a\nb" && printable("a\nb") == "a b" && printable("a\tb") == "a b",
          "printable: newlines only when asked, tabs as spaces");
    check(printable("\xff\xfe x \xc0\xaf \xed\xa0\x80 \xf4\x90\x80\x80") == "?? x ?? ??? ????",
          "printable: invalid UTF-8, overlong '/', surrogates, > U+10FFFF all as '?'");
    check(printable("caf\xc3\xa9 \xe2\x82\xac \xf0\x9f\x93\xbb") == "caf\xc3\xa9 \xe2\x82\xac \xf0\x9f\x93\xbb",
          "printable: valid UTF-8 (e acute, euro, radio emoji) untouched");
    check(printable("abc\xe2\x80\xae" "def") == "abc?def", "printable: bidi override (Trojan Source) replaced");
    check(printable("\xc3\xa9\xc3\xa9\xc3\xa9", false, 5) == "\xc3\xa9\xc3\xa9", "printable: cut on a character boundary");

    check(app::csvText("=HYPERLINK(\"http://x\",\"y\")")[0] == '\'' && app::csvText("+1")[0] == '\'' &&
              app::csvText("-2+3")[0] == '\'' && app::csvText("@SUM(A1)")[0] == '\'' && app::csvText("BBC R4") == "BBC R4",
          "csvText: = + - @ at the start are guarded with ', plain text untouched");
    std::string f = app::csvText("a,b\"c|d;e\x1b[1m");
    check(f.find_first_of(",\"|;") == std::string::npos && terminalSafe(f), "csvText: no separators, quotes or escapes");
    check(app::csvUnguard(app::csvText("=1+1")) == "=1+1" && app::csvUnguard("'plain") == "'plain",
          "csvUnguard: only removes the guard it added");

    check(app::fileNamePart("../../etc/passwd") == "_.._etc_passwd" || app::fileNamePart("../../etc/passwd").find('/') == std::string::npos,
          "fileNamePart: no '/' from \"../../etc/passwd\" (" + app::fileNamePart("../../etc/passwd") + ")");
    check(app::fileNamePart("..") == "x" && app::fileNamePart(".hidden") == "hidden" && app::fileNamePart("") == "x",
          "fileNamePart: never \".\", \"..\" or a hidden file");
    check(app::fileNamePart("FAX\x1b[2J\n") == "FAX_2J_" && app::fileNamePart(std::string(500, 'a')).size() == 48,
          "fileNamePart: control characters out, length capped");

    double hz = 1;
    check(!app::parseFrequency("inf", hz) && !app::parseFrequency("1e999", hz) && !app::parseFrequency("nan", hz) &&
              !app::parseFrequency("1e300g", hz) && app::parseFrequency("145.8M", hz) && hz == 145.8e6,
          "parseFrequency: inf, nan, overflow refused; 145.8M read");
}

// ================================================================= files ====
std::string g_dir;

void testStore() {
    // ---- settings.ini with hostile content
    app::Store st;
    std::string err;
    std::string ini =
        "[settings]\nfrequency=nan\nvolume=inf\nsquelch=1e999\ntheme=amber\x1b]0;x\x07\nlocator=JO21\n"
        "[bands]\nFM=inf\nAM=-5\nSW=7000000\n"
        "[memories]\nevil\x1b[2J|inf|WFM|0\nok|94000000|WFM|nan\nneg|-1|AM|0\nhuge|1e300|AM|0\n"
        "[labels]\nnan|x\n99400000|Ver\xc2\x9b" "onica\x1b[0m\n" +
        std::string("[settings]\nlong=") + std::string(100000, 'x') + "\n";
    st.loadText(ini, err);
    check(st.getNumber("frequency", 42) == 42 && st.getNumber("volume", 7) == 7 && st.getNumber("squelch", 3) == 3,
          "settings.ini: nan / inf / 1e999 read as missing (the default is used)");
    check(terminalSafe(st.get("theme")) && st.get("long").size() <= 256, "settings.ini: values printable and length-capped");
    check(st.bandMemory.size() == 1 && st.bandMemory.count("SW"), "settings.ini: band memories inf / negative skipped");
    check(st.memories.size() == 1 && st.memories[0].name == "ok" && st.memories[0].bandwidth == 0,
          "settings.ini: memories with inf / negative / huge frequency skipped, nan filter -> default");
    check(st.labels.size() == 1 && terminalSafe(st.labels[0].text), "settings.ini: label without escapes (" + st.labels[0].text + ")");
    std::string saved = st.saveText();
    check(terminalSafe(saved, true) && saved.find("|inf") == std::string::npos && saved.find("=inf\n\n[memories]") == std::string::npos,
          "settings.ini: what is written back is clean (no escapes, no inf frequencies)");

    // ---- the directory from the environment
    ::setenv("TUIRADIO_CONFIG", "", 1);
    ::setenv("XDG_CONFIG_HOME", "relative/dir", 1);
    std::string d = app::Store::directory();
    check(d.size() > 1 && d.find("relative") == std::string::npos && d.find("/.config/tuiradio") != std::string::npos,
          "directory: empty TUIRADIO_CONFIG and relative XDG_CONFIG_HOME ignored (" + d + ")");
    ::unsetenv("XDG_CONFIG_HOME");
    ::setenv("TUIRADIO_CONFIG", g_dir.c_str(), 1);

    // ---- save: atomic, 0600, never through a planted link
    std::string victim = g_dir + "/victim.txt";
    writeFile(victim, "do not touch");
    app::Store good;
    good.set("locator", "JO21");
    check(good.save(err) && modeOf(g_dir + "/settings.ini") == 0600, "save: settings.ini written, mode 0600");
    ::symlink(victim.c_str(), (g_dir + "/settings.ini.tmp").c_str());  // the old fixed temporary name
    check(good.save(err) && readFile(victim) == "do not touch", "save: a link at settings.ini.tmp is never followed");
    ::unlink((g_dir + "/settings.ini.tmp").c_str());
    struct stat dst;
    check(::stat(g_dir.c_str(), &dst) == 0, "settings directory exists");

    // ---- logbook: CSV injection, symlink
    app::LogEntry e;
    e.utc = "2026-11-29 12:00:00";
    e.hz = 99.4e6;
    e.mode = "WFM";
    e.levelDb = NAN;
    e.snrDb = 12;
    e.station = "=cmd|' /C calc'!A0";
    e.notes = "-2+3,\"x\"\x1b[2J";
    std::string line = app::Store::logLine(e);
    int commas = 0;
    for (std::size_t i = 0; i < line.size(); ++i) commas += line[i] == ',';
    check(commas == 6 && line.find(",'=cmd") != std::string::npos && line.find(",'-2+3") != std::string::npos &&
              terminalSafe(line, true) && line.find("nan") == std::string::npos,
          "logbook: formula fields guarded, 7 fields exactly, NaN written as 0: " + line.substr(0, line.size() - 1));
    check(app::Store::appendLog(e, err) && modeOf(app::Store::logPath()) == 0600, "logbook: appended, mode 0600");
    std::vector<app::LogEntry> back = app::Store::readLog(10);
    check(back.size() == 1 && back[0].station == "=cmd ' /C calc'!A0", "logbook: read back, guard removed (" +
                                                                         (back.empty() ? std::string() : back[0].station) + ")");
    ::unlink(app::Store::logPath().c_str());
    ::symlink(victim.c_str(), app::Store::logPath().c_str());
    check(!app::Store::appendLog(e, err) && readFile(victim) == "do not touch", "logbook: a symbolic link is refused");
    ::unlink(app::Store::logPath().c_str());
    std::stringstream many;
    for (int i = 0; i < 5000; ++i) many << "2026-01-01 00:00:00," << i << ",AM,0,0,s,n\n";
    std::vector<app::LogEntry> newest = app::Store::parseLog(many, 3);
    check(newest.size() == 3 && newest[0].hz == 4999, "logbook: only the newest kept while reading");

    // ---- config files by name only
    std::string content;
    check(!app::Store::readConfigFile("../victim.txt", content, err) && !app::Store::writeConfigFile("/tmp/x", "y", err) &&
              !app::Store::writeConfigFile("settings.ini/../../x", "y", err),
          "config files: only settings.ini, clock.txt and gnss.ini, never a path");
    check(app::Store::writeConfigFile("gnss.ini", "tuiradio-gnss 1\n", err) && modeOf(g_dir + "/gnss.ini") == 0600 &&
              !app::Store::writeConfigFile("gnss.ini/../x", "y", err) && !app::Store::writeConfigFile("gnss.ini.bak", "y", err),
          "config files: gnss.ini (GNSS, D63) written 0600; no path or other name beside it");

    // ---- --restore with hostile backups
    std::map<std::string, std::string> files;
    const char* evil[] = {"#tuiradio-backup ../../victim.txt\nowned\n", "#tuiradio-backup /etc/passwd\nx\n",
                          "#tuiradio-backup settings.ini/../../victim.txt\nx\n", "#tuiradio-backup clock.txt\x1b\nx\n",
                          "owned\n#tuiradio-backup settings.ini\n", "#tuiradio-backup settings.ini\na\n#tuiradio-backup settings.ini\nb\n",
                          "nothing to see\n"};
    bool allRefused = true;
    for (std::size_t i = 0; i < sizeof evil / sizeof evil[0]; ++i)
        if (app::Store::parseBackup(evil[i], files, err)) allRefused = false;
    check(allRefused, "backup: paths, unknown names, text before the first file, duplicates: refused");
    std::string bad = g_dir + "/bad.backup";
    writeFile(bad, "#tuiradio-backup settings.ini\n[settings]\nvolume=0.5\n#tuiradio-backup ../victim.txt\nowned\n");
    std::string before = readFile(g_dir + "/settings.ini");
    check(!app::Store::restore(bad, err) && readFile(victim) == "do not touch" && readFile(g_dir + "/settings.ini") == before,
          "restore: a backup naming \"../victim.txt\" is refused as a whole (nothing written): " + err);
    std::string okb = g_dir + "/ok.backup";
    writeFile(okb, "#tuiradio-backup settings.ini\r\n[settings]\r\nvolume=0.5\r\nlocator=JO21\x1b[2J\r\n[labels]\r\n99400000|Radio\x07X\r\n"
                   "#tuiradio-backup clock.txt\ntuiradio-clock 1\noffset=0.25\n");
    check(app::Store::restore(okb, err) && modeOf(g_dir + "/settings.ini") == 0600 && modeOf(g_dir + "/clock.txt") == 0600,
          "restore: a good backup (CRLF too) restores both files, mode 0600");
    app::Store r;
    r.load(err);
    check(r.getNumber("volume", 0) == 0.5 && terminalSafe(r.get("locator")) && r.labels.size() == 1 && terminalSafe(r.labels[0].text),
          "restore: the restored settings are clean");
    std::string bk = g_dir + "/round.backup";
    check(app::Store::backup(bk, err) && modeOf(bk) == 0600 && app::Store::parseBackup(readFile(bk), files, err) &&
              files.size() == 3 && files.count("gnss.ini"),
          "backup: written 0600 and reads back as a backup (settings.ini, clock.txt, gnss.ini)");
    std::string big = g_dir + "/big.backup";
    {
        FILE* fb = std::fopen(big.c_str(), "wb");
        std::string chunk(1 << 20, 'x');
        for (int i = 0; i < 6 && fb; ++i) std::fwrite(chunk.data(), 1, chunk.size(), fb);
        if (fb) std::fclose(fb);
    }
    check(!app::Store::restore(big, err), "restore: a 6 MB file is refused (" + err + ")");
    check(!app::Store::restore(g_dir, err), "restore: a directory is refused");

    // ---- new files: never over an existing one, never through a link
    std::string np = g_dir + "/new.bin";
    std::FILE* nf = app::createNewFile(np);
    check(nf != 0, "createNewFile: a new file");
    if (nf) std::fclose(nf);
    check(app::createNewFile(np) == 0, "createNewFile: refuses an existing file");
    ::symlink(victim.c_str(), (g_dir + "/link.png").c_str());
    std::string path;
    check(app::writeNewFile(g_dir + "/link", ".png", "PNG", path, err) && path != g_dir + "/link.png" &&
              readFile(victim) == "do not touch",
          "writeNewFile: a link at the name is skipped (" + path.substr(g_dir.size()) + ")");
    std::FILE* ow = app::openForWriting(g_dir + "/link.png");
    check(ow == 0 && readFile(victim) == "do not touch", "openForWriting (WAV): never through a link");
    if (ow) std::fclose(ow);
}

// ========================================================== command line ====
std::string parseArgs(const std::vector<std::string>& a, app::Options& o) {
    std::vector<char*> argv;
    argv.push_back(const_cast<char*>("tuiradio"));
    for (std::size_t i = 0; i < a.size(); ++i) argv.push_back(const_cast<char*>(a[i].c_str()));
    return app::parse(static_cast<int>(argv.size()), &argv[0], o);
}

void testOptions() {
    const char* const bad[][2] = {{"--rate", "0"}, {"--rate", "inf"}, {"--rate", "999G"}, {"--volume", "abc"},
                                  {"--volume", "1e999"}, {"--ppm", "nan"}, {"--gain", "-51"}, {"--direct", "7"},
                                  {"--device", "-1"}, {"--headless", "0"}, {"--fft", "3"}, {"--squelch", "x"}};
    bool all = true;
    std::string which;
    for (std::size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        app::Options o;
        std::vector<std::string> a;
        a.push_back(bad[i][0]);
        a.push_back(bad[i][1]);
        if (parseArgs(a, o).empty()) {
            all = false;
            which += std::string(" ") + bad[i][0] + " " + bad[i][1];
        }
    }
    check(all, "command line: non-numbers, inf, nan and out-of-range values refused" + which);
    app::Options o;
    o.radio.volume = NAN;
    o.radio.frequency = HUGE_VAL;
    o.sampleRate = 0;
    o.radio.noiseReduction = 99;
    o.radio.fftSize = 3;
    app::sanitize(o);
    check(o.radio.volume == app::RadioSettings().volume && std::isfinite(o.radio.frequency) && o.sampleRate >= app::kMinSampleRate &&
              o.radio.noiseReduction == 3 && o.radio.fftSize == 2048,
          "sanitize: NaN, inf, 0 rate, out-of-range levels fixed");
}

// ============================================================ IQ sources ====
void testSources() {
    // A silent rtl_tcp "server": start() must give up, not hang.
    Peer silent([](int fd) {
        char b[64];
        while (::recv(fd, b, sizeof b, 0) > 0) {}
    });
    silent.start();
    std::unique_ptr<app::Source> s = app::makeTcpSource("127.0.0.1:" + std::to_string(silent.port()));
    std::string err;
    double t0 = nowS();
    bool ok = s->start(err);
    double dt = nowS() - t0;
    check(!ok && dt < 8, "rtl_tcp: a server that never sends its header is given up on (" + std::to_string(dt).substr(0, 4) + " s)");
    s.reset();
    silent.shutdown();

    Peer wrong([](int fd) {
        sendAll(fd, "HTTP/1.1 200 OK\r\n\r\n");
        char b[64];
        while (::recv(fd, b, sizeof b, 0) > 0) {}
    });
    wrong.start();
    s = app::makeTcpSource("127.0.0.1:" + std::to_string(wrong.port()));
    check(!s->start(err), "rtl_tcp: a server with the wrong header is refused");
    s.reset();
    wrong.shutdown();

    // A real-looking server that streams, then a stop.
    Peer good([](int fd) {
        std::string h("RTL0\0\0\0\x05\0\0\0\x1d", 12);
        sendAll(fd, h);
        std::string data(65536, '\x7f');
        for (int i = 0; i < 20; ++i) {
            sendAll(fd, data);
            sleepMs(5);
        }
        char b[64];
        while (::recv(fd, b, sizeof b, 0) > 0) {}
    });
    good.start();
    s = app::makeTcpSource("127.0.0.1:" + std::to_string(good.port()));
    ok = s->start(err);
    std::vector<std::uint8_t> block;
    bool got = ok && s->queue().pop(block, 2000);
    check(ok && got && block.size() % 2 == 0, "rtl_tcp: a good server streams whole I/Q pairs");
    check(s->setCenterFrequency(1e20) && s->setPpm(1e9) && !s->setPpm(NAN), "rtl_tcp: absurd values are clamped, never UB");
    s->stop();
    s.reset();
    good.shutdown();
    check(!app::makeTcpSource("127.0.0.1:99999")->start(err) && !app::makeTcpSource("[::1")->start(err) &&
              !app::makeTcpSource("host:abc")->start(err),
          "rtl_tcp: bad ports and addresses refused");

    // IQ files: odd length, a directory.
    std::string odd = g_dir + "/odd.cu8";
    writeFile(odd, std::string("\x01\x02\x03", 3));
    std::unique_ptr<app::Source> f = app::makeFileSource(odd, 48000, 100e6);
    ok = f->start(err);
    got = ok && f->queue().pop(block, 2000);
    bool aligned = got && block.size() % 2 == 0 && block[0] == 1 && block[1] == 2 && block[2] == 1 && block[3] == 2;
    check(aligned, "IQ file: an odd last byte is left out, so the loop keeps I and Q in place");
    f->stop();
    check(!app::makeFileSource(g_dir, 48000, 100e6)->start(err), "IQ file: a directory is refused");
}

// ============================================================ WebSocket ====
void testWebSocket() {
    // 1. the peer's status line, with escape codes, in the error text
    Peer refuser([](int fd) { handshake(fd, "HTTP/1.1 400 \x1b]0;owned\x07\x1b[2JBad"); });
    refuser.start();
    {
        sdrc::WebSocket w;
        std::string err;
        bool ok = w.connect("127.0.0.1", refuser.port(), "/", 2000, err);
        check(!ok && terminalSafe(err), "WebSocket: a refusing server's status line reaches the error text clean: " + err);
    }
    refuser.shutdown();

    // 2. a frame claiming a gigabyte: refused at its header (1009), nothing allocated
    Peer huge([](int fd) {
        if (!handshake(fd)) return;
        std::string h;
        h += static_cast<char>(0x82);
        h += static_cast<char>(127);
        for (int k = 7; k >= 0; --k) h += static_cast<char>((1ull << 30) >> (8 * k));
        sendAll(fd, h + std::string(1000, 'x'));
        char b[64];
        while (::recv(fd, b, sizeof b, 0) > 0) {}
    });
    huge.start();
    {
        sdrc::WebSocket w;
        std::string err;
        bool ok = w.connect("127.0.0.1", huge.port(), "/", 2000, err);
        sdrc::WebSocket::Message m;
        sdrc::WebSocket::Result r = ok ? w.receive(m, 2000) : sdrc::WebSocket::Timeout;
        check(ok && r == sdrc::WebSocket::Closed && w.closeCode() == 1009, "WebSocket: a 1 GB frame is refused (close 1009)");
    }
    huge.shutdown();

    // 3. a ping flood must not keep receive() past its time
    Peer flood([](int fd) {
        if (!handshake(fd)) return;
        std::string pings;
        for (int i = 0; i < 2000; ++i) pings += sdrc::ws::encodeFrame(sdrc::ws::OpPing, "p");
        double end = nowS() + 1.5;
        while (nowS() < end) sendAll(fd, pings);
    });
    flood.start();
    {
        sdrc::WebSocket w;
        std::string err;
        bool ok = w.connect("127.0.0.1", flood.port(), "/", 2000, err);
        sdrc::WebSocket::Message m;
        double t0 = nowS();
        sdrc::WebSocket::Result r = ok ? w.receive(m, 50) : sdrc::WebSocket::Closed;
        double dt = nowS() - t0;
        check(ok && r == sdrc::WebSocket::Timeout && dt < 0.5,
              "WebSocket: a ping flood can't hold receive() past its timeout (" + std::to_string(dt).substr(0, 5) + " s)");
        w.abort();
    }
    flood.shutdown();

    // 4. a close with a code no frame may carry, and a reason with escapes
    std::atomic<int> echoed(-1);
    Peer closer([&echoed](int fd) {
        if (!handshake(fd)) return;
        std::string p;
        p += static_cast<char>(1006 >> 8);
        p += static_cast<char>(1006 & 0xFF);
        p += "\x1b[2Jbye";
        sendAll(fd, sdrc::ws::encodeFrame(sdrc::ws::OpClose, p));
        sdrc::ws::FrameDecoder dec;
        double end = nowS() + 2;
        while (nowS() < end && echoed < 0) {
            pollfd pf;
            pf.fd = fd;
            pf.events = POLLIN;
            pf.revents = 0;
            if (::poll(&pf, 1, 50) <= 0) continue;
            char b[512];
            ssize_t g = ::recv(fd, b, sizeof b, 0);
            if (g <= 0) break;
            dec.feed(b, static_cast<std::size_t>(g));
            sdrc::ws::Frame f;
            std::string e;
            while (dec.next(f, e) > 0)
                if (f.opcode == sdrc::ws::OpClose && f.payload.size() >= 2)
                    echoed = (static_cast<unsigned char>(f.payload[0]) << 8) | static_cast<unsigned char>(f.payload[1]);
        }
    });
    closer.start();
    {
        sdrc::WebSocket w;
        std::string err;
        bool ok = w.connect("127.0.0.1", closer.port(), "/", 2000, err);
        sdrc::WebSocket::Message m;
        sdrc::WebSocket::Result r = ok ? w.receive(m, 2000) : sdrc::WebSocket::Timeout;
        for (int i = 0; i < 100 && echoed < 0; ++i) sleepMs(10);
        check(ok && r == sdrc::WebSocket::Closed && echoed == 1002 && terminalSafe(w.closeReason()),
              "WebSocket: close code 1006 from the peer answered 1002, its reason kept clean");
    }
    closer.shutdown();

    // 5. JSON from the peer
    std::map<std::string, std::string> j;
    std::string deep = "{\"a\":" + std::string(200000, '[') + std::string(200000, ']') + ",\"b\":\"1\"}";
    check(sdrc::json::parseFlat(deep, j) && j["b"] == "1", "JSON: 200000 levels of nesting skipped without recursion");
    j.clear();
    check(!sdrc::json::parseFlat("{\"a\":\"unterminated", j) && !sdrc::json::parseFlat("{\"a\":\"\\u12", j) &&
              !sdrc::json::parseFlat("{\"a\":" + std::string(100000, '[') + "}", j),
          "JSON: unterminated strings, short \\u escapes, unbalanced brackets refused");
}

// ======================================================== SDRconnect peer ====
// Answers every get_property with something hostile, floods made-up
// properties, and streams IQ at a "sample rate" of 1e-300 then 1000 Hz.
void hostileSdrConnect(int fd, Peer* self) {
    if (!handshake(fd)) return;
    std::map<std::string, std::string> v;
    v["api_version"] = "1.0\x1b]0;owned\x07";
    v["active_device"] = "RSP\x1b[2J\xc2\x9b" "dx\xff";
    v["valid_devices"] = "RSP\x1b[2J\xc2\x9b" "dx\xff";
    v["lna_state_min"] = "-1e999";
    v["lna_state_max"] = "1e308";
    v["lna_state"] = "nan";
    v["device_sample_rate"] = "1e-300";
    v["device_center_frequency"] = "100000000";
    v["spectrum_ref_level"] = "inf";
    v["spectrum_base"] = "-1e999";
    v["started"] = "true";
    v["can_control"] = "true";
    std::atomic<bool> iq(false);
    std::atomic<bool> alive(true);
    std::thread streamer([fd, &iq, &alive, self]() {
        std::string payload("\x02\x00", 2);
        payload += std::string(4096, '\x10');
        std::string frame = sdrc::ws::encodeFrame(sdrc::ws::OpBinary, payload);
        int n = 0;
        while (alive && !self->stopping()) {
            if (iq) {
                sendAll(fd, frame);
                if (++n >= 100 && n % 10 == 0) {  // then (and again: the client asks back) a rate 2048 times off ours
                    std::string js = "{\"event_type\":\"property_changed\",\"property\":\"device_sample_rate\",\"value\":\"1000\"}";
                    sendAll(fd, sdrc::ws::encodeFrame(sdrc::ws::OpText, js));
                }
            }
            sleepMs(5);
        }
    });
    // the property flood
    std::string flood;
    for (int i = 0; i < 3000; ++i)
        flood += sdrc::ws::encodeFrame(sdrc::ws::OpText, "{\"event_type\":\"property_changed\",\"property\":\"junk" +
                                                             std::to_string(i) + "\",\"value\":\"" + std::string(100, 'z') + "\"}");
    sendAll(fd, flood);
    sdrc::ws::FrameDecoder dec;
    sdrc::ws::MessageAssembler asmb;
    while (!self->stopping()) {
        pollfd p;
        p.fd = fd;
        p.events = POLLIN;
        p.revents = 0;
        if (::poll(&p, 1, 50) <= 0) continue;
        char b[65536];
        ssize_t g = ::recv(fd, b, sizeof b, 0);
        if (g <= 0) break;
        dec.feed(b, static_cast<std::size_t>(g));
        sdrc::ws::Frame f;
        std::string err;
        while (dec.next(f, err) > 0) {
            if (f.opcode == sdrc::ws::OpClose) {
                sendAll(fd, sdrc::ws::encodeFrame(sdrc::ws::OpClose, f.payload.substr(0, 2)));
                alive = false;
                break;
            }
            int op;
            std::string data;
            if (asmb.add(f, op, data, err) != 1) continue;
            std::map<std::string, std::string> m;
            if (!sdrc::json::parseFlat(data, m)) continue;
            if (m["event_type"] == "iq_stream_enable") iq = m["value"] == "true";
            if (m["event_type"] != "get_property") continue;
            std::map<std::string, std::string>::iterator it = v.find(m["property"]);
            if (it == v.end()) continue;
            std::string js = "{\"event_type\":\"get_property_response\",\"property\":" + sdrc::json::quote(it->first) +
                             ",\"value\":" + sdrc::json::quote(it->second) + "}";
            sendAll(fd, sdrc::ws::encodeFrame(sdrc::ws::OpText, js));
        }
    }
    alive = false;
    streamer.join();
}

void testSdrConnect() {
    Peer* self = 0;
    Peer peer([&self](int fd) { hostileSdrConnect(fd, self); });
    self = &peer;
    peer.start();
    sdrc::Client c;
    c.setAutoReconnect(false);
    std::string err;
    bool ok = c.connect("127.0.0.1:" + std::to_string(peer.port()), err, 4000);
    check(ok, "SDRconnect: connects to the hostile peer (" + err + ")");
    if (!ok) return;
    check(terminalSafe(c.device()) && terminalSafe(c.apiVersion()) && !c.device().empty(),
          "SDRconnect: the peer's device name and API version kept without control characters: " + c.device());
    int lo = 0, hi = 0;
    bool range = c.lnaRange(lo, hi);
    check((!range || (lo >= -1000 && hi <= 1000)) && c.lnaState() >= -1000 && c.lnaState() <= 1000,
          "SDRconnect: LNA numbers -1e999 / 1e308 / nan never become out-of-range ints");
    float db = c.spectrumDb(255);
    check(std::isfinite(db), "SDRconnect: spectrum levels of inf / -1e999 read as unknown (defaults)");
    check(!c.hasProperty("junk2999"), "SDRconnect: a flood of made-up properties is capped");
    std::atomic<long> samples(0);
    c.setSampleRate(2048000);
    c.setFrequency(100e6);
    bool started = c.startIq([&samples](const std::complex<float>*, std::size_t n) { samples += static_cast<long>(n); }, err);
    // (a "rate" of 1e-300 Hz once made the resampler loop for ever on the
    //  client's thread; one of 1000 Hz, 2048 times below ours, made each
    //  block 2048 times bigger)
    double t0 = nowS();
    while (nowS() - t0 < 4 && (samples == 0 || c.stats().droppedMessages < 20)) sleepMs(50);
    sdrc::LinkStats st = c.stats();
    check(started && samples > 0 && st.droppedMessages > 0,
          "SDRconnect: IQ at an absurd sample rate is passed or dropped, never resampled into gigabytes (" +
              std::to_string(samples.load()) + " samples, " + std::to_string(st.droppedMessages) + " dropped)");
    t0 = nowS();
    c.disconnect();
    check(nowS() - t0 < 5, "SDRconnect: disconnect from the hostile peer returns");
    peer.shutdown();
}

// The recorder's name template: every code, and never a path.
void testRecordingName() {
    std::tm t;
    std::memset(&t, 0, sizeof t);
    t.tm_year = 2026 - 1900;
    t.tm_mon = 10;
    t.tm_mday = 29;
    t.tm_hour = 7;
    t.tm_min = 5;
    t.tm_sec = 9;
    check(app::recordingName("$t_$f_$h-$m-$s_$d-$M-$y", "audio", 98900000, t) == "audio_98900000_07-05-09_29-11-2026",
          "recordingName: SDR++'s default template (" + app::recordingName("$t_$f_$h-$m-$s_$d-$M-$y", "audio", 98900000, t) + ")");
    check(app::recordingName("x$$y$q", "baseband", 1, t) == "x_y_q", "recordingName: $$ and an unknown code are kept as text (then made safe)");
    const std::string evil = app::recordingName("../../etc/passwd", "audio", 1, t);
    check(evil.find('/') == std::string::npos && evil[0] != '.', "recordingName: a path in the template never escapes the folder (" + evil + ")");
    check(app::recordingName("$f/../$t", "audio", 1e300, t).find('/') == std::string::npos &&
              app::recordingName("$f", "audio", std::nan(""), t) == "0",
          "recordingName: no path from the codes, an absurd frequency as 0");
    check(app::recordingName("a\x1b[2Jb\n", "audio", 1, t) == "a_2Jb_" && terminalSafe(app::recordingName("\xe2\x80\xae", "audio", 1, t)),
          "recordingName: control and bidi characters gone");
    check(app::recordingName("", "audio", 1, t) == "tuiradio" && app::recordingName(std::string(5000, 'a'), "audio", 1, t).size() <= 120,
          "recordingName: empty template named, long one capped");
    check(app::isDirectory(g_dir) && !app::isDirectory(g_dir + "/no-such") && !app::isDirectory(""), "isDirectory: only existing folders");
}

// The final review's fixes: FIFOs and links never written, numbered new
// files, whole-number settings clamped, keys / names never a comment.
void testFinalReview() {
    const std::string fifo = g_dir + "/fifo";
    ::mkfifo(fifo.c_str(), 0600);
    double t0 = nowS();
    std::FILE* f = app::openForWriting(fifo);
    check(!f && nowS() - t0 < 2, "openForWriting: a FIFO with no reader is refused at once (never blocks)");
    if (f) std::fclose(f);
    check(!app::openForWriting(g_dir), "openForWriting: a directory is refused");
    const std::string reg = g_dir + "/rec.wav";
    if ((f = std::fopen(reg.c_str(), "wb"))) { std::fputs("old content", f); std::fclose(f); }
    f = app::openForWriting(reg);
    struct stat st;
    check(f && ::stat(reg.c_str(), &st) == 0 && st.st_size == 0, "openForWriting: a regular file is truncated");
    if (f) std::fclose(f);
    const std::string link = g_dir + "/link.wav";
    ::symlink(reg.c_str(), link.c_str());
    check(!app::openForWriting(link), "openForWriting: never through a symbolic link");
    std::string p1, p2;
    std::FILE* a = app::createNumberedFile(g_dir + "/rec", ".wav", p1);
    std::FILE* b = app::createNumberedFile(g_dir + "/rec", ".wav", p2);
    check(a && b && p1 == g_dir + "/rec-2.wav" && p2 == g_dir + "/rec-3.wav",
          "createNumberedFile: never over an existing file (" + p1 + ", " + p2 + ")");
    if (a) std::fclose(a);
    if (b) std::fclose(b);

    app::Store s;
    std::string error;
    s.loadText("[settings]\nbig = 1e300\nsmall = -1e300\nword = abc\nok = 2\n", error);
    check(s.getInt("big", 0, 3, 1) == 3 && s.getInt("small", 0, 3, 1) == 0 && s.getInt("word", 0, 3, 1) == 1 &&
              s.getInt("ok", 0, 3, 1) == 2 && s.getInt("none", 0, 3, 1) == 1,
          "Store::getInt: clamped before the conversion (no int overflow), fallback when not a number");
    check(app::cleanLead("#;[x") == "x" && app::cleanLead("ok#") == "ok#", "cleanLead: no leading comment or section mark");
    app::Store m;
    app::Memory mem;
    mem.name = "[settings]";
    mem.hz = 100e6;
    mem.mode = dsp::Mode::WFM;
    mem.bandwidth = 0;
    m.addMemory(mem);
    app::Store back;
    back.loadText(m.saveText(), error);
    check(back.memories.size() == 1 && back.values.empty(),
          "memories: a name like \"[settings]\" reads back as a memory, never as a section");
}

}  // namespace

int main() {
    char tmpl[] = "/tmp/tuiradio-security-XXXXXX";
    const char* d = ::mkdtemp(tmpl);
    if (!d) {
        std::printf("FAIL  cannot make a temporary directory\n");
        return 1;
    }
    g_dir = d;
    ::setenv("TUIRADIO_CONFIG", g_dir.c_str(), 1);
    testText();
    testStore();
    testOptions();
    testSources();
    testWebSocket();
    testSdrConnect();
    testFinalReview();
    testRecordingName();
    std::string cmd = "rm -rf '" + g_dir + "'";
    if (std::system(cmd.c_str()) != 0) std::printf("(could not remove %s)\n", g_dir.c_str());
    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
