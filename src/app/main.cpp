// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/main.cpp
//  Layer:  Application (entry point)
//
//  What this file does
//  -------------------
//  Parses the command line, lists sticks (--list), builds the source and
//  the sound output, starts the Radio, and runs either the terminal
//  interface (Ui) or the headless loop (--headless N: one status line per
//  second, for tests, scripts and remote checks).
//
//  Contributing
//  ------------
//  Everything printed here that came from the air or a peer (RDS, decoded
//  text, device names) goes through printable(); --backup / --restore go
//  through Store (only settings.ini and clock.txt, never a path from the
//  file); SIGPIPE is ignored (a closed pipe or socket is an error to
//  handle, not a reason to die).
// ============================================================================
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include <signal.h>

#include <ctime>
#include <graphicx/png.h>

#include <sys/stat.h>
#include <sys/time.h>


#include "../decoders/Clock.h"
#include "../decoders/vara/Vara.h"
#include "../hackrf/HackRf.h"
#include "../msisdr/MsiSdr.h"
#include "../rtlsdr/RtlSdr.h"
#include "Bands.h"
#include "Options.h"
#include "Radio.h"
#include "DecoderPlan.h"
#include "GnssLink.h"
#include "SafeText.h"
#include "ServerRadio.h"
#include "Store.h"
#include "Ui.h"

namespace {

volatile sig_atomic_t gStop = 0;
void onSignal(int) { gStop = 1; }

void listUsb(const char* what, const char* option, const std::vector<usb::DeviceInfo>& found) {
    std::printf("%s (%s N):\n", what, option);
    if (found.empty()) std::printf("  none\n");
    for (size_t i = 0; i < found.size(); ++i) {
        const usb::DeviceInfo& d = found[i];
        std::printf("  [%zu] %04x:%04x  %s / %s  serial %s\n", i, d.vendorId, d.productId,
                    app::printable(d.manufacturer).c_str(), app::printable(d.product).c_str(),
                    app::printable(d.serial).c_str());
    }
}

int listSticks() {
    std::vector<usb::DeviceInfo> sticks = rtlsdr::RtlSdr::find();
    std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
    std::vector<usb::DeviceInfo> msi = msisdr::MsiSdr::find();
    listUsb("RTL-SDR sticks", "--device", sticks);
    listUsb("HackRF boards", "--hackrf", boards);
    listUsb("MSi2500 boards (MSI.SDR, SDRplay RSP1)", "--msi", msi);
    return sticks.empty() && boards.empty() && msi.empty() ? 1 : 0;
}

// Headless pictures (FAX, SSTV): kept row by row and saved as PNG when the
// next picture starts and at the end (unattended fax archiving).
struct PictureSaver {
    // A picture is at most this many rows (a fax chart is ~1800): a row
    // number from a confused decoder can't make it allocate gigabytes.
    static const int kMaxRows = 8192;
    unsigned id;
    int width;
    std::vector<std::vector<unsigned char> > rows;
    PictureSaver() : id(~0u), width(0) {}
    void save(const std::string& kind) {
        if (rows.empty() || width <= 0) return;
        gfx::Image img(width, static_cast<int>(rows.size()));
        for (size_t y = 0; y < rows.size(); ++y)
            for (int x = 0; x < width; ++x)
                img.set(x, static_cast<int>(y), gfx::rgb(rows[y][x * 3], rows[y][x * 3 + 1], rows[y][x * 3 + 2]));
        std::time_t now = std::time(0);
        char name[64] = "00000000-000000";
        std::tm local;
        if (::localtime_r(&now, &local)) std::strftime(name, sizeof(name), "%Y%m%d-%H%M%S", &local);
        // A new file (never over another, never through a link).
        std::string path, error;
        if (app::writeNewFile("tuiradio-" + app::fileNamePart(kind) + "-" + name + "-" + std::to_string(id), ".png",
                              gfx::encodePng(img), path, error)) std::printf("picture saved: %s (%dx%d)\n", path.c_str(), width, static_cast<int>(rows.size()));
        else std::printf("picture not saved: %s\n", error.c_str());
        rows.clear();
    }
    void add(const std::vector<dec::PictureLine>& lines, const std::string& kind) {
        for (size_t i = 0; i < lines.size(); ++i) {
            const dec::PictureLine& l = lines[i];
            if (l.picture != id) {
                save(kind);
                id = l.picture;
                width = static_cast<int>(l.rgb.size() / 3);
            }
            if (l.row < 0 || l.row >= kMaxRows || width <= 0) continue;
            if (static_cast<size_t>(l.row) >= rows.size())
                rows.resize(static_cast<size_t>(l.row) + 1, std::vector<unsigned char>(static_cast<size_t>(width) * 3, 0));
            rows[static_cast<size_t>(l.row)] = l.rgb;
            rows[static_cast<size_t>(l.row)].resize(static_cast<size_t>(width) * 3, 0);
        }
    }
};

int headless(app::Radio& radio, const app::Options& o, app::Store& store) {
    PictureSaver pictures;
    signal(SIGINT, onSignal);
    signal(SIGTERM, onSignal);
    app::RadioSettings s = radio.settings();
    std::printf("source: %s\naudio: %s\ntuned: %s Hz %s\n", app::printable(radio.sourceName()).c_str(), app::printable(radio.audioName()).c_str(),
                app::formatFrequency(s.frequency).c_str(), dsp::modeName(s.mode));
    if (!radio.sourceAdvice().empty()) std::printf("warning: %s\n", radio.sourceAdvice().c_str());
    std::fflush(stdout);
    if (!o.recordTs.empty()) {
        std::string error, used;
        if (radio.startTsRecording(o.recordTs, error, false, &used)) std::printf("recording the transport stream to %s\n", used.c_str());
        else std::printf("cannot record the transport stream: %s\n", app::printable(error).c_str());
    }
    // GNSS (D66): NMEA, gnss.ini, the first fix's locator.
    app::GnssLink gnssLink;
    dec::Kind wanted = dec::Kind::Cw;
    const bool gnssOn = !o.decoder.empty() && dec::parseKind(o.decoder, wanted) && wanted == dec::Kind::Gnss;
    if (gnssOn) {
        const std::string note = gnssLink.start(o, radio);
        if (!note.empty()) std::printf("GNSS: %s\n", app::printable(note).c_str());
        std::fflush(stdout);
    }
    std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
    int second = 0;
    unsigned reconnects = 0;
    // TV pictures shown (the UI's 10 Hz look at the newest one), counted per second.
    std::shared_ptr<const dec::Decoder::VideoFrame> lastVideo;
    unsigned videoShown = 0;
    unsigned refusals = 0;
    while (!gStop) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        {
            // A decoder this receiver cannot feed (D49): why, once.
            app::Snapshot sn;
            radio.snapshot(sn);
            if (sn.decoderRefusals != refusals) {
                refusals = sn.decoderRefusals;
                if (!sn.decoderRefused.empty()) {
                    std::printf("%s\n", app::printable(sn.decoderRefused).c_str());
                    std::fflush(stdout);
                }
            }
        }
        if (gnssOn) {
            std::string grid;
            gnssLink.update(radio, grid);
            if (!grid.empty()) {
                std::string error;
                radio.setLocator(grid);
                store.set("locator", grid);
                std::printf("GNSS: the station's locator is now %s%s\n", grid.c_str(), store.save(error) ? "" : " (not saved)");
                std::fflush(stdout);
            }
        }
        std::shared_ptr<const dec::Decoder::VideoFrame> video = radio.videoFrame();
        if (video && video != lastVideo) {
            lastVideo = video;
            ++videoShown;
        }
        double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        if (elapsed >= second + 1) {
            ++second;
            app::Snapshot snap;
            radio.snapshot(snap);  // (its texts are already printable: Radio::snapshot)
            if (snap.reconnects != reconnects) {
                reconnects = snap.reconnects;
                std::printf("receiver back: %s\n", app::printable(radio.sourceName()).c_str());
            }
            if (snap.sourceDown)
                std::printf("t=%2ds RECEIVER LOST: %s (retry in %.0f s)\n", second, snap.sourceStatus.c_str(),
                            std::ceil(snap.retryIn));
            std::printf("t=%2ds level %6.1f dBFS noise %6.1f  rate %.3f MS/s  dsp %3.0f%%  audio %3.0f ms gaps %u  drops %u%s%s",
                        second, snap.channelDbfs, snap.noiseDbfs, snap.sampleRateMeasured / 1e6, snap.dspLoad * 100,
                        snap.audioQueued * 1000, snap.audioUnderruns, snap.samplesDropped, snap.stereoPilot ? "  STEREO" : "",
                        snap.overload ? "  OVERLOAD" : "");
            if (snap.rateShort) std::printf("  SHORT %.2f/%.2f", snap.sampleRateMeasured / 1e6, snap.sampleRate / 1e6);
            if (!std::isnan(snap.carrierHz))
                std::printf("  carrier %+.1f Hz (%+.2f ppm)", snap.carrierHz, -snap.carrierHz / radio.settings().frequency * 1e6);
            if (snap.decoderBlocksDropped) std::printf("  decoder behind %u", snap.decoderBlocksDropped);
            if (snap.decoderOn && snap.feed.outRate > 0)  // the decoder's input (D48-D50): receiver -> exact rate
                std::printf("  feed %.6g->%.6g MS/s%s%s clock %+.1f ppm", snap.feed.inRate / 1e6, snap.feed.outRate / 1e6,
                            snap.feed.halfBands ? (" /" + std::to_string(1 << snap.feed.halfBands)).c_str() : "",
                            snap.feed.resampling ? " resampled" : "", snap.feed.ppm);
            if (snap.decoderOn)
                std::printf("  %s %s%s", snap.decoder.mode.empty() ? dec::kindName(snap.decoderKind) : snap.decoder.mode.c_str(),
                            snap.decoder.locked ? "locked" : "searching", snap.decoder.info.empty() ? "" : (" " + snap.decoder.info).c_str());
            if (lastVideo) {
                std::printf("  picture %dx%d #%u, %u shown", lastVideo->width, lastVideo->height, lastVideo->number, videoShown);
                videoShown = 0;
            }
            if (snap.rds.groups > 0)
                std::printf("  RDS groups %u PI %04X PS \"%s\" PTY %s RT \"%s\"", snap.rds.groups, snap.rds.pi, snap.rds.ps.c_str(),
                            snap.rds.ptyName.c_str(), snap.rds.radioText.c_str());
            // The strongest peaks of the spectrum (15 dB over the median).
            if (!snap.spectrum.empty()) {
                std::vector<float> sorted(snap.spectrum);
                std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(sorted.size() / 2), sorted.end());
                float median = sorted[sorted.size() / 2];
                std::vector<std::pair<float, int> > peaks;
                int n = static_cast<int>(snap.spectrum.size());
                for (int i = 2; i < n - 2; ++i) {
                    float v = snap.spectrum[static_cast<size_t>(i)];
                    if (std::abs(i - n / 2) < 3) continue;  // the DC spike
                    if (v > median + 15 && v >= snap.spectrum[static_cast<size_t>(i - 1)] && v >= snap.spectrum[static_cast<size_t>(i + 1)] &&
                        v >= snap.spectrum[static_cast<size_t>(i - 2)] && v >= snap.spectrum[static_cast<size_t>(i + 2)])
                        peaks.push_back(std::make_pair(v, i));
                }
                std::sort(peaks.rbegin(), peaks.rend());
                if (!peaks.empty()) std::printf("  peaks:");
                for (size_t k = 0; k < peaks.size() && k < 5; ++k) {
                    double f = snap.centerHz + (peaks[k].second - n / 2) * snap.sampleRate / n;
                    std::printf(" %.3f MHz (%+.0f dB)", f / 1e6, peaks[k].first - median);
                }
            }
            std::printf("\n");
            std::string text;
            radio.takeDecoderText(text);
            if (!text.empty()) std::printf("decoded: %s\n", text.c_str());
            std::vector<dec::PictureLine> lines;
            radio.takeDecoderLines(lines);
            if (!lines.empty()) pictures.add(lines, dec::kindName(snap.decoderKind));
            std::fflush(stdout);
        }
        if (elapsed >= o.headlessSeconds) break;
    }
    if (radio.tsRecording()) radio.stopTsRecording();
    if (gnssOn) gnssLink.stop(radio);
    app::Snapshot last;
    radio.snapshot(last);
    pictures.save(dec::kindName(last.decoderKind));  // the picture in progress
    if (lastVideo && lastVideo->width > 0 && lastVideo->rgb.size() == static_cast<size_t>(lastVideo->width) * lastVideo->height * 3) {
        // The last TV picture, as a PNG (a new file, never over another).
        PictureSaver tv;
        tv.id = lastVideo->number;
        tv.width = lastVideo->width;
        for (int y = 0; y < lastVideo->height; ++y)
            tv.rows.push_back(std::vector<unsigned char>(lastVideo->rgb.begin() + static_cast<long>(y) * lastVideo->width * 3,
                                                         lastVideo->rgb.begin() + static_cast<long>(y + 1) * lastVideo->width * 3));
        tv.save(dec::kindName(last.decoderKind));
    }
    return 0;
}

// --server: the receiver on the network, no interface, until SIGINT / SIGTERM.  The DSP is
// off (the samples only go to the clients); one status line every 10 s and on each client
// coming or going.  The Radio reopens the receiver when it is unplugged and back.
int serve(app::Radio& radio, const app::Options& o) {
    signal(SIGINT, onSignal);
    signal(SIGTERM, onSignal);
    radio.setDspEnabled(false);
    app::SharedRadio share(radio);
    std::string error;
    if (!share.start(o.serverPort, o.serverClients, o.serverName, o.serverBind, o.serverBiasTee, error)) {
        std::fprintf(stderr, "tuiradio: %s\n", app::printable(error).c_str());
        return 1;
    }
    if (!error.empty()) std::fprintf(stderr, "tuiradio: %s\n", app::printable(error).c_str());
    std::printf("serving %s on port %d (%s), at most %d clients; announced on UDP %d every %.0f s. Ctrl-C stops.\n",
                app::printable(radio.sourceName()).c_str(), o.serverPort, o.serverBind.empty() ? "every interface" : o.serverBind.c_str(),
                o.serverClients, app::kDiscoveryPort, app::kBeaconSeconds);
    std::printf(o.serverBiasTee ? "a client may switch the antenna power (bias-tee) on: --server-bias-tee\n"
                                : "a client cannot switch the antenna power (bias-tee) on (--server-bias-tee allows it)\n");
    if (!radio.sourceAdvice().empty()) std::printf("warning: %s\n", radio.sourceAdvice().c_str());
    std::fflush(stdout);
    std::vector<std::string> before;
    double lastLine = 0, lastBytes = 0;
    std::uint64_t lastOffered = 0, lastDropped = 0;
    const double t0 = app::serverClock();
    while (!gStop) {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        const double now = app::serverClock();
        std::vector<std::string> who = share.clientAddresses();
        std::sort(who.begin(), who.end());
        for (size_t i = 0; i < who.size(); ++i)
            if (!std::binary_search(before.begin(), before.end(), who[i])) std::printf("client connected: %s\n", who[i].c_str());
        for (size_t i = 0; i < before.size(); ++i)
            if (!std::binary_search(who.begin(), who.end(), before[i])) std::printf("client gone: %s\n", before[i].c_str());
        before = who;
        if (now - lastLine >= 10) {
            app::Snapshot s;
            radio.snapshot(s);
            const double bytes = static_cast<double>(share.bytesSent());
            const std::uint64_t offered = share.blocksOffered(), dropped = share.blocksDropped();
            const int n = share.decimation();
            char rate[80];
            if (n > 1) std::snprintf(rate, sizeof rate, "%.3f MS/s (device %.3f MS/s / %d)", s.sampleRate / n / 1e6, s.sampleRate / 1e6, n);
            else std::snprintf(rate, sizeof rate, "%.3f MS/s", s.sampleRate / 1e6);
            std::printf("t=%.0fs  %s  %.6f MHz  %s  %d client%s  %.1f MB/s out  %s%s\n", now - t0,
                        app::printable(radio.sourceName()).c_str(), s.centerHz / 1e6, rate, share.clients(),
                        share.clients() == 1 ? "" : "s", lastLine > 0 ? (bytes - lastBytes) / (now - lastLine) / 1e6 : 0.0,
                        app::dropStatus(dropped - lastDropped, offered - lastOffered, dropped).c_str(),
                        s.sourceDown ? ("  RECEIVER LOST: " + app::printable(s.sourceStatus)).c_str() : "");
            lastLine = now;
            lastBytes = bytes;
            lastOffered = offered;
            lastDropped = dropped;
        }
        std::fflush(stdout);
    }
    std::printf("stopping the server\n");
    share.stop();
    return 0;
}

}  // namespace

// Saved settings become the defaults; the command line still wins (it is
// parsed after).
void applyStore(const app::Store& st, app::Options& o) {
    o.savedDevice = st.get(app::kDeviceKey);
    o.radio.frequency = st.getNumber("frequency", o.radio.frequency);
    dsp::Mode m;
    if (dsp::parseMode(st.get("mode"), m)) o.radio.mode = m;
    o.radio.dataMode = st.get("data_mode", "0") == "1";
    o.radio.bandwidth = st.getNumber("bandwidth", o.radio.bandwidth);
    o.radio.volume = st.getNumber("volume", o.radio.volume);
    o.radio.squelchDb = st.getNumber("squelch", o.radio.squelchDb);
    // "auto", or a number; an old file's -1 meant automatic (before D52).
    if (st.get("gain") == "auto" || st.getNumber("gain", 0) == -1) o.radio.gainDb = app::kAutoGain;
    else o.radio.gainDb = st.getNumber("gain", o.radio.gainDb);
    o.radio.ppm = st.getNumber("ppm", o.radio.ppm);
    o.radio.stereo = st.get("stereo", o.radio.stereo ? "1" : "0") == "1";
    o.radio.deemphasisUs = st.getNumber("deemphasis", o.radio.deemphasisUs);
    o.radio.noiseBlanker = st.get("noise_blanker", "0") == "1";
    o.radio.noiseReduction = st.getInt("noise_reduction", 0, 3, 0);
    o.radio.humFilterHz = st.getInt("hum_filter", 0, 60, 0);
    if (o.radio.humFilterHz != 50 && o.radio.humFilterHz != 60) o.radio.humFilterHz = 0;
    o.radio.autoNotch = st.get("auto_notch", "0") == "1";
    o.radio.voiceCleaner = st.getInt("voice_cleaner", 0, 4, 0);
    o.radio.limiter = st.get("limiter", "1") == "1";
    o.radio.offsetTuning = st.get("offset_tuning", "1") == "1";
    o.radio.rtlAgc = st.get("rtl_agc", "0") == "1";
    o.radio.stageLna = st.getInt("hackrf_lna", 0, 40, o.radio.stageLna);
    o.radio.stageVga = st.getInt("hackrf_vga", 0, 62, o.radio.stageVga);
    o.radio.stageAmp = st.get("hackrf_amp", "0") == "1";
    o.radio.stageAutoGain = st.get("hackrf_auto_gain", "0") == "1";
    o.radio.basebandFilterHz = st.getNumber("hackrf_filter", 0);
    o.radio.iqCorrection = st.get("iq_correction", "1") == "1";
    o.radio.invertIq = st.get("invert_iq", "0") == "1";
    o.radio.rds = st.get("rds", "1") == "1";
    o.radio.audioHighPass = st.get("audio_high_pass", "0") == "1";
    o.radio.audioLowPass = st.get("audio_low_pass", "1") == "1";
    if (st.has("sample_rate")) o.sampleRate = std::max(225001.0, std::min(20e6, st.getNumber("sample_rate", o.sampleRate)));
    if (!st.get("theme").empty()) o.theme = st.get("theme");
    o.locator = st.get("locator", o.locator);
    o.upconverter = st.getNumber("upconverter", o.upconverter);
    // The VARA HF decoder's settings (each checked: a bad saved value keeps the default).
    {
        dec::vara::VaraOptions& va = o.vara;
        std::string e;
        std::vector<int> list;
        if (st.has("vara_levels") && dec::vara::parseLevels(st.get("vara_levels"), list, e)) va.levels = list;
        if (st.has("vara_bw") && dec::vara::parseBandwidths(st.get("vara_bw"), list, e)) va.bandwidths = list;
        std::uint32_t t, w;
        if (st.has("vara_seeds") && dec::vara::parseSeeds(st.get("vara_seeds"), t, w, e)) {
            va.haveSeeds = true;
            va.tableSeed = t;
            va.whiteSeed = w;
        }
        std::string r;
        if (st.has("vara_receiver") && dec::vara::parseReceiver(st.get("vara_receiver"), r, e)) va.receiver = r;
        va.control = st.get("vara_control", "1") == "1";
        va.window = std::max(6.0, std::min(60.0, st.getNumber("vara_window", va.window)));
        va.phrases = st.get("vara_phrases", va.phrases);
        va.lessons = st.get("vara_lessons", va.lessons);
        va.raw = st.get("vara_raw", "0") == "1";
        va.brief = st.get("vara_brief", "0") == "1";
        va.saveFolder = st.get("vara_save", va.saveFolder);
        va.threads = st.getInt("vara_threads", 0, 256, 0);
    }
    o.colormap = st.get("colormap", o.colormap);
}

int main(int argc, char** argv) {
    app::Options o;
    app::Store store;
    std::string error;
    bool fresh = false;
    for (int i = 1; i < argc; ++i) fresh = fresh || std::string(argv[i]) == "--fresh";
    // SIGPIPE: a player, a peer or a pipe on stdout going away is an error
    // the code handles (EPIPE), never a reason to die.
    signal(SIGPIPE, SIG_IGN);
    // --backup / --restore: the settings file (memories, labels ...) and
    // the clock, as one text file (only those two files, never a path).
    for (int i = 1; i + 1 < argc; ++i) {
        std::string a = argv[i];
        if (a == "--backup") {
            bool ok = app::Store::backup(argv[i + 1], error);
            if (ok) std::printf("settings saved to %s\n", argv[i + 1]);
            else std::fprintf(stderr, "tuiradio: %s\n", error.c_str());
            return ok ? 0 : 1;
        }
        if (a == "--restore") {
            if (!app::Store::restore(argv[i + 1], error)) {
                std::fprintf(stderr, "tuiradio: %s: %s\n", argv[i + 1], error.c_str());
                return 1;
            }
            std::printf("settings restored from %s\n", argv[i + 1]);
        }
    }
    if (!fresh) {
        store.load(error);
        applyStore(store, o);
    }
    error = app::parse(argc, argv, o);
    app::sanitize(o);  // (the saved settings and the command line: finite, in range)
    if (!error.empty()) {
        std::fprintf(stderr, "tuiradio: %s\n", error.c_str());
        return 2;
    }
    if (o.help) {
        std::fputs(app::usage().c_str(), stdout);
        return 0;
    }
    if (o.version) {
        std::printf("%s\n", app::versionString());
        return 0;
    }
    if (o.list) return listSticks();
    if (o.discover) {  // the servers announced on the network (every 2 s): 3 s of listening
        app::DiscoveryListener l;
        std::string e;
        if (!l.start(e)) {
            std::fprintf(stderr, "tuiradio: %s\n", app::printable(e).c_str());
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(3000));
        const std::vector<app::FoundServer> s = l.servers();
        if (s.empty()) std::printf("no TUIRadio server heard on the network (UDP %d)\n", app::kDiscoveryPort);
        for (size_t i = 0; i < s.size(); ++i)
            std::printf("%-22s %-16s %-28s %12.6f MHz  %6.3f MS/s  %d/%d clients  (--tcp %s)\n", s[i].address().c_str(),
                        s[i].info.name.c_str(), s[i].info.device.c_str(), s[i].info.centerHz / 1e6, s[i].info.sampleRate / 1e6,
                        s[i].info.clients, s[i].info.maxClients, s[i].address().c_str());
        return s.empty() ? 1 : 0;
    }
    if (!o.varaDecode.empty()) {
        // A VARA HF recording, decoded and printed, as vara-by-ear prints it.
        std::string e;
        const bool ok = dec::vara::decodeRecording(o.varaDecode, o.vara, [](const std::string& line) {
            std::printf("%s\n", app::printable(line, true).c_str());
            std::fflush(stdout);
        }, e);
        if (!ok) std::fprintf(stderr, "tuiradio: %s\n", app::printable(e).c_str());
        return ok ? 0 : 1;
    }

    std::unique_ptr<app::Source> source;
    switch (o.source) {
        case app::SourceKind::Demo: source = app::makeDemoSource(o.sampleRate, o.radio.frequency); break;
        case app::SourceKind::Tcp: source = app::makeTcpSource(o.tcp); break;
        case app::SourceKind::SdrConnect: source = app::makeSdrConnectSource(o.sdrconnect); break;
        case app::SourceKind::File: source = app::makeFileSource(o.file, o.sampleRate, o.fileCenter); break;
        case app::SourceKind::HackRf: source = app::makeHackRfSource(o.device); break;
        case app::SourceKind::Msi: source = app::makeMsiSource(o.device); break;
        default: {
            // The receiver used last, if it is on the bus (D42).
            const std::vector<app::DeviceChoice> on = o.sourceGiven ? std::vector<app::DeviceChoice>() : app::availableDevices();
            const int last = app::startDevice(on, o.savedDevice);
            if (last >= 0) {
                source = app::makeSource(on[static_cast<size_t>(last)], o.sampleRate, o.radio.frequency);
                break;
            }
            // No RTL-SDR stick but a HackRF (or an MSi2500 board): use the
            // board (the Device menu switches).
            if (o.device == 0 && rtlsdr::RtlSdr::find().empty() && !hackrf::HackRf::find().empty())
                source = app::makeHackRfSource(0);
            else if (o.device == 0 && rtlsdr::RtlSdr::find().empty() && !msisdr::MsiSdr::find().empty())
                source = app::makeMsiSource(0);
            else
                source = app::makeRtlSource(o.device);
            break;
        }
    }
    source->setSampleRate(o.sampleRate);
    std::unique_ptr<audio::AudioOutput> out = o.audio && !o.server ? audio::AudioOutput::create(o.audioDevice) : audio::AudioOutput::createNull();

    app::Radio radio(std::move(source), std::move(out));
    // (the converter first: the saved dial may be above the receiver's own
    // top only through an LNB, D56)
    if (o.upconverter != 0) radio.setUpconverter(o.upconverter);
    if (!radio.start(o.radio, error)) {
        std::fprintf(stderr, "tuiradio: %s\n", error.c_str());
        return 1;
    }
    if (o.gainGiven && radio.hasGainStages()) radio.setGain(o.radio.gainDb);  // (split over LNA, VGA, amplifier)
    if (o.upconverter != 0) store.setNumber("upconverter", o.upconverter);  // (an upconverter > 0, an LNB < 0: D56)
    if (!o.locator.empty()) {
        radio.setLocator(o.locator);
        store.set("locator", o.locator);
    }
    if (!o.wav.empty() && !radio.startRecording(o.wav, error)) std::fprintf(stderr, "tuiradio: %s\n", error.c_str());
    // Slot-based decoders follow the saved clock correction (clock.txt).
    {
        std::string text, ignored;
        dec::ClockCorrection clock;
        timeval tv;
        gettimeofday(&tv, 0);
        if (app::Store::readConfigFile("clock.txt", text, ignored) && clock.load(text)) {
            double off = clock.offsetAt(tv.tv_sec + tv.tv_usec * 1e-6);
            if (std::isfinite(off) && std::fabs(off) < 86400) radio.setClockOffset(off);
        }
    }
    dec::Kind kind;
    if (o.headlessSeconds > 0 && !o.decoder.empty() && dec::parseKind(o.decoder, kind)) {
        // As in the interface (DecoderPlan.h).
        app::DecoderPlan plan = app::planDecoder(kind, radio.settings().frequency);
        if (kind == dec::Kind::Vara) plan.setup = app::varaSetup(o.vara, app::Store::directory());
        if (kind == dec::Kind::Gnss) {  // (as Ui::startGnss: L1, the bias-tee left as it is, what was learnt)
            radio.tune(gnss::kL1Hz);
            if (!radio.settings().biasTee) std::printf("GNSS: antenna power off; an active GPS antenna needs it (--bias-tee)\n");
            std::string ephNote;
            plan.setup = app::gnssSetup(radio.sourceId(), o.gnssEphemeris, o.locator, plan.setup, ephNote);
            if (!ephNote.empty()) std::printf("GNSS: %s\n", ephNote.c_str());
        }
        radio.setMode(plan.mode);
        if (plan.bandwidth > 0) radio.setBandwidth(plan.bandwidth);
        radio.setDecoderShift(plan.shift);
        radio.setCenterOnDial(plan.centerOnDial);
        radio.setDecoder(true, kind, plan.setup);
    }

    int code = 0;
    if (o.server) {
        code = serve(radio, o);
    } else if (o.headlessSeconds > 0) {
        code = headless(radio, o, store);
    } else {
        app::Ui ui(radio, o, store);
        code = ui.run();  // saves the settings on the way out
    }
    radio.stop();
    return code;
}
