// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_vara.cpp
//  Layer:  Tests (VARA HF decoder, AUTO's VARA check, the audio file reader)
//
//  What this file does
//  -------------------
//  Self-checking test of the VARA HF receiver (src/decoders/vara) on the two
//  recordings shipped in data/vara, of AUTO's VARA shape check, and of the
//  WAV/FLAC reader.  Prints PASS/FAIL per check and returns nonzero if
//  anything failed.
//    - the generator, CRC-16/GENIBUS, the level tables (sizes, rates);
//    - the option parsers: levels, bandwidths, seeds, receiver, checks;
//    - FLAC: both recordings read (rate, length, finite samples); a WAV
//      written and read back;
//    - the phrase list learned from lessons.flac at first use and saved,
//      loaded from the file the second time;
//    - sample.flac decoded as the original decoder does: the seeds learned
//      (c04586, 007286), 3 beacons with their callsigns and grid squares,
//      2 control frames read as broadcast announcements;
//    - lessons.flac: its 2300 Hz level 12 OFDM frames, checksums valid;
//    - AUTO: VARA found from the recordings' audio (500 Hz from sample.flac,
//      2300 Hz from lessons.flac) and from clean synthetic IQ shaped like
//      VARA (a tone hopping across the 500 Hz block; 49 carriers across
//      375-2625 Hz), the dial within 40 Hz; white noise alone is not VARA.
//
//  How it fits in
//  --------------
//  make bin/test_vara; run from the repository root (it finds data/vara
//  there).  The settings folder is a fresh temporary one (TUIRADIO_CONFIG),
//  so the phrase list is learned once per run (about 10 s).
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "audio/AudioFile.h"
#include "decoders/vara/Vara.h"
#include "decoders/vara/VaraCore.h"
#include "decoders/vara/VaraOptions.h"
#include "decoders/vara/VaraPhrases.h"
#include "dsp/AutoMode.h"

using namespace dec::vara;

namespace {

int g_checks = 0, g_failures = 0;
const double kPi = 3.14159265358979323846;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    // (long details, a whole decode, only when it failed)
    const bool show = !detail.empty() && (!ok || detail.size() < 120);
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), show ? "  -- " : "", show ? detail.c_str() : "");
}

bool has(const std::string& text, const std::string& what) { return text.find(what) != std::string::npos; }

// A repeatable Gaussian (Box-Muller on a small LCG).
struct Gauss {
    unsigned s;
    double u() {
        s = s * 1664525u + 1013904223u;
        return ((s >> 8) + 0.5) / 16777216.0;
    }
    double g() { return std::sqrt(-2 * std::log(u())) * std::cos(2 * kPi * u()); }
};

// AUTO on IQ at 32 kS/s, centred 12 kHz above the dial (as the program's tuning puts it).
dsp::AutoResult autoOnIq(std::vector<dsp::Complex>& iq, double dial) {
    const double fs = 32000;
    dsp::AutoDetector ad;
    ad.begin(dial);
    for (std::size_t o = 0; o + 1024 <= iq.size() && !ad.ready(); o += 1024) ad.feedIq(&iq[o], 1024, fs, dial + 12000);
    return ad.result();
}

// VARA-shaped IQ: `tones` carriers of 46.875 Hz spacing from bin `first`
// (audio Hz = bin * 46.875 above the dial), each symbol (21.33 ms) either one
// of them at random (hopping, the tone-shift levels) or all of them with
// random phases (OFDM); white noise snrDb below the signal in its band.
std::vector<dsp::Complex> varaIq(int first, int tones, bool hop, double snrDb, unsigned seed) {
    const double fs = 32000, spacing = 46.875, symbol = 64.0 / 3000, seconds = 5;
    const double shift = -12000;  // the dial, relative to the IQ's centre
    const std::size_t n = static_cast<std::size_t>(seconds * fs);
    std::vector<dsp::Complex> z(n);
    Gauss rng = {seed};
    std::vector<double> phase(static_cast<std::size_t>(tones), 0.0);
    int current = 0;
    long lastSymbol = -1;
    double sigPower = 0;
    std::vector<std::complex<double> > s(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double t = i / fs;
        const long sym = static_cast<long>(t / symbol);
        if (sym != lastSymbol) {
            lastSymbol = sym;
            current = static_cast<int>(rng.u() * tones) % tones;
            for (int k = 0; k < tones; ++k) phase[static_cast<std::size_t>(k)] = 2 * kPi * rng.u();
        }
        std::complex<double> v;
        if (hop) {
            const double f = (first + current) * spacing + shift;
            v = std::polar(1.0, 2 * kPi * f * t + phase[0]);
        } else {
            for (int k = 0; k < tones; ++k)
                v += std::polar(1.0 / std::sqrt(static_cast<double>(tones)), 2 * kPi * ((first + k) * spacing + shift) * t + phase[static_cast<std::size_t>(k)]);
        }
        s[i] = v;
        sigPower += std::norm(v);
    }
    sigPower /= n;
    // noise: its power in the signal's band snrDb below the signal's
    const double band = tones * spacing;
    const double noisePerHz = sigPower / band / std::pow(10.0, snrDb / 10);
    const double sigma = std::sqrt(noisePerHz * fs / 2);
    for (std::size_t i = 0; i < n; ++i)
        z[i] = dsp::Complex(static_cast<float>(0.01 * (s[i].real() + sigma * rng.g())), static_cast<float>(0.01 * (s[i].imag() + sigma * rng.g())));
    return z;
}

// AUTO on `seconds` of a recording's USB audio from `start`.
dsp::AutoResult autoOnAudio(const std::vector<float>& x, double rate, double start, double dial) {
    dsp::AutoDetector ad;
    ad.begin(dial);
    for (std::size_t o = static_cast<std::size_t>(start * rate); o + 512 <= x.size() && !ad.ready(); o += 512) ad.feedAudio(&x[o], 512, rate);
    return ad.result();
}

std::string describe(const dsp::AutoResult& r) {
    char buf[200];
    std::snprintf(buf, sizeof buf, "%s %s/%s at %.0f", r.label.c_str(), r.mode.c_str(), r.decoder.c_str(), r.tuneHz);
    return buf;
}

}  // namespace

int main() {
    char dir[] = "/tmp/tuiradio-vara-XXXXXX";
    if (!mkdtemp(dir)) return 1;
    setenv("TUIRADIO_CONFIG", dir, 1);

    // ---- the generator, the checksum, the tables
    {
        Rnd r;
        r.at(0x007286);
        const std::uint32_t before = r.state;
        r.step();
        check(Rnd::stepBack(r.state) == before, "generator: a step and a step back");
        const std::uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        char buf[16];
        std::snprintf(buf, sizeof buf, "0x%04x", crc16(digits, 9));
        check(crc16(digits, 9) == 0xD64E, "CRC-16/GENIBUS of \"123456789\" is 0xd64e", buf);
        check(ladder(500) == 13 && ladder(2300) == 16 && ladder(2750) == 17, "levels: 13 at 500 Hz, 16 at 2300, 17 at 2750");
    }

    // ---- the options
    {
        std::vector<int> v;
        std::string e;
        check(parseLevels("1,2,5-9", v, e) && v.size() == 7 && v[2] == 5 && v[6] == 9, "levels 1,2,5-9");
        check(parseLevels(" 9, 1 - 3 ", v, e) && v.size() == 4 && v[0] == 1 && v[3] == 9, "levels with spaces, sorted");
        check(!parseLevels("0-3", v, e) && !parseLevels("4-", v, e) && !parseLevels("18", v, e) && !parseLevels("a", v, e),
              "levels: 0, 18, half ranges and words refused");
        check(formatLevels(v.empty() ? v : std::vector<int>()) == "", "formatLevels of nothing");
        std::vector<int> all;
        for (int i = 1; i <= 17; ++i) all.push_back(i);
        check(formatLevels(all) == "1-17", "formatLevels 1-17", formatLevels(all));
        check(parseBandwidths("2750, 500", v, e) && v.size() == 2 && v[0] == 500 && formatBandwidths(v) == "500,2750",
              "bandwidths sorted, spaces allowed");
        check(!parseBandwidths("1000", v, e), "a bandwidth VARA does not have is refused");
        std::uint32_t t = 0, w = 0;
        check(parseSeeds("0xc04586, 007286", t, w, e) && t == 0xc04586 && w == 0x007286 && formatSeeds(t, w) == "c04586,007286",
              "seeds parsed and formatted");
        check(!parseSeeds("c04587,007286", t, w, e), "a seed whose low byte is not 86 is refused", e);
        std::string rcv;
        check(parseReceiver("trellis", rcv, e) && rcv == "trellis" && !parseReceiver("fast", rcv, e), "receiver names");
        VaraOptions o;
        check(checkOptions(o, e), "the defaults are valid");
        o.window = 2;
        check(!checkOptions(o, e), "a 2 s window is refused");
        o = VaraOptions();
        o.control = false;
        o.bandwidths.assign(1, 500);
        o.levels.assign(1, 15);
        check(!checkOptions(o, e), "500 Hz level 15 alone (no such level) is refused");
    }

    // ---- the recordings
    const std::string samplePath = dataFile("sample.flac"), lessonsPath = dataFile("lessons.flac");
    check(!samplePath.empty() && !lessonsPath.empty(), "data/vara found", samplePath + " / " + lessonsPath);
    audio::Recording sample, lessons;
    std::string err;
    check(audio::readAudioFile(samplePath, sample, err) && sample.rate == 8000 && sample.channels == 1,
          "sample.flac read (8000 Hz, mono)", err);
    check(audio::readAudioFile(lessonsPath, lessons, err) && lessons.rate == 8000, "lessons.flac read", err);
    const std::vector<float> sx = sample.channel(0), lx = lessons.channel(0);
    {
        bool finite = !sx.empty();
        for (std::size_t i = 0; i < sx.size(); ++i) finite = finite && std::isfinite(sx[i]) && std::fabs(sx[i]) <= 1;
        char buf[64];
        std::snprintf(buf, sizeof buf, "%.2f s", sx.size() / 8000.0);
        check(finite && std::fabs(sx.size() / 8000.0 - 42.5) < 0.1, "sample.flac: 42.5 s of samples within +-1", buf);
    }
    {
        // a WAV written by hand (16-bit, 2 channels) read back
        const std::string path = std::string(dir) + "/t.wav";
        const int n = 100;
        std::vector<unsigned char> b;
        auto u32 = [&b](std::uint32_t v) {
            for (int k = 0; k < 4; ++k) b.push_back(static_cast<unsigned char>(v >> (8 * k)));
        };
        auto u16 = [&b](std::uint16_t v) {
            b.push_back(static_cast<unsigned char>(v));
            b.push_back(static_cast<unsigned char>(v >> 8));
        };
        b.insert(b.end(), {'R', 'I', 'F', 'F'});
        u32(36 + n * 4);
        b.insert(b.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
        u32(16), u16(1), u16(2), u32(12000), u32(12000 * 4), u16(4), u16(16);
        b.insert(b.end(), {'d', 'a', 't', 'a'});
        u32(n * 4);
        for (int i = 0; i < n; ++i) {
            u16(static_cast<std::uint16_t>(static_cast<std::int16_t>(i * 100)));
            u16(static_cast<std::uint16_t>(static_cast<std::int16_t>(-i * 100)));
        }
        std::ofstream(path.c_str(), std::ios::binary).write(reinterpret_cast<const char*>(&b[0]), static_cast<std::streamsize>(b.size()));
        audio::Recording w;
        const bool ok = audio::readAudioFile(path, w, err);
        const std::vector<float> l = ok ? w.channel(0) : std::vector<float>(), r = ok ? w.channel(1) : std::vector<float>();
        check(ok && w.rate == 12000 && w.channels == 2 && l.size() == static_cast<std::size_t>(n) &&
                  std::fabs(l[10] - 1000 / 32768.0) < 1e-6 && std::fabs(r[10] + 1000 / 32768.0) < 1e-6,
              "a 16-bit stereo WAV read back", err);
    }

    // ---- the phrase list: learned at first use, then loaded
    {
        std::vector<std::string> said;
        VaraOptions o;
        std::shared_ptr<const Phrases> p = phrasesFor(o, [&said](const std::string& t) { said.push_back(t); }, dir);
        std::ifstream saved((std::string(dir) + "/vara-phrases.bin").c_str(), std::ios::binary | std::ios::ate);
        const long size = saved ? static_cast<long>(saved.tellg()) : -1;
        char buf[64];
        std::snprintf(buf, sizeof buf, "%zu phrases, file %ld bytes", p ? p->size() : 0, size);
        check(p && p->size() == 515 && size == 1773, "phrase list learned from lessons.flac and saved", buf);
        said.clear();
        std::shared_ptr<const Phrases> q = phrasesFor(o, [&said](const std::string& t) { said.push_back(t); }, dir);
        bool learned = false;
        for (std::size_t i = 0; i < said.size(); ++i) learned = learned || has(said[i], "learn");
        check(q && q->size() == 515 && !learned, "the second time it is loaded, not learned");
    }

    // ---- sample.flac decoded
    {
        std::string out;
        VaraOptions o;
        const bool ok = decodeRecording(samplePath, o, [&out](const std::string& line) { out += line + "\n"; }, err);
        check(ok, "sample.flac decoded", err);
        check(has(out, "table seed state 0xc04586") && has(out, "whitening seed state 0x007286"), "the seeds learned from the recording");
        check(has(out, "beacon from KD6HWZ in CN86QV") && has(out, "beacon from KQ4QWH in FM05PK") && has(out, "beacon from VE3OOZ in EN96CG"),
              "the three beacons, their callsigns and squares", out);
        check(has(out, "3 data frame(s), 0 callsign frame(s), 2 control frame(s)"), "3 data frames and 2 control frames counted");
        check(has(out, "= broadcast announcement, level 2"), "control frames read as broadcast announcements");
        // given the seeds, nothing to learn and the same frames
        std::string out2;
        o.haveSeeds = true;
        o.tableSeed = 0xc04586;
        o.whiteSeed = 0x007286;
        o.control = false;
        o.levels.assign(1, 2);
        o.bandwidths.assign(1, 500);
        decodeRecording(samplePath, o, [&out2](const std::string& line) { out2 += line + "\n"; }, err);
        check(!has(out2, "pilots:") && has(out2, "3 data frame(s)") && !has(out2, "control frame "),
              "seeds given, level 2 at 500 Hz only, no control frames: the 3 beacons alone", out2);
    }

    // ---- lessons.flac's OFDM frames
    {
        std::string out;
        VaraOptions o;
        o.bandwidths.assign(1, 2300);
        o.levels.assign(1, 12);
        o.control = false;
        o.haveSeeds = true;
        o.tableSeed = 0xc04586;
        o.whiteSeed = 0x007286;
        o.brief = true;
        decodeRecording(lessonsPath, o, [&out](const std::string& line) { out += line + "\n"; }, err);
        int frames = 0;
        for (std::size_t at = out.find("2300 Hz level 12"); at != std::string::npos; at = out.find("2300 Hz level 12", at + 1))
            if (out.find("checksum valid", at) < out.find('\n', at)) ++frames;
        char buf[32];
        std::snprintf(buf, sizeof buf, "%d frames", frames);
        check(frames >= 20, "lessons.flac: 2300 Hz level 12 OFDM frames with valid checksums", buf);
    }

    // ---- AUTO
    {
        const double dial = 7105000;
        dsp::AutoResult r = autoOnAudio(sx, 8000, 23, dial);
        check(r.found && r.decoder == "VARA" && r.mode == "USB" && r.needsConfirm && has(r.label, "500") && std::fabs(r.tuneHz - dial) <= 80,
              "AUTO: VARA 500 Hz from sample.flac's audio (beacon at 24 s)", describe(r));
        r = autoOnAudio(sx, 8000, 34, dial);
        check(r.found && r.decoder == "VARA" && std::fabs(r.tuneHz - dial) <= 80, "AUTO: VARA 500 Hz again (beacon at 35.6 s)", describe(r));
        r = autoOnAudio(lx, 8000, 20, dial);
        check(r.found && r.decoder == "VARA" && has(r.label, "2300") && std::fabs(r.tuneHz - dial) <= 40,
              "AUTO: VARA 2300 Hz from lessons.flac's audio (OFDM)", describe(r));

        const double dials[3] = {7105000, 14105500, 3590000};
        for (int k = 0; k < 3; ++k) {
            std::vector<dsp::Complex> iq = varaIq(27, 11, true, 12, 7 + k);  // bins 27-37: 1265.6-1734.4 Hz
            // the dial: the IQ makes the signal relative to dials[k]
            r = autoOnIq(iq, dials[k]);
            check(r.found && r.decoder == "VARA" && has(r.label, "500") && std::fabs(r.tuneHz - dials[k]) <= 40,
                  "AUTO: synthetic VARA 500 Hz (tone-shift, 12 dB) in IQ at " + describe(r).substr(describe(r).rfind(' ') + 1),
                  describe(r));
        }
        {
            std::vector<dsp::Complex> iq = varaIq(8, 49, false, 15, 21);  // bins 8-56: 375-2625 Hz
            r = autoOnIq(iq, 7105000);
            check(r.found && r.decoder == "VARA" && has(r.label, "2300") && std::fabs(r.tuneHz - 7105000) <= 40,
                  "AUTO: synthetic VARA 2300 Hz (49 carriers, 15 dB) in IQ", describe(r));
            std::vector<dsp::Complex> wide = varaIq(3, 59, false, 15, 22);  // bins 3-61: 140.6-2859.4 Hz
            r = autoOnIq(wide, 7105000);
            check(r.found && r.decoder == "VARA" && has(r.label, "2750") && std::fabs(r.tuneHz - 7105000) <= 40,
                  "AUTO: synthetic VARA 2750 Hz (59 carriers) in IQ", describe(r));
            // tuned 703 Hz low (the block at 1969-2438 Hz audio): AUTO retunes to the dial VARA users quote
            std::vector<dsp::Complex> off = varaIq(42, 11, true, 12, 23);
            r = autoOnIq(off, 7105000);
            check(r.found && r.decoder == "VARA" && std::fabs(r.tuneHz - (7105000 + 703.1)) <= 40, "AUTO: VARA tuned 703 Hz low, retuned",
                  describe(r));
        }
        {
            std::vector<dsp::Complex> noise(160000);
            Gauss g = {99};
            for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = dsp::Complex(static_cast<float>(0.001 * g.g()), static_cast<float>(0.001 * g.g()));
            r = autoOnIq(noise, 7105000);
            check(r.decoder != "VARA", "AUTO: white noise is not VARA", describe(r));
        }
    }

    // ---- online: the live decoder (modem::LiveReceiver) on sample.flac in real time, seeds given
    {
        VaraDecoder d;
        VaraOptions o;
        o.haveSeeds = true;
        o.tableSeed = 0xc04586;
        o.whiteSeed = 0x007286;
        d.setSettingsFolder(dir);
        d.setOptions(o);
        const double rate = sample.rate, frameEnd = 2.932 + 228 * 1024 / 48000.0;  // the first beacon (500 Hz level 2)
        const std::size_t block = static_cast<std::size_t>(rate / 50);
        const auto t0 = std::chrono::steady_clock::now();
        double arrived = -1;
        std::string text;
        for (std::size_t o2 = 0; o2 < sx.size() && arrived < 0; o2 += block) {
            d.setTimestamp(1.7e9 + o2 / rate);
            d.process(&sx[o2], std::min(block, sx.size() - o2), rate);
            std::string t;
            d.takeText(t);
            text += t;
            if (text.find("beacon from KD6HWZ") != std::string::npos)
                arrived = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            std::this_thread::sleep_until(t0 + std::chrono::microseconds(static_cast<long long>((o2 + block) / rate * 1e6)));
            if (o2 / rate > frameEnd + 8) break;
        }
        char buf[96];
        std::snprintf(buf, sizeof buf, "the beacon %.1f s after it ended (the old decoder: up to 12 s more)", arrived - frameEnd);
        check(arrived > frameEnd && arrived - frameEnd < 4, "online: VaraDecoder reports a beacon within 4 s of its end", buf);
        const std::shared_ptr<const VaraView> v = d.view();
        check(v && v->looks > 0 && v->spectrumColumns == 128 && !v->events.empty(), "online: the panel's view (looks, spectrogram, events)");
        check(d.confirmed(), "online: confirmed (AUTO's proof)");
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
