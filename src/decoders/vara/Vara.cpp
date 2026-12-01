// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/Vara.cpp
//  Layer:  Decoders (VARA HF) - the public side
//
//  What this file does
//  -------------------
//  decodeAll (every receiver over one stretch of audio, in the original's
//  order), decodeRecording (a recording, as the original's command line
//  reports it), phrasesFor (the phrase list: loaded, or learned once from
//  the lesson recording and kept), and VaraDecoder (the live decoder).
//
//  How it fits in
//  --------------
//  Ports decode_all(), main(), learn_phrases.frames_in()/build() and the
//  LiveDecoder class of vara-by-ear (MIT).  The receivers are VaraFsk,
//  VaraPsk, VaraOfdm and VaraControl; the texts come from VaraPayload.
//
//  Contributing
//  ------------
//  The event texts are the original's, character for character: tests
//  compare them with its output on tests/data/vara/sample.flac.  Times in
//  decodeAll are measured on the padded audio and moved back at the end.
// ============================================================================
#include "Vara.h"

#include "modem/LiveReceiver.h"

#include <algorithm>
#include <cstdarg>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>

#include <sys/stat.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif

#include "../../audio/AudioFile.h"
#include "VaraControl.h"
#include "VaraCore.h"
#include "VaraDsp.h"
#include "VaraFsk.h"
#include "VaraOfdm.h"
#include "VaraPayload.h"
#include "VaraPhrases.h"
#include "VaraPsk.h"

namespace dec {
namespace vara {

const std::size_t VaraView::kMaxEvents;

namespace {

const double kPadSeconds = 5.5;  // silence before and after, so frames cut off by the edges can still be placed

std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

// Python's "{:+6.1f}" (the sign, then the width of the whole).
std::string signedField(double v) { return fmt("%+6.1f", v); }

std::string hex(const std::vector<std::uint8_t>& b) {
    std::string out;
    static const char* d = "0123456789abcdef";
    for (std::size_t i = 0; i < b.size(); ++i) {
        out += d[b[i] >> 4];
        out += d[b[i] & 15];
    }
    return out;
}

Event dataEvent(const Frame& f, const std::string& text) {
    Event e;
    e.when = f.when;
    e.kind = "data";
    e.span = f.span;
    e.bandwidth = f.bandwidth;
    e.level = f.level;
    e.bytes = f.bytes;
    e.text = text;
    e.frame = f;
    return e;
}

// The callsigns of connection headers in a data event's text ("connection
// header from CALL,").
void headerCallsigns(const std::string& text, std::vector<std::string>& out) {
    static const std::string key = "connection header from ";
    std::size_t at = 0;
    while ((at = text.find(key, at)) != std::string::npos) {
        at += key.size();
        const std::size_t end = text.find(',', at);
        if (end == std::string::npos) break;
        std::string call = text.substr(at, end - at);
        if (!call.empty() && call.find(' ') == std::string::npos) out.push_back(call);
        at = end;
    }
}

}  // namespace

// ----------------------------------------------------------------- decodeAll --

std::vector<Event> decodeAll(const Audio& audio, const VaraOptions& a, std::uint32_t tableState, std::uint32_t whiteState,
                             const Phrases* phrases, std::function<void(const std::string&)> progress) {
    const std::size_t pad = static_cast<std::size_t>(kPadSeconds * kRate);
    const double length = static_cast<double>(audio.size()) / kRate;
    Audio x(pad, 0.0f);
    x.insert(x.end(), audio.begin(), audio.end());
    x.resize(x.size() + pad, 0.0f);
    const bool show = !a.brief;
    std::vector<Event> events;
    // The level tables asked for, per bandwidth.
    std::map<int, std::shared_ptr<const std::vector<Level> > > tables;
    for (std::size_t b = 0; b < a.bandwidths.size(); ++b) {
        const int bw = a.bandwidths[b];
        int upto = 0;
        for (int n = 1; n <= ladder(bw); ++n)
            if (a.wants(bw, n)) upto = n;
        if (upto) tables[bw] = buildLevels(upto, tableState, bw);
    }
    std::shared_ptr<const std::vector<Level> > levels = a.control ? buildLevels(15, tableState, 500) : (tables.count(500) ? tables[500] : std::shared_ptr<const std::vector<Level> >());
    int longest = 0;
    for (std::map<int, std::shared_ptr<const std::vector<Level> > >::const_iterator t = tables.begin(); t != tables.end(); ++t)
        for (std::size_t i = 0; i < t->second->size(); ++i) longest = std::max(longest, (*t->second)[i].k);
    if (levels)
        for (std::size_t i = 0; i < levels->size(); ++i)
            if ((*levels)[i].row.kind == Modulation::Fsk) longest = std::max(longest, (*levels)[i].k);
    if (!longest) return events;  // nothing asked for that these bandwidths have
    const std::vector<std::uint8_t> white = whitening(static_cast<std::size_t>(longest), whiteState);
    std::function<void(const std::string&)> step = progress ? progress : [](const std::string&) {};
    // PSK.
    std::unique_ptr<PskSpectrum> spectrum;
    std::shared_ptr<const PhaseTable> pskTable;
    for (std::map<int, std::shared_ptr<const std::vector<Level> > >::const_iterator t = tables.begin(); t != tables.end(); ++t)
        for (std::size_t i = 0; i < t->second->size(); ++i) {
            const Level& lv = (*t->second)[i];
            if (lv.row.kind != Modulation::Psk || !a.wants(t->first, lv.number)) continue;
            step(fmt("%d Hz level %d, PSK", t->first, lv.number));
            if (!spectrum) {
                spectrum.reset(new PskSpectrum(x));
                pskTable = pskPhasors(whiteState);
            }
            const std::vector<Frame> found = findPskFrames(*spectrum, lv, *pskTable, white);
            for (std::size_t f = 0; f < found.size(); ++f)
                events.push_back(dataEvent(found[f], fmt("%d Hz level %d  offset %s Hz  sync %.2f  ", t->first, lv.number,
                                                         signedField(found[f].offsetHz).c_str(), found[f].quality) +
                                                         describe(found[f].bytes, phrases, show, a.raw)));
        }
    spectrum.reset();
    // OFDM.
    {
        OfdmGrids grids;
        std::shared_ptr<const PhaseTable> ofdmTable;
        const OfdmMode mode = a.receiver == "plain" ? OfdmMode::Plain : a.receiver == "trellis" ? OfdmMode::Trellis : OfdmMode::Loop;
        for (std::map<int, std::shared_ptr<const std::vector<Level> > >::const_iterator t = tables.begin(); t != tables.end(); ++t)
            for (std::size_t i = 0; i < t->second->size(); ++i) {
                const Level& lv = (*t->second)[i];
                if (lv.row.kind != Modulation::Ofdm || !a.wants(t->first, lv.number)) continue;
                step(fmt("%d Hz level %d, OFDM", t->first, lv.number));
                if (!ofdmTable) ofdmTable = ofdmPhasors(whiteState);
                const std::vector<Frame> found = findOfdmFrames(grids, x, lv, *ofdmTable, white, mode);
                for (std::size_t f = 0; f < found.size(); ++f) {
                    const std::string text = fmt("%d Hz level %d  offset %s Hz  sync %.2f  ", t->first, lv.number,
                                                 signedField(found[f].offsetHz).c_str(), found[f].quality) +
                                             describe(found[f].bytes, phrases, show, a.raw);
                    events.push_back(dataEvent(found[f], withNote(text, found[f].how == "plain" || found[f].how.empty() ? std::string() : "  [" + found[f].how + "]")));
                }
            }
    }
    // Tone-shift.
    ToneCache cache(x);
    for (std::map<int, std::shared_ptr<const std::vector<Level> > >::const_iterator t = tables.begin(); t != tables.end(); ++t)
        for (std::size_t i = 0; i < t->second->size(); ++i) {
            const Level& lv = (*t->second)[i];
            if (lv.row.kind != Modulation::Fsk || !a.wants(t->first, lv.number)) continue;
            step(fmt("%d Hz level %d, tone-shift", t->first, lv.number));
            const std::vector<Frame> found = findFskFrames(cache, lv, white);
            for (std::size_t f = 0; f < found.size(); ++f)
                events.push_back(dataEvent(found[f], fmt("%d Hz level %d  offset %s Hz  pilots %d/24  ", t->first, lv.number,
                                                         signedField(found[f].offsetHz).c_str(), static_cast<int>(found[f].quality)) +
                                                         describe(found[f].bytes, phrases, show, a.raw)));
        }
    if (a.control && levels && levels->size() >= 15) {
        // The frame that follows a CQ: row 15 of the 500 Hz table, the caller's callsign.
        step("callsign frames");
        std::vector<std::string> heard;
        const std::vector<Frame> calls = findFskFrames(cache, (*levels)[14], white, true);
        for (std::size_t f = 0; f < calls.size(); ++f) {
            const Frame& fr = calls[f];
            std::pair<std::string, int> cs = fr.bytes.size() >= 6 ? unpackCallsign(&fr.bytes[0]) : std::make_pair(std::string("?"), 0);
            const std::string status = fr.verified ? "checksum valid" : "received exactly as sent, but its checksum does not follow the usual rule";
            Event e;
            e.when = fr.when;
            e.kind = "callsign";
            e.span = 92 * 2048 / kRate;
            e.bandwidth = 500;
            e.level = 15;
            e.bytes = fr.bytes;
            e.frame = fr;
            e.text = fmt("callsign frame  offset %s Hz  pilots %d/24  %s: %s, calling on %s Hz", signedField(fr.offsetHz).c_str(),
                         static_cast<int>(fr.quality), status.c_str(), cs.first.c_str(), cs.second ? fmt("%d", cs.second).c_str() : "None") +
                     (a.raw ? fmt("\n        raw frame (%d bytes): ", static_cast<int>(fr.bytes.size())) + hex(fr.bytes) : std::string());
            events.push_back(e);
            heard.push_back(cs.first);
        }
        cache.clear();
        for (std::size_t i = 0; i < events.size(); ++i)
            if (events[i].kind == "data") headerCallsigns(events[i].text, heard);
        const std::vector<Event> more = controlEvents(x, events, heard, a.raw, step);
        events.insert(events.end(), more.begin(), more.end());
    }
    std::stable_sort(events.begin(), events.end(), [](const Event& p, const Event& q) { return p.when < q.when; });
    events = readBroadcasts(events);
    // Back to the audio's own times; frames cut by its edges are marked.
    for (std::size_t i = 0; i < events.size(); ++i) {
        Event& e = events[i];
        e.when -= kPadSeconds;
        e.frame.when -= kPadSeconds;
        double span = e.span;
        if (e.kind == "morse" || e.kind == "tuning") span = 0.3;
        else if (e.kind == "control") span = controlSpan(e.text);
        if (!(span > 0)) continue;
        if (e.when < -0.02) {
            e.text = withNote(e.text, fmt("  [joined late: first %d%% of the frame not received]",
                                          std::min(100, static_cast<int>(std::floor(-e.when / span * 100 + 0.5)))));
        } else if (e.when + span > length + 0.02) {
            e.text = withNote(e.text, fmt("  [cut short: last %d%% not received]",
                                          std::min(100, static_cast<int>(std::floor((e.when + span - length) / span * 100 + 0.5)))));
        }
    }
    return events;
}

// --------------------------------------------------------------- the phrases --

namespace {

bool readFile(const std::string& path, std::string& out) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    char buf[65536];
    std::size_t n;
    out.clear();
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0 && out.size() < (64u << 20)) out.append(buf, n);
    std::fclose(f);
    return true;
}

// Written whole or not at all: a temporary file beside it, then renamed.
bool writeFileAtomic(const std::string& path, const std::string& data) {
    std::string tmpl = path + ".XXXXXX";
    std::vector<char> name(tmpl.begin(), tmpl.end());
    name.push_back('\0');
    const int fd = ::mkstemp(&name[0]);
    if (fd < 0) return false;
    bool ok = ::write(fd, data.data(), data.size()) == static_cast<ssize_t>(data.size());
    ok = ::close(fd) == 0 && ok;
    if (ok) ok = ::rename(&name[0], path.c_str()) == 0;
    if (!ok) ::unlink(&name[0]);
    return ok;
}

bool exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

std::string executableFolder() {
    char buf[4096];
#if defined(__APPLE__)
    std::uint32_t size = sizeof buf;
    if (_NSGetExecutablePath(buf, &size) != 0) return std::string();
    std::string p(buf);
#else
    const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof buf - 1);
    if (n <= 0) return std::string();
    std::string p(buf, static_cast<std::size_t>(n));
#endif
    const std::size_t slash = p.rfind('/');
    return slash == std::string::npos ? std::string(".") : p.substr(0, slash);
}

}  // namespace

// A file shipped in data/vara: TUIRADIO_DATA, beside the program (a build
// tree: bin/../data/vara), installed (bin/../share/tuiradio/vara), or here.
std::string dataFile(const std::string& name) {
    std::vector<std::string> places;
    if (const char* d = std::getenv("TUIRADIO_DATA"))
        if (*d) places.push_back(std::string(d) + "/vara/" + name);
    const std::string exe = executableFolder();
    if (!exe.empty()) {
        places.push_back(exe + "/../data/vara/" + name);
        places.push_back(exe + "/../share/tuiradio/vara/" + name);
        places.push_back(exe + "/data/vara/" + name);
    }
    places.push_back("data/vara/" + name);
    for (std::size_t i = 0; i < places.size(); ++i)
        if (exists(places[i])) return places[i];
    return std::string();
}

namespace {

bool loadAudio(const std::string& path, Audio& x, std::string& error) {
    audio::Recording r;
    if (!audio::readAudioFile(path, r, error)) return false;
    x = to48k(r.channel(0), r.rate);
    return true;
}

}  // namespace

// learn_phrases.frames_in(): the 2300 Hz OFDM frames (levels 10-14) of a
// lesson recording, in order.
bool lessonFramesFrom(const Audio& recording, std::vector<std::vector<std::uint8_t> >& frames,
                      std::function<void(const std::string&)> say, std::string& error) {
    std::uint32_t table = 0, white = 0;
    if (!learnSeeds(recording, [](const std::string&) {}, table, white)) {
        error = "the seeds could not be learned from the lesson recording (it needs tone-shift frames)";
        return false;
    }
    say(fmt("    table seed state 0x%06x, whitening seed state 0x%06x", table, white));
    Audio x(48000, 0.0f);
    x.insert(x.end(), recording.begin(), recording.end());
    x.resize(x.size() + 48000, 0.0f);
    std::shared_ptr<const std::vector<Level> > levels = buildLevels(14, table, 2300);
    int longest = 0;
    for (std::size_t i = 0; i < levels->size(); ++i) longest = std::max(longest, (*levels)[i].k);
    const std::vector<std::uint8_t> w = whitening(static_cast<std::size_t>(longest), white);
    std::shared_ptr<const PhaseTable> ph = ofdmPhasors(white);
    OfdmGrids grids;
    std::vector<std::pair<double, std::vector<std::uint8_t> > > found;
    for (int n = 10; n <= 14; ++n) {
        const std::vector<Frame> got = findOfdmFrames(grids, x, (*levels)[static_cast<std::size_t>(n - 1)], *ph, w, OfdmMode::Plain);
        for (std::size_t i = 0; i < got.size(); ++i) found.push_back(std::make_pair(got[i].when, got[i].bytes));
    }
    std::stable_sort(found.begin(), found.end(),
                     [](const std::pair<double, std::vector<std::uint8_t> >& p, const std::pair<double, std::vector<std::uint8_t> >& q) {
                         return p.first < q.first || (p.first == q.first && p.second < q.second);
                     });
    frames.clear();
    for (std::size_t i = 0; i < found.size(); ++i) frames.push_back(found[i].second);
    return true;
}

std::shared_ptr<const Phrases> phrasesFor(const VaraOptions& o, std::function<void(const std::string&)> say,
                                          const std::string& settingsFolder) {
    std::shared_ptr<Phrases> p(new Phrases());
    std::string bytes, error;
    // A file given: that one, or nothing.
    if (!o.phrases.empty()) {
        if (readFile(o.phrases, bytes) && p->load(bytes, error)) return p;
        say("the phrase list " + o.phrases + " could not be read" + (error.empty() ? std::string() : ": " + error));
        return std::shared_ptr<const Phrases>();
    }
    const std::string kept = settingsFolder.empty() ? std::string() : settingsFolder + "/vara-phrases.bin";
    if (!kept.empty() && readFile(kept, bytes) && p->load(bytes, error)) return p;
    // First use: learned from the lesson recording, and kept.
    const std::string lessons = o.lessons.empty() ? dataFile("lessons.flac") : o.lessons;
    if (lessons.empty()) {
        say("no phrase list yet, and the lesson recording (data/vara/lessons.flac) was not found: compressed text is shown as bytes");
        return std::shared_ptr<const Phrases>();
    }
    say("first run: learning the text-compression phrases from " + lessons);
    Audio x;
    if (!loadAudio(lessons, x, error)) {
        say("  " + error);
        return std::shared_ptr<const Phrases>();
    }
    say(fmt("  %s: %.1f s; learning the seeds from it", lessons.c_str(), x.size() / kRate));
    std::vector<std::vector<std::uint8_t> > frames;
    if (!lessonFramesFrom(x, frames, [&say](const std::string& t) { say(t); }, error)) {
        say("  " + error);
        return std::shared_ptr<const Phrases>();
    }
    if (!learnPhrases(frames, *p, [&say](const std::string& t) { say("  " + t); }) || p->empty()) {
        say("  nothing could be learned from it");
        return std::shared_ptr<const Phrases>();
    }
    if (!kept.empty()) {
        ::mkdir(settingsFolder.c_str(), 0700);
        if (writeFileAtomic(kept, p->save()))
            say(fmt("  %d entries in %d books written to %s", static_cast<int>(p->size()), p->books(), kept.c_str()));
    }
    return p;
}

// ------------------------------------------------------------ decodeRecording --

namespace {

std::string seedingList(std::uint32_t state) {
    const std::vector<int> n = seedingNumbers(state);
    std::string out = "[";
    for (std::size_t i = 0; i < n.size(); ++i) out += (i ? ", " : "") + fmt("%d", n[i]);
    return out + "]";
}

}  // namespace

bool decodeRecording(const std::string& path, const VaraOptions& o, std::function<void(const std::string&)> say,
                     std::string& error) {
    if (!checkOptions(o, error)) return false;
    const char* home = std::getenv("HOME");
    const char* cfg = std::getenv("TUIRADIO_CONFIG");
    const std::string folder = cfg && *cfg ? cfg : (home ? std::string(home) + "/.config/tuiradio" : std::string());
    std::shared_ptr<const Phrases> phrases = phrasesFor(o, say, folder);
    Audio x;
    if (!loadAudio(path, x, error)) return false;
    say(fmt("%s: %.1f s", path.c_str(), x.size() / kRate));
    std::uint32_t table = o.tableSeed, white = o.whiteSeed;
    if (!o.haveSeeds) {
        say("learning the seeds from this recording:");
        if (!learnSeeds(x, say, table, white)) {
            error = "the seeds could not be learned: this recording has no two readable tone-shift frames of one level";
            return false;
        }
        say(fmt("  -> table seed state 0x%06x (seeding numbers that give it: %s)", table, seedingList(table).c_str()));
        say(fmt("  -> whitening seed state 0x%06x (seeding numbers that give it: %s)", white, seedingList(white).c_str()));
    }
    const std::vector<Event> events = decodeAll(x, o, table, white, phrases.get());
    for (std::size_t i = 0; i < events.size(); ++i) say(fmt("  t=%8.3f s  ", events[i].when) + events[i].text);
    std::vector<Transmission> runs;
    std::vector<HeardBroadcast> broadcasts;
    transmissions(events, phrases.get(), runs, broadcasts);
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const std::vector<ConversationLine> said = conversation(runs[r]);
        if (said.empty()) continue;
        say(fmt("  transmission at %.1f s", runs[r].start) + (runs[r].caller.empty() ? std::string() : ", connection opened by " + runs[r].caller) +
            fmt(": %d bytes in %d data frame(s)", static_cast<int>(runs[r].data.size()), runs[r].frames));
        for (std::size_t l = 0; l < said.size(); ++l) say("        " + (said[l].note ? "(" + said[l].line + ")" : said[l].line));
    }
    if (!o.saveFolder.empty()) {
        std::vector<SavedFile> saved;
        std::string why;
        const bool ok = saveTransmissions(events, phrases.get(), o.saveFolder, path, saved, why);
        for (std::size_t i = 0; i < saved.size(); ++i) say("  saved " + saved[i].path + ": " + saved[i].what);
        if (!ok) say("  could not save: " + why);
    }
    int counts[5] = {0, 0, 0, 0, 0};
    const char* kinds[5] = {"data", "callsign", "control", "morse", "tuning"};
    for (std::size_t i = 0; i < events.size(); ++i)
        for (int k = 0; k < 5; ++k)
            if (events[i].kind == kinds[k]) ++counts[k];
    say(fmt("%d data frame(s), %d callsign frame(s), %d control frame(s), %d Morse identification(s), %d tuning tone(s)", counts[0],
            counts[1], counts[2], counts[3], counts[4]));
    return true;
}

// -------------------------------------------------------------- VaraDecoder --

namespace {

// The last look's spectrogram: 0-3 kHz in 23.4 Hz bins, about 150 rows.
void spectrogram(const Audio& x, VaraView& v) {
    const int n = 2048, hop = 1024;
    const int cols = 128;  // 0..3000 Hz
    if (x.size() < static_cast<std::size_t>(n)) return;
    const std::size_t frames = (x.size() - n) / hop + 1;
    const std::size_t group = std::max<std::size_t>(1, frames / 150);
    Fft plan(n);
    std::vector<double> window(n);
    for (int i = 0; i < n; ++i) window[static_cast<std::size_t>(i)] = 0.5 - 0.5 * std::cos(2 * 3.14159265358979 * i / n);
    std::vector<Cd> buf(n);
    std::vector<double> acc(cols, 0.0);
    v.spectrum.clear();
    std::size_t inGroup = 0;
    for (std::size_t f = 0; f < frames; ++f) {
        for (int i = 0; i < n; ++i) buf[static_cast<std::size_t>(i)] = Cd(x[f * hop + static_cast<std::size_t>(i)] * window[static_cast<std::size_t>(i)], 0);
        plan.transform(buf);
        for (int c = 0; c < cols; ++c) acc[static_cast<std::size_t>(c)] += std::norm(buf[static_cast<std::size_t>(c)]);
        if (++inGroup == group || f + 1 == frames) {
            for (int c = 0; c < cols; ++c) {
                v.spectrum.push_back(static_cast<float>(10 * std::log10(acc[static_cast<std::size_t>(c)] / inGroup + 1e-12)));
                acc[static_cast<std::size_t>(c)] = 0;
            }
            inGroup = 0;
        }
    }
    v.spectrumColumns = cols;
    v.spectrumFirstHz = 0;
    v.spectrumBinHz = kRate / n;
    v.spectrumStepSeconds = static_cast<double>(group * hop) / kRate;
}

std::string clockText(double unix) {
    if (!std::isfinite(unix)) return "--:--:--";
    const std::time_t t = static_cast<std::time_t>(unix);
    std::tm tm;
    gmtime_r(&t, &tm);
    char buf[16];
    std::strftime(buf, sizeof buf, "%H:%M:%S", &tm);
    return buf;
}

}  // namespace

// The live receiver behind it (src/modem/LiveReceiver, the VARA-Modem API):
// a window of options.window seconds (6-60), a look every quarter window
// (at least 2 s), each event reported once from the first look that holds
// all of it.
namespace {

modem::LiveReceiver::Config liveConfig(const VaraOptions& o, const std::string& folder) {
    modem::LiveReceiver::Config c;
    c.options = o;
    c.window = std::max(6.0, std::min(60.0, o.window));
    c.hop = std::max(2.0, std::min(c.window / 2, c.window / 4));
    c.hold = 2;
    c.settingsFolder = folder;
    return c;
}

// The view before the first look: what the decoder is waiting for.
std::shared_ptr<const VaraView> firstView(const VaraOptions& o) {
    std::shared_ptr<VaraView> v(new VaraView());
    v->seedsKnown = o.haveSeeds;
    v->tableSeed = o.haveSeeds ? o.tableSeed : 0;
    v->whiteSeed = o.haveSeeds ? o.whiteSeed : 0;
    v->state = o.haveSeeds ? "listening" : "learning the seeds from the air (needs two tone-shift frames)";
    return v;
}

}  // namespace

VaraDecoder::VaraDecoder() : lastTimestamp_(std::nan("")), started_(false), view_(new VaraView()), confirmed_(false), seedsReported_(false) {}

VaraDecoder::~VaraDecoder() {
    if (rx_) rx_->stop();
}

Kind VaraDecoder::kind() const { return Kind::Vara; }

void VaraDecoder::setOptions(const VaraOptions& o) {
    options_ = o;
    if (rx_) rx_->stop();
    rx_.reset();
    started_ = false;  // (started again, with these, by the next process())
    std::lock_guard<std::mutex> lock(mutex_);
    if (view_->looks == 0) view_ = firstView(options_);
    seedsReported_ = o.haveSeeds;
}

void VaraDecoder::setTimestamp(double unixSeconds) { lastTimestamp_ = unixSeconds; }

void VaraDecoder::reset() {
    if (rx_) rx_->stop();
    rx_.reset();
    started_ = false;
    std::lock_guard<std::mutex> lock(mutex_);
    text_.clear();
    view_ = firstView(options_);
    confirmed_ = false;
    seedsReported_ = options_.haveSeeds;
}

void VaraDecoder::startReceiver() {
    rx_.reset(new modem::LiveReceiver());
    std::string error;
    if (!rx_->configure(liveConfig(options_, settingsFolder_), error)) {
        std::lock_guard<std::mutex> lock(mutex_);
        text_ += "VARA: " + error + "\n";
        rx_.reset();
        return;
    }
    rx_->setHandler([this](const modem::Heard& h) { heard(h); });
    rx_->setLookHandler([this](const modem::Look& lk) { looked(lk); });
    rx_->start(std::isfinite(lastTimestamp_) ? lastTimestamp_ : 0);
}

void VaraDecoder::process(const float* audio, std::size_t n, double rate) {
    if (!audio || n == 0 || !(rate > 0)) return;
    if (!started_) {
        started_ = true;
        startReceiver();
    }
    if (rx_) rx_->push(audio, n, rate);
}

// An event, once (on the receiver's worker).
void VaraDecoder::heard(const modem::Heard& h) {
    std::lock_guard<std::mutex> lock(mutex_);
    text_ += clockText(h.wallClock) + "  " + h.event.text + "\n";
    std::shared_ptr<VaraView> v(new VaraView(*view_));
    v->events.push_back(h.event);
    if (v->events.size() > VaraView::kMaxEvents) v->events.erase(v->events.begin(), v->events.end() - static_cast<long>(VaraView::kMaxEvents));
    view_ = v;
    const std::string& k = h.event.kind;
    if (k == "data" || k == "callsign" || k == "control") confirmed_ = true;
}

// A look (on the receiver's worker): the state, the seeds, the spectrogram.
void VaraDecoder::looked(const modem::Look& lk) {
    const modem::LiveStats st = rx_ ? rx_->stats() : modem::LiveStats();
    std::shared_ptr<VaraView> v;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        v.reset(new VaraView(*view_));
    }
    ++v->looks;
    v->heardSeconds = lk.window ? lk.start + lk.window->size() / kRate : st.heardSeconds;
    v->behind = st.behind;
    v->seedsKnown = st.seedsKnown;
    v->tableSeed = st.tableSeed;
    v->whiteSeed = st.whiteSeed;
    v->state = st.seedsKnown ? "listening" : "learning the seeds from the air (needs two tone-shift frames)";
    if (lk.seedHits) {
        v->seedHits = *lk.seedHits;
        v->seedLevel = lk.seedLevel;
    }
    if (lk.window) spectrogram(*lk.window, *v);
    std::lock_guard<std::mutex> lock(mutex_);
    if (st.seedsKnown && !seedsReported_) {
        seedsReported_ = true;
        confirmed_ = true;  // (only VARA's tone-shift frames give the seeds: proof enough)
        text_ += fmt("seeds learned from the air: table state 0x%06x, whitening state 0x%06x\n", st.tableSeed, st.whiteSeed);
    }
    if (st.behind) v->state += "  (falling behind: narrow the bandwidths or levels)";
    view_ = v;
}

void VaraDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.swap(text_);
    text_.clear();
}

Status VaraDecoder::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    Status s;
    s.mode = "VARA HF";
    s.signal = confirmed_;
    s.locked = view_->seedsKnown;
    s.characters = static_cast<unsigned>(view_->events.size());
    s.info = view_->state.empty() ? std::string("listening") : view_->state;
    return s;
}

std::shared_ptr<const VaraView> VaraDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

bool VaraDecoder::confirmed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return confirmed_;
}

}  // namespace vara
}  // namespace dec
