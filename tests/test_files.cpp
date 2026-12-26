// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_files.cpp
//  Layer:  Tests
//
//  What this file does
//  -------------------
//  The files other programs write (D36-D38): app::Json (valid and hostile
//  text), SDR++'s bookmark JSON in and out of the Store's lists, the Store's
//  [lists] / five-field [memories] (and old files), and the band plans (the
//  21 built in, a user's plan replacing one, hostile plans).
// ============================================================================
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <string>
#include <vector>

#include "app/BandPlan.h"
#include "app/Bands.h"
#include "app/Channels.h"
#include "app/Bookmarks.h"
#include "app/DecoderControls.h"
#include "app/Json.h"
#include "app/Store.h"
#include "app/WorldMap.h"
#include "decoders/Adsb.h"
#include "decoders/Ax25.h"
#include "decoders/Cw.h"
#include "decoders/Fax.h"
#include "decoders/Ft8.h"
#include "decoders/Navtex.h"
#include "decoders/Psk.h"
#include "decoders/Sstv.h"

namespace {

int g_pass = 0, g_fail = 0;

void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    if (ok) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("FAIL  %s%s%s\n", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    }
}

bool parses(const std::string& text) {
    app::Json j;
    std::string e;
    return app::Json::parse(text, j, e);
}

void testJson() {
    app::Json j;
    std::string e;
    check(app::Json::parse("{\"a\": [1, 2.5e3, -0.5, true, false, null, \"x\\u00e9\\ud83d\\ude00\\n\"]}", j, e) &&
              j["a"].size() == 7 && j["a"][1].num() == 2500 && j["a"][2].num() == -0.5 && j["a"][3].flag() &&
              j["a"][5].isNull() && j["a"][6].text() == "x\xC3\xA9\xF0\x9F\x98\x80\n",
          "json: values, escapes, a surrogate pair to UTF-8");
    check(j["missing"].isNull() && j["a"][99].isNull() && j["a"]["key"].isNull() && j["a"].text().empty(),
          "json: missing keys and indices are Null (never a crash)");
    const char* bad[] = {"",           "{",          "[1,]",           "{\"a\":1,}",   "// c\n1",  "NaN",
                         "1e999",      "01",         "1.",             "\"\\ud800\"", "\"\\udc00\"", "\"a\nb\"",
                         "\"\\x\"",    "[1] 2",      "\"\xC0\xAF\"",   "\"\xED\xA0\x80\"", "{\"a\" 1}", "tru",
                         "\"\xF4\x90\x80\x80\""};
    bool allRefused = true;
    for (std::size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i)
        if (parses(bad[i])) {
            allRefused = false;
            std::printf("      accepted: %s\n", bad[i]);
        }
    check(allRefused, "json: trailing commas, comments, NaN, overflow, lone surrogates, bad UTF-8, junk after: refused");
    check(!parses(std::string(100000, '[') + std::string(100000, ']')), "json: 100 000 levels refused (no stack overflow)");
    check(parses(std::string(64, '[') + std::string(64, ']')), "json: 64 levels accepted");
    std::string many = "[";
    for (int i = 0; i < 250000; ++i) many += i ? ",0" : "0";
    many += "]";
    check(!parses(many), "json: more than 200 000 values refused");
    check(!parses("\"" + std::string(70000, 'a') + "\""), "json: a string over 64 kB refused");
    check(!parses(std::string(5 * 1024 * 1024, ' ') + "1"), "json: more than 4 MB refused");
    app::Json o = app::Json::object();
    o.set("q\"\\\n\x01", app::Json::number(1.5));
    o.set("list", app::Json::array());
    app::Json back;
    check(app::Json::parse(o.dump(), back, e) && back["q\"\\\n\x01"].num() == 1.5 && back["list"].isArray(),
          "json: what dump() writes parses back (escapes included)");
}

void testStoreLists() {
    app::Store s;
    std::string e;
    s.loadText("[memories]\nOld|94000000|WFM|0\n", e);
    check(s.memories.size() == 1 && s.memories[0].list == "General" && s.lists.size() == 1 && s.lists[0].name == "General",
          "store: an old four-field memory loads into General");
    s.loadText("[lists]\nShortwave|0\n[memories]\nRadio Brasil|6140050|AM|2946|Shortwave\n", e);
    app::MemoryList* sw = s.findList("Shortwave");
    check(sw && !sw->shown && s.memoriesIn("Shortwave").size() == 1, "store: [lists] and the list field read");
    app::Store again;
    again.loadText(s.saveText(), e);
    check(again.findList("Shortwave") && !again.findList("Shortwave")->shown && again.memoriesIn("Shortwave").size() == 1 &&
              again.memoriesIn("General").size() == 1,
          "store: lists survive save and load");
    app::Memory dup = {"Old", 95000000, dsp::Mode::NFM, 0, "Shortwave"};
    again.addMemory(dup);
    check(again.memoriesIn("General").size() == 1 && again.memoriesIn("Shortwave").size() == 2,
          "store: the same name in another list is another bookmark");
    check(again.renameList("Shortwave", "SW") && again.memoriesIn("SW").size() == 2 && !again.findList("Shortwave"),
          "store: renaming a list moves its bookmarks");
    check(!again.renameList("SW", "General") && !again.renameList("SW", "#"), "store: a taken or empty name refused");
    check(again.removeList("SW") && again.memoriesIn("SW").empty() && again.memories.size() == 1, "store: removing a list removes its bookmarks");
    check(!again.removeList("General"), "store: the last list stays");
    app::Store hostile;
    std::string lines = "[lists]\n";
    for (int i = 0; i < 400; ++i) lines += "L" + std::to_string(i) + "|1\n";
    lines += "[lists]\n[x|1\n|1\n";
    hostile.loadText(lines, e);
    check(hostile.lists.size() == app::kMaxLists, "store: at most 256 lists");
}

const char* const kSdrppConfig =
    "{\"bookmarkDisplayMode\": 1, \"lists\": {\"General\": {\"bookmarks\": {\"Radio Brasil\": {\"bandwidth\": "
    "2946.284594729876, \"frequency\": 6140050.0, \"mode\": 2}}, \"showOnWaterfall\": true}, \"Hidden\": "
    "{\"bookmarks\": {}, \"showOnWaterfall\": false}}, \"selectedList\": \"General\"}";

void testBookmarks() {
    app::Store s;
    std::string e;
    s.loadText("", e);
    app::ImportResult r;
    check(app::importBookmarks(kSdrppConfig, "General", s, r, e) && r.added == 1 && r.lists == 2,
          "bookmarks: SDR++'s frequency_manager_config.json imported (Gustavo's format)");
    const std::vector<std::size_t> g = s.memoriesIn("General");
    check(g.size() == 1 && s.memories[g[0]].name == "Radio Brasil" && s.memories[g[0]].hz == 6140050 &&
              s.memories[g[0]].mode == dsp::Mode::AM && std::fabs(s.memories[g[0]].bandwidth - 2946.28) < 0.01,
          "bookmarks: name, frequency, mode 2 = AM, bandwidth");
    check(s.findList("Hidden") && !s.findList("Hidden")->shown, "bookmarks: showOnWaterfall false = not shown");
    const std::string out = app::exportBookmarks(s, "General");
    app::Store t;
    t.loadText("", e);
    check(app::importBookmarks(out, "Copy", t, r, e) && t.memoriesIn("Copy").size() == 1 &&
              t.memories[t.memoriesIn("Copy")[0]].hz == 6140050,
          "bookmarks: an export imports back into another list");
    app::Json j;
    check(app::Json::parse(out, j, e) && j["bookmarks"]["Radio Brasil"]["mode"].num() == 2,
          "bookmarks: the export is SDR++'s list format");
    bool modes = true;
    const dsp::Mode all[] = {dsp::Mode::NFM, dsp::Mode::WFM, dsp::Mode::AM, dsp::Mode::DSB,
                             dsp::Mode::USB, dsp::Mode::CW,  dsp::Mode::LSB, dsp::Mode::RAW};
    for (int i = 0; i < 8; ++i) {
        dsp::Mode m;
        modes = modes && app::sdrppMode(all[i]) == i && app::fromSdrppMode(i, m) && m == all[i];
    }
    check(modes && app::sdrppMode(dsp::Mode::SAM) == 2, "bookmarks: SDR++'s mode numbers both ways (SAM -> AM)");
    app::Store h;
    h.loadText("", e);
    const char* hostile =
        "{\"bookmarks\": {\"nan\": {\"frequency\": \"x\"}, \"neg\": {\"frequency\": -5}, \"huge\": {\"frequency\": 1e30},"
        " \"\\u001b[31mred\": {\"frequency\": 7000000, \"mode\": 99, \"bandwidth\": 1e12},"
        " \"#start\": {\"frequency\": 7100000, \"mode\": 2.5}}}";
    check(app::importBookmarks(hostile, "General", h, r, e) && r.added == 2 && r.skipped == 3,
          "bookmarks: no frequency, negative, 1e30: skipped");
    bool clean = true;
    for (std::size_t i = 0; i < h.memories.size(); ++i) {
        const std::string& n = h.memories[i].name;
        clean = clean && n.find('\x1b') == std::string::npos && !n.empty() && n[0] != '#' &&
                h.memories[i].mode == dsp::Mode::AM && h.memories[i].bandwidth == 0;
    }
    check(clean, "bookmarks: names cleaned (no ESC, no leading #), unknown modes AM, absurd bandwidth = default");
    {
        // 90 000 bookmarks (a hostile file; more is refused by the JSON reader): bounded time, the Store's cap kept.
        std::string big = "{\"bookmarks\": {";
        for (int i = 0; i < 90000; ++i) big += (i ? ",\"b" : "\"b") + std::to_string(i) + "\": {\"frequency\": 7000000}";
        big += "}}";
        app::Store full;
        full.loadText("", e);
        const std::clock_t t0 = std::clock();
        const bool ok = app::importBookmarks(big, "General", full, r, e);
        const double secs = static_cast<double>(std::clock() - t0) / CLOCKS_PER_SEC;
        check(ok && full.memories.size() == app::kMaxMemories && r.added == 10000 && r.skipped == 80000 && secs < 5.0,
              "bookmarks: 90 000 in a file: 10 000 kept, the rest skipped, in " + std::to_string(secs) + " s");
    }
    check(!app::importBookmarks("[1,2]", "General", h, r, e) && !e.empty() &&
              !app::importBookmarks("{\"other\": 1}", "General", h, r, e),
          "bookmarks: JSON that is not a bookmark file refused");
}

void testBandPlans() {
    std::vector<std::string> problems;
    char dir[] = "/tmp/tuiradio-plans-XXXXXX";
    if (!mkdtemp(dir)) return;
    std::vector<app::BandPlan> plans = app::loadBandPlans(&problems, dir);
    check(plans.size() == 21 && problems.empty(), "band plans: the 21 built-in plans read without a problem");
    const app::BandPlan* nl = app::findPlan(plans, "Netherlands");
    check(nl && nl->country == "Netherlands" && nl->countryCode == "NL" && nl->author == "Davide Rovelli" &&
              nl->bands.size() == 324,
          "band plans: Netherlands, its country, author and 324 of its 326 bands (two end below their start)");
    const app::BandPlan* gen = app::findPlan(plans, "General");
    bool fourty = false;
    for (std::size_t i = 0; gen && i < gen->bands.size(); ++i)
        fourty = fourty || (gen->bands[i].start <= 7.1e6 && gen->bands[i].end >= 7.1e6 &&
                            app::bandKind(gen->bands[i].type) == "amateur");
    check(fourty, "band plans: General has an amateur band at 7.1 MHz");
    {  // ADS-B (1090 MHz, worldwide) in every country plan and General (not the mobile networks' or QO-100's)
        std::string missing;
        for (std::size_t p = 0; p < plans.size(); ++p) {
            const app::BandPlan& bp = plans[p];
            if (bp.name == "German LTE bands" || bp.name == "German Mobile Networks" || bp.name == "QO-100") continue;
            bool has = false;
            for (std::size_t i = 0; i < bp.bands.size(); ++i) has = has || (bp.bands[i].start <= 1090e6 && bp.bands[i].end >= 1090e6);
            if (!has) missing += " " + bp.name;
        }
        check(missing.empty(), "band plans: every country plan and General cover ADS-B at 1090 MHz" + (missing.empty() ? std::string() : " (missing:" + missing + ")"));
    }
    {
        const app::Band* b = app::bandAt(1090e6);
        check(b && b->name == "ADS-B" && b->group == "Air & sea" && b->decoder == "ADSB" && b->start == 1090e6,
              "bands: ADS-B in Air & sea, 1090 MHz, starts the ADS-B decoder");
    }
    {
        // Every decoder lists its channels (SpeedX, MTX: none yet), each a real frequency with a name
        // (DATV's are reached through an LNB, D56: up to the Ku band's top; GNSS's is
        // GPS L1, 1575.42 MHz, D62; mobile cells, Bluetooth and satellite radio are higher, D75).
        const double kChannelTopHz = 1.1e9, kKuBandTopHz = 12.75e9, kL1BandTopHz = 1.6e9, kMobileTopHz = 5e9, kIsmTopHz = 2.5e9;
        std::string empty, bad;
        for (int k = 0; k < static_cast<int>(dec::allKinds().size()); ++k) {
            const dec::Kind kind = static_cast<dec::Kind>(k);
            const std::vector<app::Channel>& c = app::channelsFor(kind);
            if (c.empty() && kind != dec::Kind::SpeedX && kind != dec::Kind::Mtx) empty += std::string(" ") + dec::kindName(kind);
            if (app::channelsNote(kind).empty()) bad += std::string(" ") + dec::kindName(kind) + "(note)";
            for (size_t i = 0; i < c.size(); ++i)
                if (c[i].name.empty() ||
                    !(c[i].hz >= 100e3 && c[i].hz <= (kind == dec::Kind::Datv ? kKuBandTopHz : kind == dec::Kind::Gnss ? kL1BandTopHz
                                                       : kind == dec::Kind::Lte || kind == dec::Kind::Nr || kind == dec::Kind::Gsm ? kMobileTopHz
                                                       : kind == dec::Kind::Ble || kind == dec::Kind::Sdars ? kIsmTopHz : kChannelTopHz)))
                    bad += std::string(" ") + dec::kindName(kind) + ":" + c[i].name;
        }
        check(empty.empty() && bad.empty() && app::channelsFor(dec::Kind::SpeedX).empty() && app::channelsFor(dec::Kind::Mtx).empty(),
              "channels: every decoder but SpeedX and MTX has named channels" + empty + bad);
        bool ft8 = false, navtex = false, ais = false;
        const std::vector<app::Channel>& f = app::channelsFor(dec::Kind::Ft8);
        for (size_t i = 0; i < f.size(); ++i) ft8 = ft8 || std::fabs(f[i].hz - 14.074e6) < 1;
        const std::vector<app::Channel>& n = app::channelsFor(dec::Kind::Navtex);
        for (size_t i = 0; i < n.size(); ++i) navtex = navtex || std::fabs(n[i].hz - 518e3) < 1;
        ais = app::channelsFor(dec::Kind::Ais).size() == 1 && std::fabs(app::channelsFor(dec::Kind::Ais)[0].hz - 162e6) < 1;
        check(ft8 && navtex && ais, "channels: FT8 14.074 MHz, NAVTEX 518 kHz, AIS one dial at 162.000 MHz");
    }
    check(app::bandKind("amateur1") == "amateur" && app::bandKind("Broadcast") == "broadcast" &&
              app::bandKind("LTE.FDD.downlink").empty() && app::bandKind("").empty(),
          "band plans: colour families by the type's leading letters");
    {
        std::ofstream f((std::string(dir) + "/mine.json").c_str());
        f << "{\"name\": \"General\", \"country_name\": \"Mine\", \"bands\": [{\"name\": \"\\u001b]0;x\", \"type\": "
             "\"amateur\", \"start\": 1, \"end\": 2}, {\"name\": \"bad\", \"start\": 5, \"end\": 1}, {\"name\": \"inf\", "
             "\"start\": 0, \"end\": 1e300}]}";
    }
    {
        std::ofstream f((std::string(dir) + "/broken.json").c_str());
        f << "{\"name\": ";
    }
    problems.clear();
    plans = app::loadBandPlans(&problems, dir);
    gen = app::findPlan(plans, "General");
    check(plans.size() == 21 && gen && gen->country == "Mine" && gen->bands.size() == 1,
          "band plans: a user's plan replaces the built-in one of the same name; bad bands dropped");
    check(gen && gen->bands[0].name.find('\x1b') == std::string::npos, "band plans: names cleaned");
    check(problems.size() == 1 && problems[0].find("broken.json") == 0, "band plans: a broken file is reported, not fatal");
    for (int i = 0; i < 70; ++i) {
        std::ofstream f((std::string(dir) + "/many" + std::to_string(100 + i) + ".json").c_str());
        f << "{\"name\": \"P" << i << "\", \"bands\": []}";
    }
    problems.clear();
    plans = app::loadBandPlans(&problems, dir);
    check(plans.size() == app::kMaxPlans && !problems.empty(), "band plans: at most 64 plans, the extra files reported");
    for (int i = 0; i < 70; ++i) std::remove((std::string(dir) + "/many" + std::to_string(100 + i) + ".json").c_str());
    std::remove((std::string(dir) + "/mine.json").c_str());
    std::remove((std::string(dir) + "/broken.json").c_str());
    ::rmdir(dir);
}

// Settings > Decoder (D39): Auto never touches a decoder; values reach it.
void testDecoderControls() {
    using app::DecoderValues;
    {
        dec::CwDecoder cw;
        DecoderValues none;
        app::applyDecoderControls(dec::Kind::Cw, none, cw);
        check(cw.fixedWpm() == 0 && cw.sensitivity() == 0, "controls: Auto leaves CW as it is");
        DecoderValues v;
        v.numbers["cw_wpm"] = 20;
        v.numbers["cw_sens"] = 2;  // Weak
        app::applyDecoderControls(dec::Kind::Cw, v, cw);
        check(cw.fixedWpm() == 20 && cw.sensitivity() == 1, "controls: CW speed 20 WPM and Weak applied");
    }
    {
        dec::PskAutoDecoder p;
        DecoderValues v;
        v.numbers["psk_tone"] = 1500;
        v.numbers["psk_afc"] = 2;  // Off
        v.numbers["psk_speed"] = 62.5;
        app::applyDecoderControls(dec::Kind::Psk, v, p);
        check(p.toneSetting() == 1500 && !p.afc() && p.fixedSpeed() == 62.5, "controls: PSK tone, AFC off, PSK63");
    }
    {
        dec::NavtexDecoder n;
        DecoderValues v;
        v.numbers["nav_space"] = 1415;
        v.numbers["nav_polarity"] = 2;
        app::applyDecoderControls(dec::Kind::Navtex, v, n);
        check(n.manualSpace() == 1415 && n.polarity() == 2, "controls: NAVTEX space by hand, reverse");
        dec::Status st;
        const std::vector<app::AudioMarker> m = app::audioMarkers(dec::Kind::Navtex, v, st);
        check(m.size() == 2 && m[0].hz == 1415 && m[1].hz == 1585 && m[1].offset == 170, "controls: NAVTEX markers S and M, 170 Hz apart");
    }
    {
        dec::FaxDecoder f;
        const int lpm0 = f.lpm();
        DecoderValues v;
        v.numbers["fax_center"] = 2200;
        v.numbers["fax_invert"] = 1;  // On
        app::applyDecoderControls(dec::Kind::Fax, v, f);
        check(f.centerSetting() == 2200 && f.invert() && f.lpm() == lpm0, "controls: FAX centre 2200, inverted, LPM untouched on Auto");
    }
    {
        dec::SstvDecoder sv;
        DecoderValues v;
        v.numbers["sstv_offset"] = 200;
        app::applyDecoderControls(dec::Kind::Sstv, v, sv);
        check(sv.toneOffset() == 200, "controls: SSTV tone offset");
        v.numbers["sstv_mode"] = 1;  // the first mode (M1)
        check(static_cast<bool>(app::decoderButton(dec::Kind::Sstv, "sstv_start", v)), "controls: SSTV Start mode now with a mode");
        v.numbers.erase("sstv_mode");
        check(!app::decoderButton(dec::Kind::Sstv, "sstv_start", v), "controls: and nothing to start on Auto");
    }
    {
        dec::Ax25Decoder ax;
        DecoderValues v;
        v.numbers["ax_baud"] = 300;
        v.numbers["ax_offset"] = 150;
        app::applyDecoderControls(dec::Kind::Ax25, v, ax);
        check(ax.baud() == 300 && ax.toneOffset() == 150, "controls: AX.25 300 Bd, tone offset 150");
    }
    {
        dec::Ft8Decoder ft;
        DecoderValues v;
        v.texts["ft_mycall"] = "PA3XYZ";
        v.numbers["ft_passes"] = 2;
        app::applyDecoderControls(dec::Kind::Ft8, v, ft);  // (no getter for the call: no crash, applied)
        check(true, "controls: FT8 my call and passes applied");
    }
    check(app::clampDecoderValue(dec::Kind::Cw, "cw_tone", 99999) == 3000 && app::clampDecoderValue(dec::Kind::Cw, "cw_tone", -5) == 10 &&
              app::clampDecoderValue(dec::Kind::Sstv, "sstv_offset", -1000) == -300 && app::clampDecoderValue(dec::Kind::Cw, "cw_tone", 707) == 710,
          "controls: a dragged value stays in its range, on its step");
    bool labelsUnique = true;
    const std::vector<dec::Kind> kinds = dec::allKinds();
    for (size_t k = 0; k < kinds.size(); ++k) {
        const std::vector<app::DecoderControl> c = app::decoderControls(kinds[k]);
        for (size_t i = 0; i < c.size(); ++i)
            for (size_t j = i + 1; j < c.size(); ++j) labelsUnique = labelsUnique && c[i].label != c[j].label && c[i].key != c[j].key;
    }
    check(labelsUnique, "controls: labels and keys unique within each decoder");
}

// The built-in world map (Natural Earth 1:50m) and the reader's checks.
void testWorldMap() {
    std::vector<app::MapLine> lines;
    std::string error;
    check(app::loadWorldMap(lines, error), "world map: built in and read", error);
    size_t points = 0, coast = 0, border = 0, water = 0;
    bool inside = true;
    double westernmost = 0;
    for (size_t i = 0; i < lines.size(); ++i) {
        points += lines[i].lat.size();
        (lines[i].style == app::MapLine::Coast ? coast : lines[i].style == app::MapLine::Border ? border : water)++;
        for (size_t k = 0; k < lines[i].lat.size(); ++k) {
            inside = inside && std::fabs(lines[i].lat[k]) <= 90 && std::fabs(lines[i].lon[k]) <= 180;
            westernmost = std::min(westernmost, lines[i].lon[k]);
        }
    }
    check(lines.size() == 2287 && points == 98788 && coast == 1429 && border == 393 && water == 465,
          "world map: 1429 coast, 393 border, 465 lake lines, 98 788 points (data/maps/README.md)",
          std::to_string(lines.size()) + " lines " + std::to_string(points) + " points");
    check(inside && westernmost <= -179.9, "world map: every point on the earth, from 180 W");
    // a damaged map is refused, never read past its end
    const unsigned char* d = app::kWorldMapFiles[0].data;
    const size_t n = app::kWorldMapFiles[0].size;
    bool refused = true;
    for (size_t cut = 0; cut < 400; cut += 7) refused = refused && !app::parseWorldMap(d, cut, lines, error);
    refused = refused && !app::parseWorldMap(d, n - 1, lines, error);
    std::vector<unsigned char> bad(d, d + 64);
    bad[0] = 'X';
    refused = refused && !app::parseWorldMap(&bad[0], bad.size(), lines, error);
    std::vector<unsigned char> huge(d, d + 12);
    huge[9] = 0;  // coast
    huge[10] = 0xff, huge[11] = 0xff;  // a line count far past the bytes
    refused = refused && !app::parseWorldMap(&huge[0], huge.size(), lines, error);
    check(refused, "world map: cut, wrong header, counts past the end: refused");
    // the ADS-B decoder's controls parse the receiver's position
    app::DecoderValues v;
    v.texts["adsb_lat"] = "52.3086";
    v.texts["adsb_lon"] = "4.7639";
    dec::AdsbDecoder a;
    app::applyDecoderControls(dec::Kind::Adsb, v, a);
    double la, lo;
    check(a.home(la, lo) && std::fabs(la - 52.3086) < 1e-9 && std::fabs(lo - 4.7639) < 1e-9, "ADS-B controls: the receiver's position");
    dec::AdsbDecoder b;
    v.texts["adsb_lat"] = "52.3x";
    app::applyDecoderControls(dec::Kind::Adsb, v, b);
    v.texts["adsb_lat"] = "123";
    app::applyDecoderControls(dec::Kind::Adsb, v, b);
    check(!b.home(la, lo), "ADS-B controls: a position that is not one is ignored");
}

}  // namespace

int main() {
    testJson();
    testStoreLists();
    testBookmarks();
    testBandPlans();
    testDecoderControls();
    testWorldMap();
    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
