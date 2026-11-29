// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Bookmarks.cpp
//  Layer:  Application (the Frequency Manager's files, D36)
//
//  What this file does
//  -------------------
//  Implements Bookmarks.h: SDR++'s bookmark JSON in and out (§8a).
// ============================================================================
#include "Bookmarks.h"

#include <cmath>
#include <cstdlib>

#include "Json.h"

namespace app {

namespace {

const double kMinHz = 1e3;            // as the dial (Options: 1 kHz - 6 GHz)
const double kMaxHz = 6e9;
const double kMaxBandwidthHz = 10e6;  // above: the mode's default

// SDR++'s order (its RadioModule's mode list).
const dsp::Mode kSdrppModes[] = {dsp::Mode::NFM, dsp::Mode::WFM, dsp::Mode::AM,  dsp::Mode::DSB,
                                 dsp::Mode::USB, dsp::Mode::CW,  dsp::Mode::LSB, dsp::Mode::RAW};
const int kSdrppModeCount = sizeof kSdrppModes / sizeof kSdrppModes[0];

// The bookmarks of one {"NAME": {...}} object into a list.
void takeBookmarks(const Json& bookmarks, const std::string& list, Store& store, ImportResult& r) {
    for (std::size_t i = 0; i < bookmarks.size(); ++i) {
        if (store.memories.size() >= kMaxMemories) {  // full: the rest without a look (bounded time)
            r.skipped += static_cast<int>(bookmarks.size() - i);
            return;
        }
        const Json& b = bookmarks[i];
        Memory m;
        m.name = cleanLead(bookmarks.keyAt(i));
        m.hz = b["frequency"].num(0);
        if (m.name.empty() || !(m.hz >= kMinHz && m.hz <= kMaxHz)) {
            ++r.skipped;
            continue;
        }
        const double bw = b["bandwidth"].num(0);
        m.bandwidth = bw > 0 && bw <= kMaxBandwidthHz ? bw : 0;
        const double mode = b["mode"].num(-1);
        if (!(mode >= 0 && mode < kSdrppModeCount && mode == std::floor(mode)) ||
            !fromSdrppMode(static_cast<int>(mode), m.mode))
            m.mode = dsp::Mode::AM;
        m.list = cleanLead(list).empty() ? std::string(kDefaultList) : cleanLead(list);
        store.addMemory(m);
        bool stored = false;  // (the Store refuses past its caps)
        for (std::size_t k = 0; k < store.memories.size() && !stored; ++k)
            stored = store.memories[k].name == m.name && store.memories[k].list == m.list;
        if (stored) ++r.added;
        else ++r.skipped;
    }
}

}  // namespace

int sdrppMode(dsp::Mode m) {
    if (m == dsp::Mode::SAM) return 2;  // (SDR++ has no synchronous AM: AM)
    for (int i = 0; i < kSdrppModeCount; ++i)
        if (kSdrppModes[i] == m) return i;
    return 2;
}

bool fromSdrppMode(int n, dsp::Mode& m) {
    if (n < 0 || n >= kSdrppModeCount) return false;
    m = kSdrppModes[n];
    return true;
}

bool importBookmarks(const std::string& text, const std::string& intoList, Store& store, ImportResult& result,
                     std::string& error) {
    result.added = result.skipped = result.lists = 0;
    Json doc;
    if (!Json::parse(text, doc, error)) {
        error = "not a JSON file (" + error + ")";
        return false;
    }
    if (doc["bookmarks"].isObject()) {  // one list (SDR++'s Export)
        takeBookmarks(doc["bookmarks"], intoList, store, result);
        result.lists = 1;
        return true;
    }
    const Json& lists = doc["lists"];
    if (!lists.isObject()) {
        error = "no \"bookmarks\" or \"lists\" in it: not an SDR++ bookmark file";
        return false;
    }
    for (std::size_t i = 0; i < lists.size(); ++i) {
        const std::string name = cleanLead(lists.keyAt(i));
        if (name.empty() || (!store.findList(name) && store.lists.size() >= kMaxLists)) continue;
        store.ensureList(name);
        if (MemoryList* l = store.findList(name)) l->shown = lists[i]["showOnWaterfall"].flag(true);
        takeBookmarks(lists[i]["bookmarks"], name, store, result);
        ++result.lists;
    }
    return true;
}

std::string exportBookmarks(const Store& store, const std::string& list) {
    Json bookmarks = Json::object();
    const std::vector<std::size_t> in = store.memoriesIn(list);
    for (std::size_t i = 0; i < in.size(); ++i) {
        const Memory& m = store.memories[in[i]];
        Json b = Json::object();
        b.set("bandwidth", Json::number(m.bandwidth > 0 ? m.bandwidth : dsp::defaultBandwidth(m.mode)));
        b.set("frequency", Json::number(m.hz));
        b.set("mode", Json::number(sdrppMode(m.mode)));
        bookmarks.set(m.name, b);
    }
    Json doc = Json::object();
    doc.set("bookmarks", bookmarks);
    return doc.dump() + "\n";
}

std::string sdrppBookmarksPath() {
    const char* home = std::getenv("HOME");
    const std::string h = home && home[0] == '/' ? home : "";
#ifdef __APPLE__
    return h + "/Library/Application Support/sdrpp/frequency_manager_config.json";
#else
    return h + "/.config/sdrpp/frequency_manager_config.json";
#endif
}

}  // namespace app
