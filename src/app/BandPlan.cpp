// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/BandPlan.cpp
//  Layer:  Application (band plans, D37)
//
//  What this file does
//  -------------------
//  Implements BandPlan.h: reads SDR++'s band plan JSON (§8a).
// ============================================================================
#include "BandPlan.h"

#include <dirent.h>

#include <algorithm>
#include <cctype>

#include "Json.h"
#include "Store.h"

namespace app {

namespace {

const char* const kKinds[] = {"amateur", "aviation", "broadcast", "marine", "military"};
const std::size_t kMaxFileName = 128;

bool endsWith(const std::string& s, const std::string& tail) {
    return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0;
}

// Adds plan, replacing one of the same name (a later source wins).
void put(std::vector<BandPlan>& plans, const BandPlan& plan) {
    for (std::size_t i = 0; i < plans.size(); ++i)
        if (plans[i].name == plan.name) {
            plans[i] = plan;
            return;
        }
    if (plans.size() < kMaxPlans) plans.push_back(plan);
}

}  // namespace

bool parseBandPlan(const std::string& text, BandPlan& plan, std::string& error) {
    Json doc;
    if (!Json::parse(text, doc, error)) return false;
    plan = BandPlan();
    plan.name = cleanLead(doc["name"].text());
    plan.country = clean(doc["country_name"].text());
    plan.countryCode = clean(doc["country_code"].text());
    plan.author = clean(doc["author_name"].text());
    plan.authorUrl = clean(doc["author_url"].text());
    const Json& bands = doc["bands"];
    if (plan.name.empty() || !bands.isArray()) {
        error = "no \"name\" or \"bands\": not a band plan";
        return false;
    }
    for (std::size_t i = 0; i < bands.size() && plan.bands.size() < kMaxBands; ++i) {
        const Json& b = bands[i];
        PlanBand pb;
        pb.name = clean(b["name"].text());
        pb.type = clean(b["type"].text());
        pb.start = b["start"].num(-1);
        pb.end = b["end"].num(-1);
        if (!(pb.start >= 0 && pb.end > pb.start && pb.end <= kMaxPlanHz)) continue;
        plan.bands.push_back(pb);
    }
    error.clear();
    return true;
}

std::vector<BandPlan> loadBandPlans(std::vector<std::string>* problems, const std::string& dir) {
    std::vector<BandPlan> plans;
    std::string error;
    for (std::size_t i = 0; i < kBandPlanFilesCount; ++i) {
        const EmbeddedFile& f = kBandPlanFiles[i];
        BandPlan p;
        if (parseBandPlan(std::string(reinterpret_cast<const char*>(f.data), f.size), p, error)) {
            p.source = "built in";
            put(plans, p);
        } else if (problems) {
            problems->push_back(std::string(f.name) + ": " + error);
        }
    }
    const std::string folder = dir.empty() ? Store::directory() + "/bandplans" : dir;
    if (DIR* d = ::opendir(folder.c_str())) {
        std::vector<std::string> names;
        while (dirent* e = ::readdir(d)) {
            const std::string n = e->d_name;
            if (n.size() <= kMaxFileName && n[0] != '.' && endsWith(n, ".json") && n.find('/') == std::string::npos)
                names.push_back(n);
        }
        ::closedir(d);
        std::sort(names.begin(), names.end());
        if (names.size() > kMaxPlans) {  // (bounded start-up time)
            if (problems) problems->push_back(std::to_string(names.size() - kMaxPlans) + " band plan files past the first " +
                                              std::to_string(kMaxPlans) + " not read");
            names.resize(kMaxPlans);
        }
        for (std::size_t i = 0; i < names.size(); ++i) {
            const std::string path = folder + "/" + names[i];
            std::string text;
            BandPlan p;
            if (Store::readFile(path, text, error) && parseBandPlan(text, p, error)) {
                p.source = path;
                put(plans, p);
            } else if (problems) {
                problems->push_back(names[i] + ": " + error);
            }
        }
    }
    std::sort(plans.begin(), plans.end(), [](const BandPlan& a, const BandPlan& b) { return a.name < b.name; });
    return plans;
}

const BandPlan* findPlan(const std::vector<BandPlan>& plans, const std::string& name) {
    for (std::size_t i = 0; i < plans.size(); ++i)
        if (plans[i].name == name) return &plans[i];
    return 0;
}

std::string bandKind(const std::string& type) {
    std::string t;
    for (std::size_t i = 0; i < type.size() && std::isalpha(static_cast<unsigned char>(type[i])); ++i)
        t += static_cast<char>(std::tolower(static_cast<unsigned char>(type[i])));
    for (std::size_t i = 0; i < sizeof kKinds / sizeof kKinds[0]; ++i)
        if (t == kKinds[i]) return kKinds[i];
    return std::string();
}

}  // namespace app
