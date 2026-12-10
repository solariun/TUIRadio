// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/AdsbInfo.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  Implements AdsbInfo.h: the airline and military designator tables (sorted,
//  searched by binary search), the flight phase, squawk meanings and the
//  closest approach to the receiver (flat-earth, fine within a few hundred
//  km).
// ============================================================================
#include "AdsbInfo.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dec {

namespace {

struct Designator {
    const char* code;
    const char* name;
};

// ICAO airline designators (alphabetical).
const Designator kAirlines[] = {
    {"AAL", "American Airlines"},   {"AAR", "Asiana Airlines"},       {"AAY", "Allegiant Air"},
    {"ABW", "AirBridgeCargo"},      {"ACA", "Air Canada"},            {"AEA", "Air Europa"},
    {"AEE", "Aegean Airlines"},     {"AFL", "Aeroflot"},              {"AFR", "Air France"},
    {"AIC", "Air India"},           {"ALK", "SriLankan Airlines"},    {"AMX", "Aeromexico"},
    {"ANA", "All Nippon Airways"},  {"ANZ", "Air New Zealand"},       {"ARG", "Aerolineas Argentinas"},
    {"ASA", "Alaska Airlines"},     {"ASH", "Mesa Airlines"},         {"AUA", "Austrian Airlines"},
    {"AVA", "Avianca"},             {"AWI", "Air Wisconsin"},         {"AZU", "Azul"},
    {"BAW", "British Airways"},     {"BCS", "European Air Transport"}, {"BCY", "CityJet"},
    {"BEL", "Brussels Airlines"},   {"BOX", "AeroLogic"},             {"BTI", "airBaltic"},
    {"CAL", "China Airlines"},      {"CCA", "Air China"},             {"CES", "China Eastern"},
    {"CFG", "Condor"},              {"CHH", "Hainan Airlines"},       {"CLH", "Lufthansa CityLine"},
    {"CLX", "Cargolux"},            {"CMP", "Copa Airlines"},         {"CPA", "Cathay Pacific"},
    {"CPZ", "Compass Airlines"},    {"CSA", "Czech Airlines"},        {"CSN", "China Southern"},
    {"CXA", "Xiamen Airlines"},     {"DAH", "Air Algerie"},           {"DAL", "Delta Air Lines"},
    {"DHK", "DHL Air"},             {"DLH", "Lufthansa"},             {"EDV", "Endeavor Air"},
    {"EIN", "Aer Lingus"},          {"EJA", "NetJets"},               {"EJU", "easyJet Europe"},
    {"ELY", "El Al"},               {"ENT", "Enter Air"},             {"ENY", "Envoy Air"},
    {"ETD", "Etihad Airways"},      {"ETH", "Ethiopian Airlines"},    {"EVA", "EVA Air"},
    {"EWG", "Eurowings"},           {"EXS", "Jet2"},                  {"EZS", "easyJet Switzerland"},
    {"EZY", "easyJet"},             {"FDB", "flydubai"},              {"FDX", "FedEx"},
    {"FFT", "Frontier Airlines"},   {"FIN", "Finnair"},               {"GFA", "Gulf Air"},
    {"GIA", "Garuda Indonesia"},    {"GJS", "GoJet"},                 {"GLO", "Gol"},
    {"GTI", "Atlas Air"},           {"HAL", "Hawaiian Airlines"},     {"IBE", "Iberia"},
    {"IBS", "Iberia Express"},      {"ICE", "Icelandair"},            {"IGO", "IndiGo"},
    {"ITY", "ITA Airways"},         {"JAL", "Japan Airlines"},        {"JBU", "JetBlue"},
    {"JES", "JetSMART"},            {"JIA", "PSA Airlines"},          {"JST", "Jetstar"},
    {"JZA", "Jazz"},                {"KAC", "Kuwait Airways"},        {"KAL", "Korean Air"},
    {"KLM", "KLM"},                 {"KQA", "Kenya Airways"},         {"LAN", "LATAM"},
    {"LOG", "Loganair"},            {"LOT", "LOT Polish Airlines"},   {"LPE", "LATAM Peru"},
    {"MAS", "Malaysia Airlines"},   {"MEA", "Middle East Airlines"},  {"MSR", "EgyptAir"},
    {"MXY", "Breeze Airways"},      {"NAX", "Norwegian"},             {"NJE", "NetJets Europe"},
    {"NKS", "Spirit Airlines"},     {"NOZ", "Norwegian"},             {"OMA", "Oman Air"},
    {"PAL", "Philippine Airlines"}, {"PDT", "Piedmont Airlines"},     {"PGT", "Pegasus"},
    {"PIA", "Pakistan International"}, {"POE", "Porter Airlines"},    {"PTB", "Passaredo"},
    {"QFA", "Qantas"},              {"QTR", "Qatar Airways"},         {"QXE", "Horizon Air"},
    {"RAM", "Royal Air Maroc"},     {"RJA", "Royal Jordanian"},       {"ROT", "TAROM"},
    {"ROU", "Air Canada Rouge"},    {"RPA", "Republic Airways"},      {"RUK", "Ryanair UK"},
    {"RYR", "Ryanair"},             {"SAA", "South African Airways"}, {"SAS", "SAS"},
    {"SBI", "S7 Airlines"},         {"SCX", "Sun Country"},           {"SIA", "Singapore Airlines"},
    {"SKU", "Sky Airline"},         {"SKW", "SkyWest"},               {"SVA", "Saudia"},
    {"SWA", "Southwest Airlines"},  {"SWR", "Swiss"},                 {"SXS", "SunExpress"},
    {"TAM", "LATAM Brasil"},        {"TAP", "TAP Air Portugal"},      {"TAR", "Tunisair"},
    {"TFL", "TUI fly Netherlands"}, {"THA", "Thai Airways"},          {"THY", "Turkish Airlines"},
    {"TOM", "TUI Airways"},         {"TRA", "Transavia"},             {"TSC", "Air Transat"},
    {"TUI", "TUI fly"},             {"TVF", "Transavia France"},      {"UAE", "Emirates"},
    {"UAL", "United Airlines"},     {"UPS", "UPS Airlines"},          {"VIR", "Virgin Atlantic"},
    {"VIV", "VivaAerobus"},         {"VJT", "VistaJet"},              {"VLG", "Vueling"},
    {"VNA", "Vietnam Airlines"},    {"VOI", "Volaris"},               {"VOZ", "Virgin Australia"},
    {"WJA", "WestJet"},             {"WUK", "Wizz Air UK"},           {"WZZ", "Wizz Air"},
};

// Military callsign prefixes (alphabetical).
const char* const kMilitary[] = {
    "ASY",  // Royal Australian Air Force
    "BAF",  // Belgian Air Component
    "CFC",  // Canadian Forces
    "CNV",  // US Navy
    "CTM",  // French Air and Space Force (COTAM)
    "FAF",  // French Air and Space Force
    "GAF",  // German Air Force
    "HAF",  // Hellenic Air Force
    "IAM",  // Italian Air Force
    "NAF",  // Royal Netherlands Air Force
    "PAT",  // US Army
    "PLF",  // Polish Air Force
    "RCH",  // US Air Mobility Command ("Reach")
    "RRR",  // Royal Air Force
    "SUI",  // Swiss Air Force
};

bool upperAlpha(char c) { return c >= 'A' && c <= 'Z'; }

}  // namespace

std::string adsbDesignator(const std::string& callsign) {
    if (callsign.size() < 4 || !upperAlpha(callsign[0]) || !upperAlpha(callsign[1]) || !upperAlpha(callsign[2]))
        return std::string();
    const char c = callsign[3];
    if (!(c >= '0' && c <= '9')) return std::string();
    return callsign.substr(0, 3);
}

const char* adsbAirline(const std::string& callsign) {
    const std::string d = adsbDesignator(callsign);
    if (d.empty()) return "";
    const std::size_t n = sizeof kAirlines / sizeof kAirlines[0];
    const Designator* end = kAirlines + n;
    const Designator* it =
        std::lower_bound(kAirlines, end, d, [](const Designator& a, const std::string& k) { return k.compare(a.code) > 0; });
    return it != end && d == it->code ? it->name : "";
}

bool adsbMilitary(std::uint32_t icao, const std::string& callsign) {
    if (icao >= 0xADF7C8u && icao <= 0xAFFFFFu) return true;  // US military
    if (callsign.size() < 4) return false;
    const std::string p = callsign.substr(0, 3);
    for (std::size_t i = 0; i < sizeof kMilitary / sizeof kMilitary[0]; ++i)
        if (p == kMilitary[i]) return true;
    return false;
}

AdsbPhase adsbPhase(const AdsbAircraft& a) {
    if (a.onGround) return AdsbPhase::Ground;
    if (adsbHas(a.verticalRateFpm)) {
        if (a.verticalRateFpm > 300) return AdsbPhase::Climbing;
        if (a.verticalRateFpm < -300) return AdsbPhase::Descending;
        return AdsbPhase::Level;
    }
    return adsbHas(a.altitudeFt) ? AdsbPhase::Level : AdsbPhase::Unknown;
}

const char* adsbPhaseName(AdsbPhase p) {
    switch (p) {
        case AdsbPhase::Ground: return "on the ground";
        case AdsbPhase::Climbing: return "climbing";
        case AdsbPhase::Descending: return "descending";
        case AdsbPhase::Level: return "level";
        default: return "";
    }
}

const char* adsbSquawkMeaning(int squawk) {
    switch (squawk) {
        case 7500: return "hijack";
        case 7600: return "radio failure";
        case 7700: return "emergency";
        case 1200:
        case 7000: return "VFR";
        default: return "";
    }
}

bool adsbEmergency(const AdsbAircraft& a) {
    return a.emergency > 0 || a.squawk == 7500 || a.squawk == 7600 || a.squawk == 7700;
}

bool adsbHelicopter(const AdsbAircraft& a) { return a.category == 0xA7; }

bool adsbClosestApproach(const AdsbAircraft& a, double& minutes, double& closestKm) {
    if (a.onGround || !adsbHas(a.lat) || !adsbHas(a.distanceKm) || !adsbHas(a.bearingDeg) ||
        !adsbHas(a.groundSpeedKt) || !adsbHas(a.trackDeg) || a.groundSpeedKt < 50)
        return false;
    // The angle between where it flies and the way home (bearing + 180).
    const double r = 3.14159265358979323846 / 180;
    const double off = (a.trackDeg - (a.bearingDeg + 180)) * r;
    const double along = a.distanceKm * std::cos(off);  // km still to fly to the closest point
    if (along <= 0) return false;                      // going away
    closestKm = std::fabs(a.distanceKm * std::sin(off));
    minutes = along / (a.groundSpeedKt * 1.852) * 60;
    return true;
}

}  // namespace dec
