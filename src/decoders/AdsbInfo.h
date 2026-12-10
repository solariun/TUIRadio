// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/AdsbInfo.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  What can be said about an aircraft from its ADS-B data alone, offline,
//  for a dashboard: the airline behind a callsign (its ICAO three-letter
//  designator), whether it looks military, its flight phase (on the
//  ground, climbing, descending, level), what a squawk means, and when it
//  passes closest to the receiver.  No routes or schedules: those need an
//  on-line database.
//
//  Contributing
//  ------------
//  The airline and military tables are small and hand-made: add entries in
//  alphabetical order.  Pure functions, no state.
// ============================================================================
#ifndef TUIRADIO_DECODERS_ADSBINFO_H
#define TUIRADIO_DECODERS_ADSBINFO_H

#include <cstdint>
#include <string>

#include "Adsb.h"

namespace dec {

// The airline whose ICAO designator starts a callsign ("BAW15" -> "British
// Airways"): three letters then a digit; "" when unknown.
const char* adsbAirline(const std::string& callsign);
// The designator itself ("BAW"), or "" when the callsign is not one.
std::string adsbDesignator(const std::string& callsign);

// Military by its callsign prefix (RCH, RRR, GAF ...) or the US military's
// address block (ADF7C8-AFFFFF).
bool adsbMilitary(std::uint32_t icao, const std::string& callsign);

enum class AdsbPhase { Unknown, Ground, Climbing, Descending, Level };
// From the ground flag and the vertical rate (beyond +-300 ft/min climbs or
// descends); Level with a known altitude and a small or unknown rate.
AdsbPhase adsbPhase(const AdsbAircraft& a);
const char* adsbPhaseName(AdsbPhase p);  // "on the ground", "climbing", ...

// A squawk as AdsbAircraft keeps it (its four octal digits read as a
// decimal number, 7700): "hijack", "radio failure", "emergency", "VFR"
// (1200 / 7000), "" others.
const char* adsbSquawkMeaning(int squawk);
// An emergency: TC 28 or squawk 7500 / 7600 / 7700.
bool adsbEmergency(const AdsbAircraft& a);
// Rotorcraft by the emitter category.
bool adsbHelicopter(const AdsbAircraft& a);

// Where an airborne aircraft passes closest to the receiver if it keeps its
// track and speed: false unless it has a position, a distance, a speed of
// at least 50 kt and is closing.  minutes: until then; closestKm: how far.
bool adsbClosestApproach(const AdsbAircraft& a, double& minutes, double& closestKm);

}  // namespace dec

#endif
