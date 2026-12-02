// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/WorldMap.h
//  Layer:  Application (data: the world map)
//
//  What this file does
//  -------------------
//  The world map built into the program: Natural Earth 1:50m coastlines,
//  land borders and lakes (public domain), made once by tools/mapgen.cpp
//  into data/maps/world-50m.bin and compiled in by tools/embed.cpp
//  (kWorldMapFiles).  loadWorldMap() reads that format back as polylines
//  in degrees:
//
//      std::vector<app::MapLine> lines;
//      std::string error;
//      if (app::loadWorldMap(lines, error)) { ... }   // the built-in map
//
//  How it fits in
//  --------------
//  The ADS-B panel (Ui.cpp) gives the lines to a Graphicx MapView; nothing
//  here draws.  No download ever: the map is in the binary.
//
//  Contributing
//  ------------
//  The format is tools/mapgen.cpp's; every count read is checked against
//  the bytes left (a damaged file is refused, never read past).
// ============================================================================
#ifndef TUIRADIO_APP_WORLDMAP_H
#define TUIRADIO_APP_WORLDMAP_H

#include <cstddef>
#include <string>
#include <vector>

#include "BandPlan.h"  // EmbeddedFile

namespace app {

extern const EmbeddedFile kWorldMapFiles[];
extern const std::size_t kWorldMapFilesCount;

// One polyline of the map.
struct MapLine {
    enum Style { Coast = 0, Border = 1, Water = 2 };
    Style style;
    std::vector<double> lat, lon;  // degrees, the same length
};

// Reads a map in tools/mapgen.cpp's format.  False (and why) when the bytes
// are not one: a wrong header, a count past the end, more than 4 million
// points in all, a coordinate outside ±180 / ±90.
bool parseWorldMap(const unsigned char* data, std::size_t size, std::vector<MapLine>& out, std::string& error);
// The built-in map (the first of kWorldMapFiles).
bool loadWorldMap(std::vector<MapLine>& out, std::string& error);

}  // namespace app

#endif
