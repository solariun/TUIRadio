// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/WorldMap.cpp
//  Layer:  Application (data: the world map)
//
//  What this file does
//  -------------------
//  Reads the built-in world map (WorldMap.h): the header, the layers, each
//  line's points as zigzag varint steps of 1/1000 degree.
//
//      std::vector<app::MapLine> lines;
//      std::string error;
//      app::parseWorldMap(bytes, size, lines, error);
//
//  How it fits in
//  --------------
//  Used by the ADS-B map (Ui.cpp); tested in tests/test_files.cpp.
//
//  Contributing
//  ------------
//  Bound every count by the bytes left before allocating.
// ============================================================================
#include "WorldMap.h"

#include <cstring>

namespace app {

namespace {

struct In {
    const unsigned char* p;
    std::size_t n, i;
    bool varint(unsigned long long& v) {
        v = 0;
        for (int shift = 0; shift < 64; shift += 7) {
            if (i >= n) return false;
            const unsigned char b = p[i++];
            v |= static_cast<unsigned long long>(b & 0x7f) << shift;
            if (!(b & 0x80)) return true;
        }
        return false;
    }
    bool zigzag(long long& v) {
        unsigned long long u;
        if (!varint(u)) return false;
        v = (u & 1) ? -static_cast<long long>(u >> 1) - 1 : static_cast<long long>(u >> 1);
        return true;
    }
};

}  // namespace

bool parseWorldMap(const unsigned char* data, std::size_t size, std::vector<MapLine>& out, std::string& error) {
    out.clear();
    if (!data || size < 9 || std::memcmp(data, "TRWMAP01", 8) != 0) {
        error = "not a TUIRadio world map (TRWMAP01)";
        return false;
    }
    In in = {data, size, 9};
    const int layers = data[8];
    std::size_t total = 0;
    for (int l = 0; l < layers; ++l) {
        if (in.i >= in.n) {
            error = "the map ends inside a layer";
            return false;
        }
        const int style = in.p[in.i++];
        if (style > 2) {
            error = "unknown layer style";
            return false;
        }
        unsigned long long lines;
        if (!in.varint(lines) || lines > in.n - in.i) {  // (each line needs at least one byte)
            error = "bad line count";
            return false;
        }
        for (unsigned long long k = 0; k < lines; ++k) {
            unsigned long long points;
            if (!in.varint(points) || points > (in.n - in.i) / 2 || total + points > 4000000) {  // (two bytes a point at least)
                error = "bad point count";
                return false;
            }
            MapLine line;
            line.style = static_cast<MapLine::Style>(style);
            line.lat.reserve(static_cast<std::size_t>(points));
            line.lon.reserve(static_cast<std::size_t>(points));
            long long lon = 0, lat = 0;
            for (unsigned long long q = 0; q < points; ++q) {
                long long dlon, dlat;
                if (!in.zigzag(dlon) || !in.zigzag(dlat)) {
                    error = "the map ends inside a line";
                    return false;
                }
                lon += dlon;
                lat += dlat;
                if (lon < -180000 || lon > 180000 || lat < -90000 || lat > 90000) {
                    error = "a point outside the earth";
                    return false;
                }
                line.lon.push_back(lon / 1000.0);
                line.lat.push_back(lat / 1000.0);
            }
            total += static_cast<std::size_t>(points);
            out.push_back(line);
        }
    }
    return true;
}

bool loadWorldMap(std::vector<MapLine>& out, std::string& error) {
    if (kWorldMapFilesCount == 0 || !kWorldMapFiles[0].data) {
        error = "no map built in";
        return false;
    }
    return parseWorldMap(kWorldMapFiles[0].data, kWorldMapFiles[0].size, out, error);
}

}  // namespace app
