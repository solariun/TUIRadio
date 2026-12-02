// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/mapgen.cpp
//  Layer:  Tool (run by hand; its output is committed)
//
//  What this file does
//  -------------------
//  Makes the world map the program carries (data/maps/world-50m.bin) from
//  Natural Earth's public-domain vector data (naturalearthdata.com; the
//  GeoJSON copies in github.com/nvkelso/natural-earth-vector/geojson):
//
//      make bin/mapgen
//      bin/mapgen data/maps/world-50m.bin \
//          coast:ne_50m_coastline.geojson \
//          border:ne_50m_admin_0_boundary_lines_land.geojson \
//          water:ne_50m_lakes.geojson
//
//  Every line string and polygon ring of each file becomes a polyline of the
//  layer (coast, border or water).  The file written is small and simple:
//
//      "TRWMAP01"                       8 bytes, the format
//      layers                           1 byte
//      per layer: style                 1 byte (0 coast, 1 border, 2 water)
//                 lines                 varint
//                 per line: points      varint
//                           lon, lat    zigzag varints, 1/1000 degree, the
//                                       first absolute, the rest as steps
//
//  Points that fall on the previous one at that resolution (about 110 m)
//  are dropped, and lines left with fewer than two points.  Read by
//  src/app/WorldMap.cpp (loadWorldMap), which checks every count.
//
//  How it fits in
//  --------------
//  Not part of the program: the map is made once and committed (the
//  program never downloads anything); `make` builds it into the binary
//  through tools/embed.cpp.  The GeoJSON reader here is only for Natural
//  Earth's files (trusted input, read once by a developer).
//
//  Contributing
//  ------------
//  Keep the format and loadWorldMap() in step; say in data/maps/README.md
//  which Natural Earth release the committed file came from.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct Pt {
    long lon, lat;  // 1/1000 degree
};
typedef std::vector<Pt> Line;

struct Reader {
    const std::string& s;
    std::size_t i;
    explicit Reader(const std::string& text) : s(text), i(0) {}
    void space() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) ++i;
    }
};

// Parses the JSON value at r.i (an array of arrays ... of numbers) into
// lines: an array whose items are numbers is a point; an array of points
// is a line.  Returns 0 none, 1 a number, 2 a point, 3 a line, 4 deeper.
int value(Reader& r, std::vector<Line>& lines, double& num, Pt& pt, Line& line) {
    r.space();
    if (r.i >= r.s.size()) return 0;
    if (r.s[r.i] != '[') {
        char* end = 0;
        num = std::strtod(r.s.c_str() + r.i, &end);
        if (end == r.s.c_str() + r.i) return 0;
        r.i = static_cast<std::size_t>(end - r.s.c_str());
        return 1;
    }
    ++r.i;
    std::vector<double> nums;
    Line mine;
    int kind = 0;
    for (;;) {
        r.space();
        if (r.i < r.s.size() && r.s[r.i] == ']') {
            ++r.i;
            break;
        }
        double n = 0;
        Pt p = {0, 0};
        Line l;
        const int k = value(r, lines, n, p, l);
        if (k == 0) return 0;
        if (k == 1) nums.push_back(n);
        if (k == 2) mine.push_back(p);
        if (k == 3 && l.size() >= 2) lines.push_back(l);
        kind = k;
        r.space();
        if (r.i < r.s.size() && r.s[r.i] == ',') ++r.i;
    }
    if (kind == 1 && nums.size() >= 2) {
        pt.lon = std::lround(nums[0] * 1000);
        pt.lat = std::lround(nums[1] * 1000);
        return 2;
    }
    if (kind == 2) {
        line.clear();
        for (std::size_t k = 0; k < mine.size(); ++k)
            if (line.empty() || mine[k].lon != line.back().lon || mine[k].lat != line.back().lat) line.push_back(mine[k]);
        return 3;
    }
    return 4;
}

void varint(std::string& out, unsigned long long v) {
    while (v >= 0x80) {
        out += static_cast<char>((v & 0x7f) | 0x80);
        v >>= 7;
    }
    out += static_cast<char>(v);
}

void zigzag(std::string& out, long v) { varint(out, v >= 0 ? static_cast<unsigned long long>(v) << 1 : (static_cast<unsigned long long>(-(v + 1)) << 1) | 1); }

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: mapgen OUT.bin STYLE:FILE.geojson ...   (STYLE: coast, border, water)\n");
        return 2;
    }
    std::string out("TRWMAP01", 8);
    out += static_cast<char>(argc - 2);
    long totalLines = 0, totalPoints = 0;
    for (int a = 2; a < argc; ++a) {
        const std::string arg = argv[a];
        const std::size_t colon = arg.find(':');
        if (colon == std::string::npos) {
            std::fprintf(stderr, "mapgen: %s: STYLE:FILE expected\n", argv[a]);
            return 2;
        }
        const std::string style = arg.substr(0, colon), path = arg.substr(colon + 1);
        const int code = style == "coast" ? 0 : style == "border" ? 1 : style == "water" ? 2 : -1;
        if (code < 0) {
            std::fprintf(stderr, "mapgen: unknown style %s\n", style.c_str());
            return 2;
        }
        std::FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) {
            std::fprintf(stderr, "mapgen: cannot read %s\n", path.c_str());
            return 1;
        }
        std::string text;
        char buf[65536];
        std::size_t n;
        while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
        std::fclose(f);
        std::vector<Line> lines;
        std::size_t at = 0;
        while ((at = text.find("\"coordinates\"", at)) != std::string::npos) {
            at = text.find(':', at);
            if (at == std::string::npos) break;
            Reader r(text);
            r.i = at + 1;
            double num;
            Pt pt;
            Line line;
            const int k = value(r, lines, num, pt, line);
            if (k == 3 && line.size() >= 2) lines.push_back(line);
            at = r.i;
        }
        out += static_cast<char>(code);
        varint(out, lines.size());
        long points = 0;
        for (std::size_t i = 0; i < lines.size(); ++i) {
            const Line& l = lines[i];
            varint(out, l.size());
            long plon = 0, plat = 0;
            for (std::size_t k = 0; k < l.size(); ++k) {
                zigzag(out, l[k].lon - plon);
                zigzag(out, l[k].lat - plat);
                plon = l[k].lon;
                plat = l[k].lat;
            }
            points += static_cast<long>(l.size());
        }
        std::printf("%s: %s, %zu lines, %ld points\n", style.c_str(), path.c_str(), lines.size(), points);
        totalLines += static_cast<long>(lines.size());
        totalPoints += points;
    }
    std::FILE* o = std::fopen(argv[1], "wb");
    if (!o || std::fwrite(out.data(), 1, out.size(), o) != out.size() || std::fclose(o) != 0) {
        std::fprintf(stderr, "mapgen: cannot write %s\n", argv[1]);
        return 1;
    }
    std::printf("%s: %ld lines, %ld points, %zu bytes\n", argv[1], totalLines, totalPoints, out.size());
    return 0;
}
