// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/app/SkyGlobe.cpp
//  Layer:  Application (the globe with the satellites around it)
//
//  How it works
//  ------------
//  1. setMapLines() turns the coast lines into a land mask once: every
//     meridian starts as sea at the north pole and changes at each coast it
//     crosses; smaller copies of the mask serve the far view.
//  2. update() looks at the earth through a pin-hole camera kViewDistance
//     earth radii away.  Each dot of the picture (2 x 4 a cell, which the
//     ImageView turns into quadrant blocks) is one ray: the place it meets
//     gives land or sea, the graticule, day or night.
//  3. Orbits, beams, rings and satellites are added as light on top, unless
//     the earth is in front of them.
//  Following a MapView: its rings, trails and markers on the ground in the
//     place of 3, and near the ground the coast lines themselves, as the
//     mask's dots (20 km) are then larger than the picture's.
//  4. Names are Labels; the padding of each one's Layout node is its place.
//
//  After esp32-space-observatory's sky3d.js (Copyright (C) 2026 Keven Crick,
//  GPL-3.0-only); see SkyGlobe.h for what follows it.
// ============================================================================
#include "SkyGlobe.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace app {

using gfx::Rgb;
using gfx::hex;
using gfx::rgb;
namespace ui = gfx::ui;

namespace {

const double kPi = 3.14159265358979323846, kRad = kPi / 180;
const double kEarthTurn = 7.292115e-5;     // rad/s
const double kViewDistance = 7;            // earth radii
const double kGlobeShare = 0.37;           // the earth's radius in the shorter side, at zoom 1
const int kAcross = 2, kDown = 4;          // dots per cell
const long kMostDots = 240000;             // larger pictures get half the dots each way
const int kMostCells = 1000;               // a side
const int kMapWidth = 2048, kMapHeight = 1024, kMapLevels = 5;
const double kBorderZoom = 2;              // land borders from this zoom on
const double kGridDegrees = 15, kGridPole = 76;
const double kHoldSeconds = 8;             // the turning waits after a drag
const double kMostLat = 85;
const double kWheel = 1.15, kGroundWheel = 1.25;
const double kMostAhead = 10;              // seconds a satellite moves on by itself
const std::size_t kMostHeard = 32;
const int kStars = 1100;
const double kStarView = 0.75;             // the stars' focal length in picture widths
const int kNameColumns = 20;
const double kClickCells = 2;
const double kLinesZoom = 4;               // following a map: its lines from this zoom on
const int kMarkerColumns = 40;             // a marker's name, or its details
const int kMostRings = 8;
const double kArrowDots = 6;               // a marker's line ahead, along its heading
const double kArrowStep = 1e-3;            // radians ahead that give the heading on the picture

const Rgb kSpace = {3, 4, 10};
const Rgb kWhite = {255, 255, 255};
const Rgb kObserverColor = {255, 236, 170};

struct Color {
    float r, g, b;
};
Color mix(const Color& a, const Color& b, float f) {
    const Color c = {a.r + (b.r - a.r) * f, a.g + (b.g - a.g) * f, a.b + (b.b - a.b) * f};
    return c;
}
void add(Color& c, const Color& l, float f) {
    c.r += l.r * f;
    c.g += l.g * f;
    c.b += l.b * f;
}
unsigned char level(float v) { return static_cast<unsigned char>(v <= 0 ? 0 : v >= 255 ? 255 : v); }
float smooth(float a, float b, float x) {
    const float f = std::max(0.f, std::min(1.f, (x - a) / (b - a)));
    return f * f * (3 - 2 * f);
}

double dotOf(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 times(const Vec3& a, double k) { return Vec3(a.x * k, a.y * k, a.z * k); }
Vec3 plus(const Vec3& a, const Vec3& b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec3 place(double latDeg, double lonDeg) {
    const double la = latDeg * kRad, lo = lonDeg * kRad;
    return Vec3(std::cos(la) * std::cos(lo), std::cos(la) * std::sin(lo), std::sin(la));
}

// Height -> the radius drawn: low, middle and geostationary orbits on one screen.
double drawnRadius(double heightKm) {
    static const double kScale[][2] = {{0, 1}, {350, 1.10}, {600, 1.16}, {1500, 1.28}, {20000, 1.68}, {36000, 1.95}, {60000, 2.2}};
    const int n = sizeof kScale / sizeof kScale[0];
    if (!(heightKm > 0)) return 1;
    for (int i = 1; i < n; ++i)
        if (heightKm < kScale[i][0]) return kScale[i - 1][1] + (kScale[i][1] - kScale[i - 1][1]) * (heightKm - kScale[i - 1][0]) / (kScale[i][0] - kScale[i - 1][0]);
    return kScale[n - 1][1];
}
Vec3 drawnPlace(const Vec3& km) {
    const double r = std::sqrt(dotOf(km, km));
    return r > 0 ? times(km, drawnRadius(r - kEarthRadiusKm) / r) : Vec3();
}

// A fixed pseudo-random sequence for the stars.
double hashed(unsigned n) {
    n = (n ^ 61u) ^ (n >> 16);
    n *= 9u;
    n ^= n >> 4;
    n *= 0x27d4eb2du;
    n ^= n >> 15;
    return n / 4294967296.0;
}

}  // namespace

const double SkyGlobe::kHeardSeconds = 4;

Rgb constellationColor(Constellation c) {
    switch (c) {
        case Constellation::Starlink: return hex(0x5b9dff);
        case Constellation::StarlinkDirect: return hex(0x34d399);
        case Constellation::SiriusXm: return hex(0xf59e0b);
        case Constellation::Gps: return hex(0x45c8dc);
        case Constellation::Glonass: return hex(0xff6f59);
        case Constellation::Galileo: return hex(0xa78bfa);
        case Constellation::Beidou: return hex(0xf472b6);
        case Constellation::Weather: return hex(0xd9f266);
        case Constellation::Station: return hex(0xf2f2f0);
        case Constellation::Amateur: return hex(0xffd94a);
        case Constellation::Iridium: return hex(0xc8a27a);
        case Constellation::Other: break;
    }
    return hex(0xa8b0b8);
}

SkyGlobe::SkyGlobe()
    : layout_(ui::overlay()), across_(kAcross), down_(kDown), haveObserver_(false), lat_(18), lon_(0), spin_(3), zoom_(1), now_(0),
      spinFrom_(0), started_(false), pressed_(false), moved_(false), pressX_(0), pressY_(0), selected_(0) {
    labelsUsed_ = 0;
    ground_ = 0;
    plainColor_ = kWhite;
    alertColor_ = hex(0xff5a4f);
    camera_.scale = camera_.cx = camera_.cy = 0;
    view.keepAspect = false;
    view.mode = gfx::ui::PixelMode::Quadrants;
    layout_.add(view);
    for (int i = 0; i < kGlobeLabels; ++i) {
        labels[i].visible = false;
        labelIds_[i] = 0;
        labelMarkers_[i] = -1;
        ui::Layout line = ui::row();
        line.add(labels[i], ui::fit()).add(ui::spacer(), ui::flex());
        ui::Layout page = ui::column();
        page.add(line, ui::fixed(1)).add(ui::spacer(), ui::flex());
        places_.push_back(page);
        layout_.add(page);
    }
}

// ---------------------------------------------------------------- the map --

void SkyGlobe::setMapLines(const std::vector<ui::MapView::Line>& lines) {
    map_.clear();
    groundLines_.clear();
    if (lines.empty()) return;
    for (std::size_t l = 0; ground_ && l < lines.size(); ++l) {
        Ground g;
        g.border = lines[l].style == ui::MapView::LineStyle::Border;
        g.reach = 0;
        Vec3 sum;
        for (std::size_t i = 0; i < lines[l].points.size(); ++i) {
            if (!std::isfinite(lines[l].points[i].lat) || !std::isfinite(lines[l].points[i].lon)) continue;
            g.points.push_back(place(lines[l].points[i].lat, lines[l].points[i].lon));
            sum = plus(sum, g.points.back());
        }
        const double length = std::sqrt(dotOf(sum, sum));
        if (g.points.size() < 2) continue;
        g.middle = length > 0 ? times(sum, 1 / length) : g.points[0];
        for (std::size_t i = 0; i < g.points.size(); ++i) g.reach = std::max(g.reach, std::acos(std::max(-1.0, std::min(1.0, dotOf(g.middle, g.points[i])))));
        groundLines_.push_back(g);
    }
    MapLevel top;
    top.width = kMapWidth;
    top.height = kMapHeight;
    const std::size_t size = static_cast<std::size_t>(kMapWidth) * kMapHeight;
    top.border.assign(size, 0);
    // How often each meridian (a column's middle) crosses a coast, by row.
    std::vector<unsigned char> crossings(size, 0);
    for (std::size_t l = 0; l < lines.size(); ++l) {
        const std::vector<ui::MapView::Point>& p = lines[l].points;
        const bool border = lines[l].style == ui::MapView::LineStyle::Border;
        if (lines[l].style == ui::MapView::LineStyle::Route) continue;
        for (std::size_t i = 1; i < p.size(); ++i) {
            double x0 = (p[i - 1].lon + 180) / 360 * kMapWidth - 0.5, x1 = (p[i].lon + 180) / 360 * kMapWidth - 0.5;
            double y0 = (90 - p[i - 1].lat) / 180 * kMapHeight, y1 = (90 - p[i].lat) / 180 * kMapHeight;
            if (!(std::fabs(x1 - x0) < kMapWidth / 2) || !std::isfinite(y0 + y1)) continue;  // (over the date line)
            if (border) {
                const int steps = 1 + static_cast<int>(std::max(std::fabs(x1 - x0), std::fabs(y1 - y0)));
                for (int k = 0; k <= steps; ++k) {
                    const int x = static_cast<int>(x0 + 0.5 + (x1 - x0) * k / steps), y = static_cast<int>(y0 + (y1 - y0) * k / steps);
                    if (x >= 0 && y >= 0 && x < kMapWidth && y < kMapHeight) top.border[static_cast<std::size_t>(y) * kMapWidth + x] = 255;
                }
                continue;
            }
            if (x0 > x1) {
                std::swap(x0, x1);
                std::swap(y0, y1);
            }
            for (int x = std::max(0, static_cast<int>(std::ceil(x0))); x < x1 && x < kMapWidth; ++x) {
                const double y = y0 + (y1 - y0) * (x - x0) / (x1 - x0);
                const int row = static_cast<int>(std::ceil(y - 0.5));  // the first row whose middle is south of it
                if (row < kMapHeight) ++crossings[static_cast<std::size_t>(std::max(0, row)) * kMapWidth + x];
            }
        }
    }
    top.land.assign(size, 0);
    for (int x = 0; x < kMapWidth; ++x) {
        bool land = false;
        for (int y = 0; y < kMapHeight; ++y) {
            const std::size_t at = static_cast<std::size_t>(y) * kMapWidth + x;
            if (crossings[at] & 1) land = !land;
            top.land[at] = land ? 255 : 0;
        }
    }
    map_.push_back(top);
    for (int l = 1; l < kMapLevels; ++l) {
        const MapLevel& from = map_.back();
        MapLevel to;
        to.width = from.width / 2;
        to.height = from.height / 2;
        to.land.resize(static_cast<std::size_t>(to.width) * to.height);
        to.border.resize(to.land.size());
        for (int y = 0; y < to.height; ++y)
            for (int x = 0; x < to.width; ++x) {
                const std::size_t a = static_cast<std::size_t>(2 * y) * from.width + 2 * x, b = a + from.width, at = static_cast<std::size_t>(y) * to.width + x;
                to.land[at] = static_cast<unsigned char>((from.land[a] + from.land[a + 1] + from.land[b] + from.land[b + 1] + 2) / 4);
                to.border[at] = static_cast<unsigned char>((from.border[a] + from.border[a + 1] + from.border[b] + from.border[b + 1] + 2) / 4);
            }
        map_.push_back(to);
    }
}

// --------------------------------------------------------------- settings --

void SkyGlobe::setObserver(double latDeg, double lonDeg, const std::string& label) {
    haveObserver_ = true;
    observer_ = place(latDeg, lonDeg);
    observerLabel_ = label;
}

void SkyGlobe::setSatellites(const std::vector<GlobeSatellite>& satellites) {
    satellites_ = satellites;
    if (satellites_.size() > kMaxSatellites) satellites_.resize(kMaxSatellites);
    spots_.clear();  // (they point into the old list until the next update)
}

void SkyGlobe::heard(int id, double time) {
    for (std::size_t i = 0; i < heard_.size(); ++i)
        if (heard_[i].id == id) heard_.erase(heard_.begin() + static_cast<std::ptrdiff_t>(i--));
    const Heard h = {id, time};
    heard_.push_back(h);
    if (heard_.size() > kMostHeard) heard_.erase(heard_.begin());
}

double SkyGlobe::centerLon(double t) const {
    // (the camera goes west, so the earth turns east as it does)
    const double lon = lon_ - (started_ ? spin_ * std::max(0.0, t - spinFrom_) : 0);
    return lon - 360 * std::floor((lon + 180) / 360);
}
void SkyGlobe::setCenter(double latDeg, double lonDeg) {
    lat_ = std::max(-kMostLat, std::min(kMostLat, latDeg));
    lon_ = lonDeg;
    spinFrom_ = now_;
}
void SkyGlobe::setSpin(double degreesPerSecond) {
    lon_ = centerLon(now_);
    spinFrom_ = std::max(now_, spinFrom_);
    spin_ = degreesPerSecond;
}
void SkyGlobe::setZoom(double factor) {
    if (std::isfinite(factor)) zoom_ = std::max(kGlobeMinZoom, std::min(ground_ ? kGroundMaxZoom : kGlobeMaxZoom, factor));
}
// The ground is nearer than the earth's middle, so it is drawn larger.
static double spanAtZoom1() { return kEarthRadiusKm * (kViewDistance - 1) / kViewDistance / kGlobeShare; }
void SkyGlobe::setSpanKm(double km) {
    if (km > 0) setZoom(spanAtZoom1() / km);
}
double SkyGlobe::spanKm() const { return spanAtZoom1() / zoom_; }
void SkyGlobe::hold() {
    lon_ = centerLon(now_);
    spinFrom_ = now_ + kHoldSeconds;
}
void SkyGlobe::setMarkerColors(Rgb plain, Rgb alert) {
    plainColor_ = plain;
    alertColor_ = alert;
}

// ---------------------------------------------------------------- drawing --

void SkyGlobe::blend(int x, int y, Rgb c, double amount) {
    gfx::Image& im = view.image;
    if (x < 0 || y < 0 || x >= im.width() || y >= im.height() || amount <= 0) return;
    Rgb& p = im.row(y)[x];
    const float a = static_cast<float>(std::min(1.0, amount));
    p.r = static_cast<std::uint8_t>(p.r + (c.r - p.r) * a);
    p.g = static_cast<std::uint8_t>(p.g + (c.g - p.g) * a);
    p.b = static_cast<std::uint8_t>(p.b + (c.b - p.b) * a);
}

void SkyGlobe::dot(double x, double y, double radius, Rgb c, double amount) {
    for (int j = static_cast<int>(std::floor(y - radius)); j <= static_cast<int>(std::ceil(y + radius)); ++j)
        for (int i = static_cast<int>(std::floor(x - radius)); i <= static_cast<int>(std::ceil(x + radius)); ++i)
            blend(i, j, c, amount * std::min(1.0, radius + 0.5 - std::sqrt((i - x) * (i - x) + (j - y) * (j - y))));
}

// A point of light spread over the four dots around it.
void SkyGlobe::soft(double x, double y, Rgb c, double amount) {
    const int i = static_cast<int>(std::floor(x)), j = static_cast<int>(std::floor(y));
    const double fx = x - i, fy = y - j;
    blend(i, j, c, amount * (1 - fx) * (1 - fy));
    blend(i + 1, j, c, amount * fx * (1 - fy));
    blend(i, j + 1, c, amount * (1 - fx) * fy);
    blend(i + 1, j + 1, c, amount * fx * fy);
}

// Earth radii -> dots.  False when the earth hides it.
bool SkyGlobe::project(const Vec3& p, double& x, double& y, double& depth) const {
    const double X = dotOf(p, camera_.right), Y = dotOf(p, camera_.up), Z = dotOf(p, camera_.toward), D = kViewDistance;
    const double k = D / (D - Z);
    x = camera_.cx + X * k * camera_.scale;
    y = camera_.cy - Y * k * camera_.scale;
    depth = Z;
    // The way from the point to the camera, nearest the earth's middle.
    const double dz = D - Z, length2 = X * X + Y * Y + dz * dz, along = -(Z * dz - X * X - Y * Y) / length2;
    if (along <= 0) return true;
    const double nx = X * (1 - along), ny = Y * (1 - along), nz = Z + dz * along, kLimb = 0.998;
    return nx * nx + ny * ny + nz * nz >= kLimb;
}

void SkyGlobe::segment(const Vec3& a, const Vec3& b, Rgb c, double amount) {
    double x0, y0, x1, y1, z;
    const bool s0 = project(a, x0, y0, z), s1 = project(b, x1, y1, z);
    if (!s0 && !s1) return;
    const double w = view.image.width(), h = view.image.height();
    if (std::max(x0, x1) < 0 || std::max(y0, y1) < 0 || std::min(x0, x1) > w || std::min(y0, y1) > h) return;
    const int kMostSteps = 4000;
    const int steps = std::min(kMostSteps, 1 + static_cast<int>(std::max(std::fabs(x1 - x0), std::fabs(y1 - y0))));
    const bool part = s0 != s1;
    for (int i = 0; i < steps; ++i) {
        const double f = static_cast<double>(i) / steps;
        double x = x0 + (x1 - x0) * f, y = y0 + (y1 - y0) * f;
        if (part && !project(plus(times(a, 1 - f), times(b, f)), x, y, z)) continue;
        soft(x, y, c, amount);
    }
}

void SkyGlobe::ring(double x, double y, double radius, Rgb c, double amount) {
    const int steps = std::max(8, static_cast<int>(2 * kPi * radius));
    for (int i = 0; i < steps; ++i) soft(x + radius * std::cos(2 * kPi * i / steps), y + radius * std::sin(2 * kPi * i / steps), c, amount);
}

void SkyGlobe::drawStars(double t) {
    // Fixed in space: they pass behind as the view turns.
    const double g = siderealAngle(t), c = std::cos(g), s = std::sin(g), focal = kStarView * view.image.width();
    for (int i = 0; i < kStars; ++i) {
        const unsigned n = static_cast<unsigned>(i) * 4;
        const double z = 2 * hashed(n) - 1, r = std::sqrt(1 - z * z), a = 2 * kPi * hashed(n + 1);
        const Vec3 sky(r * std::cos(a), r * std::sin(a), z), d(c * sky.x + s * sky.y, c * sky.y - s * sky.x, sky.z);
        const double away = -dotOf(d, camera_.toward);
        if (away < 0.2) continue;
        const double x = camera_.cx + dotOf(d, camera_.right) / away * focal, y = camera_.cy - dotOf(d, camera_.up) / away * focal;
        if (x < 0 || y < 0 || x >= view.image.width() || y >= view.image.height()) continue;
        const double m = hashed(n + 2), hue = hashed(n + 3), bright = 0.16 + 0.8 * m * m * m * m;
        const Rgb tint = hue < 0.3 ? hex(0xffd9b0) : hue < 0.7 ? hex(0xe8eeff) : hex(0xb4ccff);
        dot(x, y, m > 0.93 ? 1.2 : 0.8, tint, bright * (0.9 + 0.1 * std::sin(t * (1 + 2 * hue) + 90 * m)));
    }
}

void SkyGlobe::drawEarth(double t) {
    static const Color kSeaDay = {16, 52, 104}, kSeaNight = {6, 14, 34}, kLandDay = {70, 134, 92}, kLandNight = {30, 52, 66};
    static const Color kCoastDay = {150, 226, 200}, kCoastNight = {62, 124, 146}, kGrid = {70, 120, 160}, kBorders = {190, 200, 150};
    static const Color kAir = {70, 150, 255}, kDusk = {150, 70, 30}, kGlint = {130, 170, 200};
    gfx::Image& im = view.image;
    const int w = im.width(), h = im.height();
    const Vec3 sunEarth = sunDirection(t);
    const float sx = static_cast<float>(dotOf(sunEarth, camera_.right)), sy = static_cast<float>(dotOf(sunEarth, camera_.up)),
                sz = static_cast<float>(dotOf(sunEarth, camera_.toward));
    // Half way between the sun and the eye: where the sea shines.
    const float hl = 1 / std::sqrt(std::max(1e-6f, 2 + 2 * sz)), hx = sx * hl, hy = sy * hl, hz = (sz + 1) * hl;
    const float D = static_cast<float>(kViewDistance), D2 = D * D, scale = static_cast<float>(camera_.scale);
    const float cx = static_cast<float>(camera_.cx), cy = static_cast<float>(camera_.cy);
    const float limb = scale * D / std::sqrt(D2 - 1), air = std::max(3.f, limb * 0.09f);
    // The copy of the map whose dots are about as large as the picture's.
    const MapLevel* map = 0;
    float texelsPerRadian = 0;
    if (!map_.empty()) {
        std::size_t l = 0;
        while (l + 1 < map_.size() && map_[l].width / (2 * kPi) > camera_.scale * 1.2) ++l;
        map = &map_[l];
        texelsPerRadian = static_cast<float>(map->width / (2 * kPi));
    }
    const bool lines = ground_ && zoom_ >= kLinesZoom;  // (drawGroundLines draws them sharper)
    const bool borders = zoom_ >= kBorderZoom && !lines;
    const float shore = lines ? 0.2f : 0.75f;
    const float perDegree = static_cast<float>(180 / kPi), dotDegrees = perDegree / scale;
    const float rx = static_cast<float>(camera_.right.x), ry = static_cast<float>(camera_.right.y);  // (right has no z)
    const float ux = static_cast<float>(camera_.up.x), uy = static_cast<float>(camera_.up.y), uz = static_cast<float>(camera_.up.z);
    const float tx = static_cast<float>(camera_.toward.x), ty = static_cast<float>(camera_.toward.y), tz = static_cast<float>(camera_.toward.z);
    const float grid = static_cast<float>(kGridDegrees), pole = static_cast<float>(kGridPole);

    const int y0 = std::max(0, static_cast<int>(cy - limb - 3 * air)), y1 = std::min(h - 1, static_cast<int>(cy + limb + 3 * air) + 1);
    const int x0 = std::max(0, static_cast<int>(cx - limb - 3 * air)), x1 = std::min(w - 1, static_cast<int>(cx + limb + 3 * air) + 1);
    for (int y = y0; y <= y1; ++y) {
        Rgb* row = im.row(y);
        const float v = (cy - y) / scale;
        for (int x = x0; x <= x1; ++x) {
            const float u = (x - cx) / scale, a = u * u + v * v + D2, disc = D2 * D2 - a * (D2 - 1);
            if (disc < 0) {  // past the limb: the air's glow over the stars
                const float r = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)), out = (r - limb) / air;
                if (out > 3) continue;
                const float lit = smooth(-0.5f, 0.6f, (sx * (x - cx) - sy * (y - cy)) / r), glow = std::exp(-out * 2.4f) * (0.10f + 0.62f * lit);
                Color c = {static_cast<float>(row[x].r), static_cast<float>(row[x].g), static_cast<float>(row[x].b)};
                add(c, kAir, glow);
                row[x] = rgb(level(c.r), level(c.g), level(c.b));
                continue;
            }
            const float s = (D2 - std::sqrt(disc)) / a, nx = u * s, ny = v * s, nz = D * (1 - s);
            const float ex = nx * rx + ny * ux + nz * tx, ey = nx * ry + ny * uy + nz * ty, ez = ny * uz + nz * tz;
            const float lat = std::asin(std::max(-1.f, std::min(1.f, ez))), lon = std::atan2(ey, ex);
            float land = 0, border = 0;
            if (map) {
                const float mx = (lon + static_cast<float>(kPi)) * texelsPerRadian - 0.5f, my = (static_cast<float>(kPi / 2) - lat) * texelsPerRadian - 0.5f;
                const int ix = static_cast<int>(std::floor(mx)), iy = static_cast<int>(std::floor(my)), W = map->width, H = map->height;
                const float fx = mx - ix, fy = my - iy;
                const int ax = (ix + W) % W, bx = (ix + 1) % W, ay = std::max(0, std::min(H - 1, iy)), by = std::max(0, std::min(H - 1, iy + 1));
                const unsigned char *p = &map->land[static_cast<std::size_t>(ay) * W], *q = &map->land[static_cast<std::size_t>(by) * W];
                land = ((p[ax] * (1 - fx) + p[bx] * fx) * (1 - fy) + (q[ax] * (1 - fx) + q[bx] * fx) * fy) / 255;
                if (borders) border = map->border[static_cast<std::size_t>(ay) * W + ax] / 255.f;
            }
            const float sun = nx * sx + ny * sy + nz * sz, day = smooth(-0.12f, 0.22f, sun), light = day * (0.62f + 0.38f * std::max(0.f, sun));
            Color c = mix(mix(kSeaNight, kSeaDay, light), mix(kLandNight, kLandDay, light), land);
            const float coast = 4 * land * (1 - land);
            c = mix(c, mix(kCoastNight, kCoastDay, light), coast * shore);
            if (border > 0) add(c, kBorders, border * (0.08f + 0.22f * day));
            // the graticule, one dot wide
            const float latD = lat * perDegree, lonD = lon * perDegree, wide = dotDegrees / std::max(0.25f, nz) * 0.8f;
            const float gLat = std::fabs(latD - grid * std::floor(latD / grid + 0.5f));
            const float gLon = std::fabs(latD) < pole ? std::fabs(lonD - grid * std::floor(lonD / grid + 0.5f)) * std::cos(lat) : grid;
            const float line = std::max(0.f, 1 - std::min(gLat, gLon) / wide);
            add(c, kGrid, line * (0.13f + 0.16f * day) * smooth(0.05f, 0.4f, nz));
            // dusk, the sun on the sea, the air towards the limb
            add(c, kDusk, std::max(0.f, 1 - std::fabs(sun) * 9) * 0.22f);
            const float shine = std::max(0.f, nx * hx + ny * hy + nz * hz), s4 = shine * shine * shine * shine, s16 = s4 * s4 * s4 * s4;
            add(c, kGlint, s16 * s16 * (1 - land) * day * 0.35f);
            const float edge = 1 - nz, rim = edge * edge * edge;
            add(c, kAir, rim * (0.10f + 0.55f * day));
            row[x] = rgb(level(c.r), level(c.g), level(c.b));
        }
    }
}

void SkyGlobe::drawOrbits(double t) {
    for (std::size_t o = 0; o < orbits_.size(); ++o) {
        const GlobeOrbit& orbit = orbits_[o];
        const std::size_t n = orbit.ring.size();
        if (n < 2) continue;
        // The ring stays still in space while the earth turns under it.
        const double a = -kEarthTurn * (t - orbit.time), c = std::cos(a), s = std::sin(a);
        const Rgb color = constellationColor(orbit.constellation);
        Vec3 last;
        for (std::size_t i = 0; i < n; ++i) {
            const Vec3& p = orbit.ring[i];
            const Vec3 q = drawnPlace(Vec3(c * p.x - s * p.y, s * p.x + c * p.y, p.z));
            // The way just flown (the ring's end) is bright and fades back.
            const double behind = 1 - static_cast<double>(i) / (n - 1), kFade = 5;
            if (i) segment(last, q, color, 0.20 + 0.55 * std::exp(-behind * kFade));
            last = q;
        }
    }
}

void SkyGlobe::drawObserver(double t) {
    double x, y, z;
    if (!haveObserver_ || !project(observer_, x, y, z)) return;
    const double kPulse = 0.4, phase = t * kPulse - std::floor(t * kPulse), reach = (ground_ ? camera_.scale / zoom_ : camera_.scale) * 0.13 + 3;
    ring(x, y, 1.5 + phase * reach, kObserverColor, 0.7 * (1 - phase));
    dot(x, y, 2.6, kObserverColor, 0.35);
    dot(x, y, 1.6, kWhite, 1);
}

void SkyGlobe::drawHeard(double t) {
    const int kSteps = 48;
    for (std::size_t i = 0; i < heard_.size(); ++i) {
        const double age = t - heard_[i].time;
        const Spot* s = age >= 0 && age < kHeardSeconds ? spotOf(heard_[i].id) : 0;
        if (!s) continue;
        const Vec3 from = drawn_[static_cast<std::size_t>(s->index)];
        const Vec3 to = haveObserver_ ? observer_ : times(from, 1 / std::sqrt(std::max(1e-9, dotOf(from, from))));
        const Rgb color = constellationColor(satellites_[static_cast<std::size_t>(s->index)].constellation);
        const double fade = std::min(1.0, (kHeardSeconds - age) / 1.5), kPulses = 2, kSpeed = 1.6;
        Vec3 last = from;
        for (int k = 1; k <= kSteps; ++k) {
            const double f = static_cast<double>(k) / kSteps, ph = f * kPulses - age * kSpeed, wave = ph - std::floor(ph);
            const Vec3 q = plus(times(from, 1 - f), times(to, f));
            segment(last, q, gfx::lerp(color, kWhite, 0.7 * wave * wave), fade * (0.35 + 0.65 * wave * wave * wave));
            last = q;
        }
        const double kEvery = 0.8, reach = 10 + 0.06 * camera_.scale;
        for (int k = 0; k < 2; ++k) {
            const double ph = age / kEvery / 2 + 0.5 * k, wave = ph - std::floor(ph);
            if (s->shown) ring(s->x, s->y, 2 + wave * reach, color, fade * (1 - wave));
            double x, y, z;
            if (haveObserver_ && project(observer_, x, y, z)) ring(x, y, 2 + (1 - wave) * reach * 0.7, color, fade * wave);
        }
    }
}

void SkyGlobe::drawSatellites() {
    // The far ones first; those above the horizon last, on top.
    for (int pass = 0; pass < 2; ++pass)
        for (std::size_t i = 0; i < spots_.size(); ++i) {
            const Spot& s = spots_[i];
            const GlobeSatellite& g = satellites_[static_cast<std::size_t>(s.index)];
            const bool up = g.elevation > 0;
            if (!s.shown || up != (pass == 1)) continue;
            const Rgb c = constellationColor(g.constellation);
            if (up) {
                dot(s.x, s.y, 3.2, c, 0.30);
                dot(s.x, s.y, 1.7, gfx::lerp(c, kWhite, g.state.sunlit ? 0.45 : 0.2), 1);
            } else {
                dot(s.x, s.y, 1.0, c, (s.depth > 0 ? 0.75 : 0.5) * (g.state.sunlit ? 1 : 0.7));
            }
        }
    if (const Spot* s = selected_ ? spotOf(selected_) : 0)
        if (s->shown) ring(s->x, s->y, 5, kWhite, 0.8);
}

void SkyGlobe::placeLabels() {
    struct Wanted {
        int rank;
        double elevation;
        std::size_t spot;
        bool operator<(const Wanted& o) const {
            return rank != o.rank ? rank < o.rank : elevation != o.elevation ? elevation > o.elevation : spot < o.spot;
        }
    };
    std::vector<Wanted> wanted;
    for (std::size_t i = 0; i < spots_.size(); ++i) {
        const Spot& s = spots_[i];
        const GlobeSatellite& g = satellites_[static_cast<std::size_t>(s.index)];
        if (!s.shown || s.x < 0 || s.y < 0 || s.x >= view.image.width() || s.y >= view.image.height()) continue;
        bool heard = false;
        for (std::size_t k = 0; k < heard_.size(); ++k) heard = heard || (heard_[k].id == g.id && now_ >= heard_[k].time && now_ - heard_[k].time < kHeardSeconds);
        const Wanted w = {g.id == selected_ ? 0 : heard ? 1 : 2, g.elevation, i};
        if (w.rank < 2 || g.elevation > 0) wanted.push_back(w);
    }
    std::sort(wanted.begin(), wanted.end());

    double x, y, z;
    if (haveObserver_ && !observerLabel_.empty() && project(observer_, x, y, z) && x >= 0 && y >= 0) {
        putLabel(ui::truncate(observerLabel_, kNameColumns), static_cast<int>(x) / across_, static_cast<int>(y) / down_, kObserverColor, true, -1, true);
    }
    for (std::size_t i = 0; i < wanted.size() && labelsUsed_ < kSatelliteLabels; ++i) {
        const Spot& s = spots_[wanted[i].spot];
        const GlobeSatellite& g = satellites_[static_cast<std::size_t>(s.index)];
        if (putLabel(ui::truncate(g.name, kNameColumns), static_cast<int>(s.x) / across_, static_cast<int>(s.y) / down_,
                     gfx::lerp(constellationColor(g.constellation), kWhite, 0.35), wanted[i].rank < 2, -1, true))
            labelIds_[labelsUsed_ - 1] = g.id;
    }
}

// One name, where it is free: beside the dot in cell (column, row), right or
// left of it, or (not beside) from that cell on.
bool SkyGlobe::putLabel(const std::string& text, int column, int row, Rgb c, bool bold, int marker, bool beside) {
    const int columns = view.image.width() / across_, rows = view.image.height() / down_, width = ui::columns(text), kGap = 2;
    if (text.empty() || labelsUsed_ >= kGlobeLabels || row < 0 || row >= rows) return false;
    for (int side = 0; side < (beside ? 2 : 1); ++side) {
        const int at = !beside ? column : side ? column - kGap - width + 1 : column + kGap;
        if (at < 0 || at + width > columns) continue;
        bool free = true;
        for (std::size_t i = 0; i < taken_.size(); ++i) free = free && (taken_[i].row != row || at > taken_[i].to || at + width <= taken_[i].from);
        if (!free) continue;
        const Taken t = {row, at - 1, at + width};
        taken_.push_back(t);
        labels[labelsUsed_].setText(text).setColor(c).setAttrs(bold ? ui::Bold : ui::Plain);
        places_[static_cast<std::size_t>(labelsUsed_)].padding(row, 0, 0, at);
        labelIds_[labelsUsed_] = 0;
        labelMarkers_[labelsUsed_++] = marker;
        return true;
    }
    return false;
}

void SkyGlobe::showLabels(int used) {
    for (int i = 0; i < kGlobeLabels; ++i) labels[i].visible = i < used;
}

// ------------------------------------------------------ a map's contents --

// How far from the middle the picture's corners are, on the ground.
double SkyGlobe::viewRadians() const {
    const double w = view.image.width(), h = view.image.height(), kMargin = 1.1;
    const double across = 0.5 * std::sqrt(w * w + h * h) / camera_.scale;
    return across < 0.5 ? std::asin(across) * kMargin : kPi / 2;
}

void SkyGlobe::drawGroundLines() {
    if (zoom_ < kLinesZoom) return;
    static const Rgb kCoast = {150, 226, 200}, kBorder = {190, 200, 150};
    const double reach = viewRadians(), least = 1;  // dots
    for (std::size_t l = 0; l < groundLines_.size(); ++l) {
        const Ground& g = groundLines_[l];
        if (std::acos(std::max(-1.0, std::min(1.0, dotOf(g.middle, camera_.toward)))) > reach + g.reach) continue;
        const double inside = std::cos(reach), step = least / camera_.scale;
        Vec3 last = g.points[0];
        bool seen = dotOf(last, camera_.toward) >= inside;
        for (std::size_t i = 1; i < g.points.size(); ++i) {
            const Vec3& p = g.points[i];
            const Vec3 d = plus(p, times(last, -1));
            if (dotOf(d, d) < step * step && i + 1 < g.points.size()) continue;  // (less than a dot)
            const bool now = dotOf(p, camera_.toward) >= inside;
            if (seen || now) segment(last, p, g.border ? kBorder : kCoast, g.border ? 0.35 : 0.7);
            last = p;
            seen = now;
        }
    }
}

// Circles of equal distance on the ground around home, dotted.
void SkyGlobe::drawRings() {
    rings_.clear();
    if (!haveObserver_ || ground_->ringKm == 0) return;
    double km = ground_->ringKm;
    if (km < 0) {  // about three across half the view, 1, 2 or 5 times a power of ten
        const double third = spanKm() / 6, power = std::pow(10.0, std::floor(std::log10(third)));
        km = (third >= 5 * power ? 5 : third >= 2 * power ? 2 : 1) * power;
    }
    const Vec3 up = observer_;
    Vec3 north = plus(Vec3(0, 0, 1), times(up, -up.z));
    const double length = std::sqrt(dotOf(north, north));
    north = length > 1e-9 ? times(north, 1 / length) : Vec3(1, 0, 0);
    const Vec3 east(north.y * up.z - north.z * up.y, north.z * up.x - north.x * up.z, north.x * up.y - north.y * up.x);
    const int kEvery = 3;  // dots from one to the next
    for (int n = 1; n <= kMostRings; ++n) {
        const double a = n * km / kEarthRadiusKm;
        if (!(a < kPi)) break;
        const double s = std::sin(a), c = std::cos(a);
        const int steps = std::max(48, std::min(4000, static_cast<int>(2 * kPi * s * camera_.scale / kEvery)));
        for (int i = 0; i < steps; ++i) {
            const double b = 2 * kPi * i / steps;
            double x, y, z;
            if (project(plus(times(up, c), plus(times(north, s * std::cos(b)), times(east, s * std::sin(b)))), x, y, z)) soft(x, y, kWhite, 0.32);
        }
        rings_.push_back(std::make_pair(n * km, plus(times(up, c), times(north, s))));
    }
}

Rgb SkyGlobe::markerColor(const ui::MapView::Marker& m) const { return m.highlight ? alertColor_ : m.useColor ? m.color : plainColor_; }

void SkyGlobe::drawTrails() {
    for (std::size_t i = 0; ground_->showTrails && i < ground_->markers.size(); ++i) {
        const ui::MapView::Marker& m = ground_->markers[i];
        if (m.trail.empty() || !std::isfinite(m.lat + m.lon)) continue;
        const Rgb c = markerColor(m);
        const double amount = static_cast<int>(i) == ground_->selected ? 0.95 : 0.6;
        Vec3 last;
        bool have = false;
        for (std::size_t k = 0; k <= m.trail.size(); ++k) {
            const double lat = k < m.trail.size() ? m.trail[k].lat : m.lat, lon = k < m.trail.size() ? m.trail[k].lon : m.lon;
            if (!std::isfinite(lat + lon)) continue;
            const Vec3 p = place(lat, lon);
            if (have) segment(last, p, c, amount);
            last = p;
            have = true;
        }
    }
}

void SkyGlobe::drawMarkers() {
    const int n = static_cast<int>(ground_->markers.size());
    for (int k = 0; k <= n; ++k) {  // the selected one last, on top
        const int i = k < n ? k : ground_->selected;
        if (i < 0 || i >= n || (k < n && i == ground_->selected)) continue;
        const ui::MapView::Marker& m = ground_->markers[static_cast<std::size_t>(i)];
        double x, y, z;
        if (!std::isfinite(m.lat + m.lon) || !project(place(m.lat, m.lon), x, y, z)) continue;
        const Rgb c = markerColor(m);
        if (std::isfinite(m.heading)) {
            const double b = m.heading * kRad, ahead = kArrowStep / kRad;
            double hx, hy;
            project(place(m.lat + ahead * std::cos(b), m.lon + ahead * std::sin(b) / std::max(0.01, std::cos(m.lat * kRad))), hx, hy, z);
            const double length = std::sqrt((hx - x) * (hx - x) + (hy - y) * (hy - y));
            for (double d = 0; length > 0 && d <= kArrowDots; d += 0.5) soft(x + (hx - x) / length * d, y + (hy - y) / length * d, c, 0.9);
        }
        dot(x, y, 2.6, c, 0.30);
        dot(x, y, 1.5, gfx::lerp(c, kWhite, 0.35), 1);
        if (m.highlight || i == ground_->selected) ring(x, y, 5, m.highlight ? alertColor_ : kWhite, 0.9);
    }
}

void SkyGlobe::placeMarkerLabels() {
    const int n = static_cast<int>(ground_->markers.size());
    // The selected marker's name first, those highlighted, the others, the rings' distances.
    for (int pass = 0; pass < 3; ++pass)
        for (int i = 0; i < n; ++i) {
            const ui::MapView::Marker& m = ground_->markers[static_cast<std::size_t>(i)];
            const int rank = i == ground_->selected ? 0 : m.highlight ? 1 : 2;
            double x, y;
            if (rank != pass || (rank == 2 && !ground_->showLabels) || !cellOf(m.lat, m.lon, x, y)) continue;
            const Rgb c = gfx::lerp(markerColor(m), kWhite, 0.35);
            const int row = static_cast<int>(y);
            if (!putLabel(ui::truncate(m.label, kMarkerColumns), static_cast<int>(x), row, c, rank < 2, i, true)) continue;
            const int at = taken_.back().from + 1;  // (the details under the name)
            putLabel(ui::truncate(m.detail, kMarkerColumns), at, row + 1, gfx::lerp(kSpace, c, 0.8), false, i, false);
        }
    for (std::size_t i = 0; i < rings_.size(); ++i) {
        double x, y, z;
        if (!project(rings_[i].second, x, y, z) || x < 0 || y < 0) continue;
        char text[32];
        std::snprintf(text, sizeof text, "%g km", rings_[i].first);
        putLabel(text, static_cast<int>(x) / across_, static_cast<int>(y) / down_, hex(0xb8c0c8), false, -1, false);
    }
}

void SkyGlobe::update(double t) {
    if (!std::isfinite(t)) return;
    if (!started_) {
        started_ = true;
        spinFrom_ = t;
    }
    now_ = t;
    const int columns = std::min(kMostCells, view.bounds.width), rows = std::min(kMostCells, view.bounds.height);
    spots_.clear();
    if (columns <= 0 || rows <= 0) {
        view.image = gfx::Image();
        showLabels(0);
        return;
    }
    const bool large = static_cast<long>(columns) * rows * kAcross * kDown > kMostDots;
    across_ = large ? kAcross / 2 : kAcross;
    down_ = large ? kDown / 2 : kDown;
    const int w = columns * across_, h = rows * down_;
    view.image.resize(w, h);
    for (int y = 0; y < h; ++y) std::fill(view.image.row(y), view.image.row(y) + w, kSpace);

    const double lon = centerLon(t) * kRad;
    camera_.toward = place(lat_, lon / kRad);
    camera_.right = Vec3(-std::sin(lon), std::cos(lon), 0);
    camera_.up = Vec3(-std::sin(lat_ * kRad) * std::cos(lon), -std::sin(lat_ * kRad) * std::sin(lon), std::cos(lat_ * kRad));
    camera_.scale = std::max(0.5, kGlobeShare * std::min(w, h) * zoom_);
    camera_.cx = 0.5 * (w - 1);
    camera_.cy = 0.5 * (h - 1);

    drawn_.resize(satellites_.size());
    spots_.resize(satellites_.size());
    for (std::size_t i = 0; i < satellites_.size(); ++i) {
        const OrbitState& s = satellites_[i].state;
        const double ahead = std::max(-kMostAhead, std::min(kMostAhead, t - s.time));
        drawn_[i] = drawnPlace(plus(s.position, times(s.velocity, ahead)));
        double x, y, z;
        spots_[i].index = static_cast<int>(i);
        spots_[i].shown = project(drawn_[i], x, y, z) && std::isfinite(x + y);
        spots_[i].x = static_cast<float>(x);
        spots_[i].y = static_cast<float>(y);
        spots_[i].depth = static_cast<float>(z);
    }
    labelsUsed_ = 0;
    taken_.clear();
    drawStars(t);
    drawEarth(t);
    if (ground_) {
        haveObserver_ = std::isfinite(ground_->homeLat) && std::isfinite(ground_->homeLon);
        if (haveObserver_) observer_ = place(ground_->homeLat, ground_->homeLon);
        drawGroundLines();
        drawRings();
        drawTrails();
        drawObserver(t);
        drawMarkers();
        placeMarkerLabels();
        showLabels(labelsUsed_);
        return;
    }
    drawOrbits(t);
    drawObserver(t);
    drawHeard(t);
    drawSatellites();
    placeLabels();
    showLabels(labelsUsed_);
}

// ------------------------------------------------------------------ mouse --

const SkyGlobe::Spot* SkyGlobe::spotOf(int id) const {
    for (std::size_t i = 0; i < spots_.size(); ++i)
        if (satellites_[static_cast<std::size_t>(spots_[i].index)].id == id) return &spots_[i];
    return 0;
}

bool SkyGlobe::cellOf(int id, double& x, double& y) const {
    const Spot* s = spotOf(id);
    if (!s || !s->shown) return false;
    x = s->x / across_;
    y = s->y / down_;
    return x >= 0 && y >= 0 && s->x < view.image.width() && s->y < view.image.height();
}

bool SkyGlobe::cellOf(double latDeg, double lonDeg, double& x, double& y) const {
    double z;
    if (camera_.scale <= 0 || !std::isfinite(latDeg + lonDeg) || !project(place(latDeg, lonDeg), x, y, z)) return false;
    if (x < 0 || y < 0 || x >= view.image.width() || y >= view.image.height()) return false;
    x /= across_;
    y /= down_;
    return true;
}

int SkyGlobe::markerAt(int cellX, int cellY) const {
    const int n = static_cast<int>(ground_->markers.size());
    for (int i = 0; i < kGlobeLabels; ++i)
        if (labels[i].visible && labelMarkers_[i] >= 0 && labelMarkers_[i] < n && labels[i].bounds.contains(view.bounds.x + cellX, view.bounds.y + cellY))
            return labelMarkers_[i];
    int best = -1;
    double least = kClickCells;
    for (int i = 0; i < n; ++i) {
        const ui::MapView::Marker& m = ground_->markers[static_cast<std::size_t>(i)];
        double x, y;
        if (!cellOf(m.lat, m.lon, x, y)) continue;
        const double dx = x - cellX - 0.5, dy = 2 * (y - cellY - 0.5), d = std::sqrt(dx * dx + dy * dy);  // (a cell is twice as high as wide)
        if (d < least) {
            least = d;
            best = i;
        }
    }
    return best;
}

int SkyGlobe::satelliteAt(int cellX, int cellY) const {
    for (int i = 0; i < kGlobeLabels; ++i)
        if (labels[i].visible && labelIds_[i] && labels[i].bounds.contains(view.bounds.x + cellX, view.bounds.y + cellY)) return labelIds_[i];
    int best = 0;
    double least = kClickCells;
    for (std::size_t i = 0; i < spots_.size(); ++i) {
        if (!spots_[i].shown) continue;
        // (a cell is twice as high as wide)
        const double dx = spots_[i].x / across_ - cellX - 0.5, dy = 2 * (spots_[i].y / down_ - cellY - 0.5);
        const GlobeSatellite& g = satellites_[static_cast<std::size_t>(spots_[i].index)];
        const double kPreferUp = 0.5, d = std::sqrt(dx * dx + dy * dy) + (g.elevation > 0 ? 0 : kPreferUp);
        if (d < least) {
            least = d;
            best = g.id;
        }
    }
    return best;
}

bool SkyGlobe::handle(const ui::Event& e) {
    using gfx::terminal::EventType;
    using gfx::terminal::MouseAction;
    using gfx::terminal::MouseButton;
    if (e.type != EventType::Mouse || camera_.scale <= 0) return false;
    const bool inside = view.visible && view.bounds.contains(e.x, e.y);
    const int x = e.x - view.bounds.x, y = e.y - view.bounds.y;
    if (e.action == MouseAction::Press) {
        if (!inside) return false;
        if (e.button == MouseButton::WheelUp || e.button == MouseButton::WheelDown) {
            const double wheel = ground_ ? kGroundWheel : kWheel;
            setZoom(zoom_ * (e.button == MouseButton::WheelUp ? wheel : 1 / wheel));
            return true;
        }
        if (e.button != MouseButton::Left) return false;
        pressed_ = true;
        moved_ = false;
        pressX_ = x;
        pressY_ = y;
        return true;
    }
    if (!pressed_) return false;
    if (e.action == MouseAction::Drag) {
        const int dx = x - pressX_, dy = y - pressY_;
        if (!dx && !dy) return true;
        moved_ = true;
        pressX_ = x;
        pressY_ = y;
        const double perDot = 1 / (camera_.scale * kRad);
        const double lon = centerLon(now_);
        lon_ = lon - dx * across_ * perDot / std::max(0.2, std::cos(lat_ * kRad));
        lat_ = std::max(-kMostLat, std::min(kMostLat, lat_ + dy * down_ * perDot));
        spinFrom_ = now_ + kHoldSeconds;
        return true;
    }
    if (e.action == MouseAction::Release) {
        pressed_ = false;
        if (ground_) {
            const int marker = moved_ ? -1 : markerAt(x, y);
            const std::function<void(int)> select = ground_->onSelect;  // (a copy: it may change the markers)
            if (marker >= 0) {
                hold();
                if (select) select(marker);
            }
            return true;
        }
        const int id = moved_ ? 0 : satelliteAt(x, y);
        if (id) {
            selected_ = id;
            const std::function<void(int)> f = onSelect;  // (a copy: it may replace itself)
            if (f) f(id);
        }
        return true;
    }
    return false;
}

}  // namespace app
