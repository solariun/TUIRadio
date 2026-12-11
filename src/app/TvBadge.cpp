// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/TvBadge.cpp
//  Layer:  Application (the TV big panel)
//
//  What this file does
//  -------------------
//  The channel badge and Space's choice of service (spec D54, §6k); see
//  TvBadge.h.
// ============================================================================
#include "TvBadge.h"

#include <algorithm>


#include "SafeText.h"

namespace app {

using namespace gfx;
using namespace gfx::ui;

namespace {

// The badge's styles, biggest first: a font, its scale and the pixel mode
// that puts it in cells.
struct BadgeStyle {
    Font font;
    int scale;
    PixelMode mode;
};
const BadgeStyle kStyles[] = {
    {Font::Font5x7, 2, PixelMode::HalfBlocks},
    {Font::Font5x7, 1, PixelMode::HalfBlocks},
    {Font::Font5x7, 1, PixelMode::Quadrants},
    {Font::Font3x5, 1, PixelMode::Quadrants},
};
const int kStyleCount = sizeof(kStyles) / sizeof(kStyles[0]);
const char* const kGap = "  ";               // between the number and the name
const std::size_t kMaxNameBytes = 64;        // a name from the air, cut
const std::size_t kMaxNumberBytes = 8;

const int kFrameCells = 2;                    // the borderless panel's frame, both sides

// Cells `text` takes in a style.
void measure(const BadgeStyle& s, const std::string& text, int& w, int& h) {
    w = h = 0;
    if (text.empty()) return;
    BigText b(text);
    b.font = s.font;
    b.scale = s.scale;
    b.mode = s.mode;
    b.measure(w, h);
}

// The first n bytes of s, not cutting a UTF-8 character.
std::size_t cutAt(const std::string& s, std::size_t n) {
    if (n >= s.size()) return s.size();
    while (n > 0 && (static_cast<unsigned char>(s[n]) & 0xc0) == 0x80) --n;
    return n;
}

}  // namespace

std::string tvBadgeNumber(int lcn, int position) {
    if (lcn >= 0) return std::to_string(lcn);
    if (position > 0) return std::to_string(position);
    return std::string();
}

int nextTvService(const std::vector<dec::Service>& services) {
    const int n = static_cast<int>(services.size());
    if (n == 0) return -1;
    bool anyPicture = false;
    int current = -1;
    for (int i = 0; i < n; ++i) {
        anyPicture = anyPicture || services[static_cast<std::size_t>(i)].video;
        if (services[static_cast<std::size_t>(i)].selected) current = i;
    }
    for (int step = 1; step <= n; ++step) {
        const int i = ((current < 0 ? -1 : current) + step + n) % n;
        if (!anyPicture || services[static_cast<std::size_t>(i)].video) return i;
    }
    return -1;
}

TvBadge::TvBadge() : areaW_(0), areaH_(0), style_(-1), nameShown_(0), panel_(std::string(), Border::None) {
    panel_.filled = true;
    nameText_.useColor = true;
}

void TvBadge::setArea(int width, int height) {
    areaW_ = std::max(0, width);
    areaH_ = std::max(0, height);
    apply();
}

void TvBadge::setColors(Rgb numberColor, Rgb nameColor) {
    numberText_.useColor = true;
    numberText_.color = numberColor;
    nameText_.color = nameColor;
}

void TvBadge::setChannel(const std::string& number, const std::string& name) {
    number_ = printable(number, false, kMaxNumberBytes);
    name_ = printable(name, false, kMaxNameBytes);
    apply();
}

std::string TvBadge::text() const {
    if (number_.empty()) return name_;
    if (name_.empty()) return number_;
    return number_ + kGap + name_;
}

std::string TvBadge::shownText() const {
    if (style_ < 0) return std::string();
    const std::string nm = name_.substr(0, nameShown_);
    if (number_.empty()) return nm;
    if (nm.empty()) return number_;
    return number_ + kGap + nm;
}

int TvBadge::choose(int maxW, int maxH, std::size_t& nameBytes, int& cellsWide, int& cellsHigh) const {
    cellsWide = cellsHigh = 0;
    nameBytes = 0;
    if (number_.empty() && name_.empty()) return -1;
    const std::string lead = number_.empty() ? std::string() : number_ + (name_.empty() ? "" : kGap);
    // Biggest first, the whole name; then the smallest with the name cut.
    for (int i = 0; i < kStyleCount; ++i) {
        const bool last = i == kStyleCount - 1;
        int lw, lh;
        measure(kStyles[i], lead, lw, lh);
        for (std::size_t n = name_.size();; n = cutAt(name_, n - 1)) {
            int nw, nh;
            measure(kStyles[i], name_.substr(0, n), nw, nh);
            const int w = lw + nw + kFrameCells, h = std::max(lh, nh) + kFrameCells;
            if (w <= maxW && h <= maxH && (n > 0 || !number_.empty())) {
                nameBytes = n;
                cellsWide = w;
                cellsHigh = h;
                return i;
            }
            if (!last || n == 0) break;
        }
    }
    return -1;
}

int TvBadge::styleFor(int width, int height, int& cellsWide, int& cellsHigh) const {
    std::size_t n;
    return choose(static_cast<int>(width * kTvBadgeWidthShare), static_cast<int>(height * kTvBadgeHeightShare), n, cellsWide, cellsHigh);
}

void TvBadge::apply() {
    int w, h;
    style_ = choose(static_cast<int>(areaW_ * kTvBadgeWidthShare), static_cast<int>(areaH_ * kTvBadgeHeightShare), nameShown_, w, h);
    if (style_ < 0) {
        numberText_.text.clear();
        nameText_.text.clear();
        return;
    }
    const BadgeStyle& s = kStyles[style_];
    BigText* both[2] = {&numberText_, &nameText_};
    for (int i = 0; i < 2; ++i) {
        both[i]->font = s.font;
        both[i]->scale = s.scale;
        both[i]->mode = s.mode;
    }
    numberText_.text = number_.empty() ? std::string() : number_ + (nameShown_ > 0 ? kGap : "");
    nameText_.text = name_.substr(0, nameShown_);
}

Layout TvBadge::layout() { return framed(panel_, row().add(numberText_, fit()).add(nameText_, fit())); }

}  // namespace app
