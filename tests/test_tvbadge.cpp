// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_tvbadge.cpp
//
//  The TV big panel's channel badge and Space's choice (spec D54, §6k):
//  the number rule (LCN, else position), the next service with a picture,
//  the style that fits, and the drawing (number in the accent, name in the
//  text colour, nothing outside its corner).
// ============================================================================
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include <graphicx/layout.h>
#include <graphicx/testing.h>
#include <graphicx/widgets.h>

#include "app/TvBadge.h"

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

dec::Service service(unsigned id, bool video, bool selected) {
    dec::Service s;
    s.id = id;
    s.video = video;
    s.selected = selected;
    return s;
}

bool sameRgb(const gfx::Rgb& a, const gfx::Rgb& b) { return a.r == b.r && a.g == b.g && a.b == b.b; }

}  // namespace

int main() {
    using namespace app;
    // ---- the number
    check(tvBadgeNumber(5, 3) == "5", "number: the LCN when broadcast");
    check(tvBadgeNumber(0, 3) == "0", "number: LCN 0 is a number");
    check(tvBadgeNumber(-1, 3) == "3", "number: else the position");
    check(tvBadgeNumber(-1, 0).empty(), "number: neither known: none");

    // ---- Space: the next service with a picture
    {
        std::vector<dec::Service> v;
        check(nextTvService(v) == -1, "Space: no services, no choice");
        v.push_back(service(1, true, true));
        check(nextTvService(v) == 0, "Space: one TV service: stays on it");
        v.push_back(service(2, false, false));  // radio
        v.push_back(service(3, true, false));
        check(nextTvService(v) == 2, "Space: skips the radio service");
        v[0].selected = false;
        v[2].selected = true;
        check(nextTvService(v) == 0, "Space: wraps to the first TV service");
        v[2].selected = false;
        check(nextTvService(v) == 0, "Space: none selected: the first TV service");
        std::vector<dec::Service> radioOnly;
        radioOnly.push_back(service(7, false, true));
        radioOnly.push_back(service(8, false, false));
        check(nextTvService(radioOnly) == 1, "Space: no service has a picture: every service, in turn");
    }

    // ---- the style that fits
    {
        TvBadge b;
        b.setChannel("5", "NPO 1");
        check(b.text() == "5  NPO 1", "text: number, two spaces, name", b.text());
        int w = 0, h = 0;
        const int big = b.styleFor(200, 60, w, h);
        // 5x7 doubled in half blocks: "5  " 36 + "NPO 1" 60 cells, the frame 2;
        // 16 pixel rows = 8 cells, the frame 2.
        check(big == 0 && w == 98 && h == 10, "a wide panel: the 5x7 font doubled in half blocks",
              std::to_string(big) + " " + std::to_string(w) + "x" + std::to_string(h));
        check(w <= 200 * kTvBadgeWidthShare && h <= 60 * kTvBadgeHeightShare, "within 70 % of the width and 35 % of the height");
        const int mid = b.styleFor(80, 30, w, h);
        check(mid == 1 && w == 50 && h == 6, "an 80-column panel: 5x7 in half blocks",
              std::to_string(mid) + " " + std::to_string(w) + "x" + std::to_string(h));
        const int small = b.styleFor(40, 20, w, h);
        check(small == 2 || small == 3, "a narrow panel: quadrants", std::to_string(small));
        check(b.styleFor(4, 2, w, h) == -1 && w == 0 && h == 0, "no room: not shown");
        TvBadge longName;
        longName.setChannel("7", "A very long service name from the air");
        longName.setArea(40, 20);
        check(longName.shown() && longName.shownText().size() < longName.text().size() &&
                  longName.text().compare(0, longName.shownText().size(), longName.shownText()) == 0,
              "a long name on a narrow panel: cut, the number kept", longName.shownText());
        TvBadge empty;
        check(empty.styleFor(200, 60, w, h) == -1 && !empty.shown(), "no text: not shown");
        TvBadge noName;
        noName.setChannel("12", "");
        check(noName.text() == "12", "a number alone (no name yet)");
    }

    // ---- text from the air is made printable and cut
    {
        TvBadge b;
        b.setChannel("1", std::string("Evil\x1b[2J\x07Name") + std::string(200, 'x'));
        bool clean = true;
        for (size_t i = 0; i < b.name().size(); ++i) clean = clean && static_cast<unsigned char>(b.name()[i]) >= 0x20;
        check(clean && b.name().size() <= 64, "a hostile name: control characters gone, cut to 64 bytes",
              std::to_string(b.name().size()));
    }

    // ---- in the big panel's layout: a fit() row inside a column over the
    // picture (the row asks the badge again with only its own height)
    {
        using namespace gfx;
        using namespace gfx::ui;
        App a;
        const Rgb green = rgb(0, 200, 0), accent = rgb(250, 200, 0), ink = rgb(240, 240, 240);
        ImageView pic;
        pic.image = Image(64, 48, green);
        TvBadge b;
        b.setChannel("1", "TUIRadio TV");
        b.setColors(accent, ink);
        b.setArea(80, 30);
        bool on = true;
        a.setLayout(overlay()
                        .add(Layout(pic))
                        .add(column()
                                 .add(spacer(), fixed(1))
                                 .add(row().add(spacer(), fixed(1)).add(b.layout(), fit()).add(spacer(), flex()), fit())
                                 .add(spacer(), flex())
                                 .showIf([&]() { return on; })));
        TestScreen s(a, 80, 30);
        s.frame();
        int w = 0, h = 0;
        b.styleFor(80, 30, w, h);
        // Where the badge's colours are: number (accent), name (ink), the
        // panel's colour behind them; nothing of it outside 1,1 w x h.
        int minX = 1000, minY = 1000, maxX = -1, maxY = -1, nAccent = 0, nInk = 0;
        for (int y = 0; y < s.rows(); ++y)
            for (int x = 0; x < s.columns(); ++x) {
                const Cell& c = s.at(x, y);
                const bool isAccent = sameRgb(c.fg, accent) || sameRgb(c.bg, accent);
                const bool isInk = sameRgb(c.fg, ink) || sameRgb(c.bg, ink);
                const bool isPanel = sameRgb(c.bg, a.theme().panel);
                nAccent += isAccent;
                nInk += isInk;
                if (isAccent || isInk || isPanel) {
                    minX = std::min(minX, x);
                    minY = std::min(minY, y);
                    maxX = std::max(maxX, x);
                    maxY = std::max(maxY, y);
                }
            }
        check(w > 0 && minX >= 1 && minY >= 1 && maxX < 1 + w && maxY < 1 + h,
              "in an overlay over the picture: top left, one cell in, within its size",
              std::to_string(minX) + "," + std::to_string(minY) + " .. " + std::to_string(maxX) + "," + std::to_string(maxY) + " in " +
                  std::to_string(w) + "x" + std::to_string(h));
        check(nAccent > 0 && nInk > nAccent, "drawn: the number in the accent, the (longer) name in the text colour",
              std::to_string(nAccent) + " accent, " + std::to_string(nInk) + " ink cells");
        on = false;
        s.frame();
        int left = 0;
        for (int y = 0; y < s.rows(); ++y)
            for (int x = 0; x < s.columns(); ++x) left += sameRgb(s.at(x, y).fg, accent) || sameRgb(s.at(x, y).bg, accent);
        check(left == 0, "hidden: the picture whole");
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
