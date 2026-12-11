// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/TvBadge.h
//  Layer:  Application (the TV big panel)
//
//  What this file does
//  -------------------
//  The channel badge of the TV big panel (spec D54, §6k): the channel number
//  and the service's name in big letters, in the picture's top-left corner,
//  for kTvBadgeSeconds after the big panel opens or the service changes.
//  And the choice Space makes there: the next service with a picture.
//
//      app::TvBadge badge;
//      badge.setChannel(app::tvBadgeNumber(lcn, position), name);
//      badge.setArea(pictureWidth, pictureHeight);  // picks the style
//      // layout: row().add(badge.layout(), fit()) in an overlay over the picture
//      int next = app::nextTvService(services);  // index, or -1
//
//  Drawn by Graphicx widgets only (check-no-render): a borderless Panel
//  (the theme's panel colour) framing two BigTexts, the number in the
//  accent colour and the name in the text colour.  The badge picks the
//  biggest style that fits in kTvBadgeWidthShare of the picture's width and
//  kTvBadgeHeightShare of its height; the name is cut when even the
//  smallest does not hold it all.
// ============================================================================
#ifndef TUIRADIO_APP_TVBADGE_H
#define TUIRADIO_APP_TVBADGE_H

#include <string>
#include <vector>

#include <graphicx/layout.h>
#include <graphicx/widgets.h>
#include "../decoders/Decoder.h"

namespace app {

const double kTvBadgeSeconds = 5;           // shown this long after a change
const double kTvBadgeWidthShare = 0.70;     // of the picture's width, at most
const double kTvBadgeHeightShare = 0.35;    // of its height, at most

// The number shown: the logical channel number when the multiplex sends
// one (lcn >= 0), else the 1-based position in the service list; "" when
// neither is known.
std::string tvBadgeNumber(int lcn, int position);

// Space in the big panel: the index of the service after the selected one
// that has a picture (wrapping; every service when none has one); -1 when
// the list is empty.  No service selected: the first candidate.
int nextTvService(const std::vector<dec::Service>& services);

class TvBadge {
public:
    TvBadge();
    void setChannel(const std::string& number, const std::string& name);
    const std::string& number() const { return number_; }
    const std::string& name() const { return name_; }
    std::string text() const;  // "NUMBER  NAME" as given

    // The picture's size in cells: the style (and the name's cut) is
    // chosen for it.  0 x 0: not known, nothing shown.
    void setArea(int width, int height);
    void setColors(gfx::Rgb numberColor, gfx::Rgb nameColor);

    // The style chosen for a picture of width x height cells: its index in
    // the list of styles (0 = biggest), and its size in cells (the frame
    // included); -1 when not even the number fits (nothing is shown).
    int styleFor(int width, int height, int& cellsWide, int& cellsHigh) const;
    bool shown() const { return style_ >= 0; }
    std::string shownText() const;  // what the chosen style shows (the name perhaps cut)

    // The widgets, for an overlay over the picture (built once: the badge
    // must outlive the layout).
    gfx::ui::Layout layout();

private:
    TvBadge(const TvBadge&);
    TvBadge& operator=(const TvBadge&);
    // The style and the part of the name that fit maxW x maxH cells.
    int choose(int maxW, int maxH, std::size_t& nameBytes, int& cellsWide, int& cellsHigh) const;
    void apply();
    std::string number_, name_;
    int areaW_, areaH_, style_;
    std::size_t nameShown_;
    gfx::ui::Panel panel_;
    gfx::ui::BigText numberText_, nameText_;
};

}  // namespace app

#endif
