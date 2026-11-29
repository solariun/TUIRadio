// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Ui.h
//  Layer:  Application (the terminal user interface)
//
//  What this file does
//  -------------------
//  app::Ui is the whole screen, composed from Graphicx (external/Graphicx):
//  widgets (widgets.h, views.h), one layout tree (layout.h), one table of
//  actions that gives every key a menu item or button (actions.h), the
//  App's dialogs and notices, and picture exports (export.h).  TUIRadio
//  itself draws nothing: `make check-no-render` keeps it that way.
//
//   ┌ big frequency ─ mode buttons ─ band / step ─ lights ── S-meter ─ clock ┐
//   │ spectrum (braille plot, passband shaded, dial marker)  │ Bands list    │
//   │ waterfall (half blocks, colormap)                      │ Controls      │
//   │ RDS: station name, programme type, radio text                          │
//   └ status: source, rate, DSP load, audio, keys ──────────────────────────┘
//
//  Keyboard and mouse both drive everything (see the key list in
//  Options.cpp's usage() and the F1 help).  With no widget focused, keys
//  tune the radio; Tab focuses the side controls, Esc gives the keys back
//  to tuning.
//
//  How it fits in
//  --------------
//  main.cpp builds the Radio and runs Ui::run(); the Ui reads a Snapshot of
//  the Radio 30 times a second and sends commands back through Radio's
//  setters.  It never touches the DSP directly.  Tests drive it offscreen
//  with gfx::ui::TestScreen on app(), calling tick() for each frame
//  (tests/test_ui_layout.cpp).
// ============================================================================
#ifndef TUIRADIO_APP_UI_H
#define TUIRADIO_APP_UI_H

#include <memory>

#include <graphicx/widgets.h>

#include "Options.h"
#include "Radio.h"
#include "Store.h"

namespace app {

class Ui {
public:
    // store: settings, memories, labels (read at start, updated on exit).
    Ui(Radio& radio, const Options& options, Store& store);
    ~Ui();
    // Runs until the user quits (q, Ctrl+C).  Returns the exit code.
    int run();
    // For tests: the Graphicx App behind the screen, and one update of every
    // widget from the radio (what run() does before each frame).
    gfx::ui::App& app();
    void tick();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace app

#endif
