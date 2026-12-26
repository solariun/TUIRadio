// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Ui.cpp
//  Layer:  Application (the terminal user interface)
//
//  What this file does
//  -------------------
//  Implementation of app::Ui (see Ui.h): the widgets, their layout, the
//  key and mouse bindings, and the per-frame update from the Radio's
//  Snapshot (spectrum window and zoom, waterfall rows, meter, lights, RDS,
//  decoder panel, status line); plus the phase 2 features: memories,
//  frequency labels, logbook, scanning and frequency calibration.
//
//  The spectrum window
//  -------------------
//  The FFT covers the whole span (sample rate) around the stick's centre.
//  With zoom z the plot and waterfall show span / z, centred near the dial;
//  the window moves in quarter-window jumps (not with every tuning step), so
//  the waterfall history stays aligned until a jump clears it.
//
//  Scanning
//  --------
//  n scans the current band (its range, in its step), N the memories.  Each
//  channel is listened to for 0.2 s; a level above the squelch (or, with the
//  squelch off, 12 dB over the noise floor) stops the scan there, and it
//  carries on 2 s after the signal goes.  Any tuning key stops it.
//
//  The tone waterfall (D58, spec §6o)
//  ----------------------------------
//  With any decoder or none: the sound's waterfall under the band view
//  (rows from Radio, made where the sound is, ten a second), the decoders'
//  callers on it, a line at each slot.  The toolbar's Tones button (y)
//  shows or hides it (and Waterfall, Y, the band waterfall).  Normal
//  view: bar 1 keeps the tone waterfall's rows, bar 2 the decoder panel's
//  share; the band view takes the rest, so it alone grows and shrinks.
//  Big panel: its bars keep sizes in rows.  syncToneBars() turns a drag
//  into rows and sets the fractions from the rows before each frame.
//
//  Calibration
//  -----------
//  K, on a station whose frequency is known exactly (FM broadcast in WFM,
//  a time signal or AM broadcaster in SAM): the receiver measures where the
//  carrier really is (Receiver::carrierOffsetHz); the stick's error is
//  -offset / frequency, which is added to the ppm correction.
//
//  Contributing
//  ------------
//  New controls: create the widget in Impl, add() it in build(), place it in
//  layout(), and keep a key for it in bindKeys() and the help text.
//  Files: names are built only from the clock and fileNamePart(); saved
//  pictures and CSV are new files (writeNewFile: never over an existing
//  file or through a link); clock.txt goes through Store.  Text from the
//  air reaches here already printable (Radio does it); text typed by the
//  user goes through Store::clean() before it is kept.
// ============================================================================
#include "Ui.h"

#include <chrono>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include <graphicx/actions.h>
#include <graphicx/charts.h>
#include <graphicx/controls.h>
#include <graphicx/form.h>
#include <graphicx/dialogs.h>
#include <graphicx/export.h>
#include <graphicx/image_io.h>
#include <graphicx/layout.h>
#include <graphicx/maps.h>
#include <graphicx/png.h>
#include <graphicx/views.h>
#include <graphicx/terminal.h>
#include <graphicx/widgets.h>

#include <deque>
#include <map>
#include <set>
#include <fstream>
#include <sstream>
#include <sys/stat.h>
#include <sys/time.h>

#include "../decoders/Adsb.h"
#include "../decoders/AdsbInfo.h"
#include "../decoders/Vdl2.h"
#include "../decoders/Callsign.h"
#include "../decoders/Clock.h"
#include "../decoders/Ft8.h"
#include "../decoders/Js8.h"
#include "../decoders/IsdbtTv.h"
#include "../decoders/Dvbt2Tv.h"
#include "TvBadge.h"
#include "GnssPanel.h"
#include "GnssLink.h"
#include "../decoders/Rtty.h"
#include "../dsp/Propagation.h"
#include "../dsp/SpectrumTools.h"
#include "BandPlan.h"
#include "DecoderControls.h"
#include "Bands.h"
#include "Bookmarks.h"
#include "Channels.h"
#include "../decoders/vara/Vara.h"
#include "../icom/AudioInput.h"
#include "../icom/Civ.h"
#include "../icom/Profiles.h"
#include "../icom/Serial.h"
#include "IcomSource.h"
#include "DecoderPlan.h"
#include "SafeText.h"
#include "ServerRadio.h"
#include "WorldMap.h"
#include "WorldView.h"
#include "Emergency.h"
#include "ObservatoryPanel.h"
#include "SignalPanel.h"
#include "SkyModel.h"

namespace app {

using namespace gfx;
using namespace gfx::ui;
using terminal::Event;

namespace {

const double kSteps[] = {1, 10, 50, 100, 500, 1000, 2500, 5000, 8333.333333, 9000, 10000, 12500, 25000, 50000, 100000, 200000, 1000000};
const int kStepCount = sizeof(kSteps) / sizeof(kSteps[0]);
const dsp::Mode kModes[] = {dsp::Mode::WFM, dsp::Mode::NFM, dsp::Mode::AM,  dsp::Mode::SAM, dsp::Mode::USB,
                            dsp::Mode::LSB, dsp::Mode::CW,  dsp::Mode::DSB, dsp::Mode::RAW};
const int kModeCount = 9;
// The emergency panel (D61, spec 6p).
const int kEmergencyBigLines = 3;          // rows of big received text (3 cell rows each)
const int kEmergencyClockScale = 2;        // the UTC clock's BigText scale
const double kAdviceSeconds = 20;          // a receiver warning (D73) stays this long
const int kEmergencyKeys = 9;              // channels on the keys 1-9
const std::size_t kEmergencyRxKeep = 4096; // received text kept for the big view (bytes)
const std::size_t kEmergencyLogLines = 500;
const int kFtxMapColumns = 100;               // the FT8 / FT4 map beside the text from here
const int kEmergencyAlertColumns = 110;       // the log and the alerts side by side from here
const std::size_t kEmergencyNetBytes = 160;
const double kNetworkFreshSeconds = 900;      // a cell heard this lately still stands
const double kClockGoodPpm = 0.7, kMaxClockPpm = 200;
const int kTourFft = 8192;
const int kFullToolbarCols = 172;  // narrower: the toolbar's items without a gap (one row at 160 columns)
const double kTourRate = 16e6, kTourRateFrom = 8e6;  // the Observatory's sweeps: receivers that can
const int kEmergencyBigCols = 2;           // BigText Font3x5 + Quadrants: columns a character
const size_t kEmergencyHzCols = 11;        // "446.006.250"
const size_t kEmergencyModeCols = 3;       // "USB"
// The toolbar's items, in order (toolbar.activate() takes these).
const int kToolbarDevice = 1;
const int kToolbarDecoder = 2;
const int kToolbarFilters = 8;
// A TV decoder that hears nothing this long on the channel it opened on scans
// every channel for the user (once).
// The spectrum and waterfall strip over a full view (p): its rows, the
// spectrum's share.
const int kStripRows = 9, kStripSpectrumRows = 4;
// GNSS in Settings (R6q.20, D63): the antenna power field and its warning.
const char* const kAntennaPowerLabel = "Antenna power";
// D71: every switch that turns it on asks with this; while GNSS runs, the
// put-back sentence too.
const char* const kBiasTeeWarning =
    "Antenna power (the bias-tee) puts 3.3-5 V DC on the antenna connector. Only for an active GPS antenna or an amplifier built to "
    "be fed through the coax: it can damage one that is not, and a DC-short antenna (loop, folded dipole, grounded "
    "whip) takes it straight.";
const char* const kGnssBiasPutBack = " Put back as it was when GNSS stops.";
const std::size_t kGnssNoteMax = 300;     // a said orbit-file note (it holds a path)
const std::size_t kLocatorShownMax = 10;  // a locator in a note
// The strip's sound spectrum on its right (tone waterfall not shown): 1 of 4 parts.
const int kStripBandParts = 3, kStripAudioParts = 1;
// The sound's frequency axis: at most 8 divisions, a label every 6 columns at least ("1.5k" and a gap).
const double kMaxAudioDivisions = 8.01;
const int kAudioTickColumns = 6;
// Tones off: the audio panel under the band view needs this many rows for both.
const int kTodayAudioMinRows = 18;
// The emergency panel's strip on top only with room for the rest under it.
const int kEmergencyStripMinRows = 40;
const double kMinDialHz = 24e3;  // the lowest dial frequency (as the control bar)

// The decoder panel's share of the radio area (every decoder's default).
const double kDecoderPanelPercent = 33.4;
// The tone waterfall (D58, §6o).  Normal view: fractions (the decoder
// panel as usual, the tone waterfall a share of the band view's rows); big
// panel: rows.  Each part keeps at least its minimum.
const int kAudioPanelRows = 6;            // the audio panel never resizes
const double kDefaultToneShare = 0.16;    // normal view: the tone waterfall's share of the band view and itself (Gustavo's screen)
const int kDefaultBigToneRows = 10;       // big panel: the tone waterfall at its bottom
const int kMinToneRows = 3;               // the scale and two rows of tones
const int kMinBandRows = kStripRows;      // the band spectrum and waterfall: at least the strip (D72)
const int kMinToneDecoderRows = 5;        // a frame and three lines
const int kMinStripRows = kStripSpectrumRows + 2;
const int kMinBigViewRows = 6;            // the map, the dashboard, JS8
// The big view's rows kept before the tone waterfall's (a short window takes
// rows from the tone waterfall first): the dashboard's frame, two rows of
// filters, the summary (5) and its two charts (3 each).
const int kBigViewRows = 14;
const int kMaxStoredRows = 1000;          // a stored size beyond this is not believed
// The live constellation at the tone waterfall's right end (D74, spec 6o).
const int kToneIqColumns = 24;        // square on screen: twice the columns of its rows
const int kToneIqGap = 1;             // between the waterfall's scale and the box's title
const int kToneIqMinWaterfall = 60;   // columns the tone waterfall keeps beside it
const size_t kToneIqFrames = 8;       // frames kept as a trail
const double kToneIqLowHz = 100;      // the strongest tone is looked for above this
const double kToneIqRange = 1.6;      // half-width of the square (dots are ~1 from the centre)
const int kToneTitleColumns = 7;          // as the band waterfall's left margin (the spectrum's y labels)
const int kBarRows = 1;                   // a bar between two panes
// Its colours: the floor follows the rows' own noise (their 20th percentile,
// as the band waterfall's), moved as the WF floor slider is moved.
const double kNoisePercentile = 0.2;
const double kNoiseFollow = 0.05;         // per row: a calm floor
const double kFloorBelowNoiseDb = 3;
const size_t kMaxToneTimes = 1024;        // row times kept (more than any picture's rows)

// Converters (Offset mode, D56): none, custom (signed: < 0 an LNB), the
// usual HF upconverters, and the Ku LNB QO-100 receivers use.
const char* const kOffsetModes[] = {"None", "Custom", "SpyVerter (120 MHz)", "Ham It Up (125 MHz)", "LNB 9750 MHz (QO-100, Ku)"};
const double kOffsetMhz[] = {0, 0, 120, 125, -9750};
const int kOffsetModeCount = sizeof(kOffsetMhz) / sizeof(kOffsetMhz[0]);
const double kOffsetLowestMhz = -app::kMaxLnbHz / 1e6, kOffsetHighestMhz = app::kMaxUpconverterHz / 1e6;
const double kOffsetSameMhz = 1e-6;  // a saved offset is a preset's within this
int offsetModeFor(double mhz) {
    if (mhz == 0) return 0;
    for (int i = 2; i < kOffsetModeCount; ++i)
        if (std::fabs(mhz - kOffsetMhz[i]) < kOffsetSameMhz) return i;
    return 1;
}

std::string clientsText(int n) { return std::to_string(n) + (n == 1 ? " client" : " clients"); }

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof(b), f, v);
    return b;
}

std::string stepName(double s) {
    if (std::fabs(s - 8333.333333) < 1) return "8.33 kHz";
    return formatShort(s);
}

int modeIndex(dsp::Mode m) {
    for (int i = 0; i < kModeCount; ++i)
        if (kModes[i] == m) return i;
    return 0;
}

// Bandwidth slider range per mode: min, max, step (Hz).
void bandwidthRange(dsp::Mode m, double& lo, double& hi, double& step) {
    switch (m) {
        case dsp::Mode::WFM: lo = 50000; hi = 250000; step = 10000; break;
        case dsp::Mode::NFM: lo = 4000; hi = 30000; step = 500; break;
        case dsp::Mode::AM:
        case dsp::Mode::SAM: lo = 2000; hi = 20000; step = 500; break;
        case dsp::Mode::USB:
        case dsp::Mode::LSB: lo = 1000; hi = 4500; step = 100; break;
        case dsp::Mode::DSB: lo = 1000; hi = 20000; step = 500; break;
        case dsp::Mode::RAW: lo = 4000; hi = 40000; step = 1000; break;
        default: lo = 100; hi = 2000; step = 50; break;
    }
}


// Display > Trace color: "Theme" (index 0, the theme's accent, the
// default) or one of these for the spectrum's line (and its glow).
struct TraceColor {
    const char* name;
    std::uint8_t r, g, b;
};
const TraceColor kTraceColors[] = {{"Amber", 255, 176, 0},  {"Orange", 255, 128, 0}, {"Yellow", 255, 230, 0},
                                   {"Lime", 160, 255, 0},   {"Green", 0, 230, 90},   {"Cyan", 0, 220, 255},
                                   {"Blue", 70, 140, 255},  {"Violet", 170, 110, 255}, {"Rose", 255, 90, 160},
                                   {"Red", 255, 60, 60},    {"White", 235, 235, 235}};
const int kTraceColorCount = sizeof kTraceColors / sizeof kTraceColors[0];

// RTTY by hand (D39): the Shift and Speed choices (index 0 = Auto).
const double kRttyShifts[] = {0, 170, 200, 425, 450, 850};
const int kRttyShiftCount = sizeof kRttyShifts / sizeof kRttyShifts[0];
const double kRttyBauds[] = {0, 45.45, 50, 56.88, 74.2, 75, 100, 110, 150, 200, 300};
const int kRttyBaudCount = sizeof kRttyBauds / sizeof kRttyBauds[0];
const double kRttyMinHz = 50, kRttyMaxHz = 4000, kRttyMinShift = 20;  // as RttyDecoder::setManualTones
const int kDragColumns = 2;  // a press this close to a marker drags it

// The RTTY settings the Decoder section and the audio markers edit.
struct RttyTuning {
    bool manual = false;
    double mark = 1585, space = 1415;  // Hz (manual); mark may be below space (reversed)
    double shift = 0;                  // Auto: a fixed shift for the search (0 = any)
    double baud = 0;                   // 0 = found
    int polarity = 0;                  // 0 auto, 1 normal, 2 reverse
    bool lock = false;                 // Auto + lock: the dial follows the pair found (centred on 1500 Hz)
};

}  // namespace

// ==================================================================== Impl ==

struct Ui::Impl {
    Impl(Radio& r, const Options& o, Store& s);

    Radio& radio;
    Options options;
    Store& store;
    App app;

    // header
    SegmentDisplay freqText;  // the dial, as an old seven-segment LCD
    gfx::ui::Label infoLabel, clockLabel;
    RadioGroup modes;
    Button dataButton;   // DATA (USB-D): before the modes, as on a transceiver
    void setData(bool on);
    Led ledStereo, ledRds, ledSquelch, ledOverload, ledRecord, ledMute, ledScan, ledDecoder;
    Meter meter;
    Sparkline levelHistory;
    // main
    Plot spectrum;
    Waterfall waterfall;
    // the audio panel: the played sound's spectrum, waveform and levels
    Plot audioSpectrum, audioScope;
    int audioSpanTicks = 6;   // the sound's round grid divisions for its span (the tone waterfall's scale)
    LevelMeter audioLevels;  // L / R, dBFS
    // The decoder panel: one page per kind of output (Graphicx views).
    enum DecoderPage { PageText, PageStrip, PagePicture, PageServices, PageVara, PageSignals };
    bool decoderShown;
    DecoderPage decoderPage;
    TextView decText;            // text decoders
    SignalPanel decSignals;      // Bluetooth, GSM, LTE, 5G, pagers, satellite radio, TETRA, P25, DMR (D78)
    StripView decStrip;          // Hellschreiber
    RasterView decPicture;       // weather fax, SSTV
    unsigned pictureId;          // the picture being received (a new id = a new picture)
    Panel decServicesPanel;      // DAB / DRM: stations | text | slide
    // VARA HF: the timeline of what was heard, the decoded text, the
    // selected frame (constellation or tone trace) and the spectrogram (the
    // seed search while the seeds are being learned).
    Panel decVaraPanel;
    Timeline varaTimeline;
    Scatter varaIq;
    Plot varaTrace;
    gfx::ui::Label varaInfo;
    TextView varaText;           // what the VARA decoder reports (inside its framed panel)
    Heatmap varaSpectrum;
    BarChart varaSeeds;
    std::vector<int> varaSpanEvent;   // timeline span -> index in the view's events
    int varaSelected = -1;            // index in the view's events (-1: the latest frame)
    unsigned varaShownLooks = ~0u;
    bool varaSeedsSaved = false;
    void updateVara(const Theme& t);
    // ADS-B: the flight map, the aircraft table and the events, in place of
    // the spectrum and waterfall while the decoder runs (P toggles it).
    Panel adsbPanel;
    WorldView adsbWorld;                   // the flight map, flat or a globe (o)
    MapView& adsbMap = adsbWorld.map;
    Table adsbTable;
    TextView adsbLog;
    // The dashboard beside the map: one aircraft's card (the one picked,
    // else the nearest), the airspace in numbers, and what passes near the
    // receiver next.
    Panel adsbCardPanel, adsbCountsPanel, adsbComingPanel;
    BigText adsbCallsign;
    KeyValue adsbCard, adsbCounts;
    Table adsbComing;
    std::vector<std::uint32_t> adsbComingIcao;  // adsbComing.rows[i] -> address
    void selectAdsb(std::uint32_t icao, bool centre);
    void updateAdsbDashboard(const std::vector<dec::AdsbAircraft>& v, double now);
    bool adsbFull = true;                 // the ADS-B screen shown (else the usual one)
    bool adsbMapLoaded = false;
    bool adsbViewSet = false;             // the map was centred once (on the receiver or the traffic)
    std::uint32_t adsbSelected = 0;       // the aircraft picked (0: none)
    std::vector<std::uint32_t> adsbMarkerIcao;  // adsbMap.markers[i] -> address
    std::shared_ptr<const std::vector<dec::AdsbAircraft> > adsbShownTable;
    bool adsbScreen() const { return decoderShown && snap.decoderOn && snap.decoderKind == dec::Kind::Adsb && adsbFull; }
    // GNSS (p, D65): the sky, the signals, the position and the map in place
    // of the spectrum.  The bias-tee is turned on for the active antenna and
    // put back as it was at the stop (D63); what the receiver learnt goes to
    // gnss.ini every kStoreSeconds and at the stop (warm / hot starts).
    GnssPanel gnssPanel;
    bool gnssFull = true;
    int gnssBiasBefore = -1;              // the bias-tee before GNSS started (-1: GNSS not running)
    GnssLink gnssLink;
    bool gnssScreen() const { return decoderShown && snap.decoderOn && snap.decoderKind == dec::Kind::Gnss && gnssFull; }
    void updateGnss(const Theme& t);
    void startGnss(DecoderPlan& plan);
    void stopGnss();
    bool adsbWorldSet = false;             // the world shown while nothing is placed yet
    void loadAdsbMap();
    void setupWorld(WorldView& w, const char* key);
    WorldView* worldShown();
    void updateAdsb(const Theme& t);
    // JS8 (p): JS8Call's main window, read only: band activity (the text at
    // each offset), call activity (the stations heard) and the messages,
    // put together from their frames; a station picked shows its own.
    Panel js8Panel;
    Table js8Activity, js8Calls;
    TextView js8Messages;
    bool js8Full = true;
    std::string js8Call;          // the station picked (empty: every message)
    double js8At = -1e9;          // last refresh (pcNow)
    unsigned js8ShownTotal = ~0u; // messagesTotal shown in js8Messages
    std::string js8ShownCall;
    bool js8Screen() const { return decoderShown && snap.decoderOn && snap.decoderKind == dec::Kind::Js8 && js8Full; }
    void updateJs8();
    // The Observatory (D76, spec 6r): the receiver tours the bands while its
    // screen, or the emergency panel's crisis watch, is on; what the user
    // had (dial, mode, decoder, rate, mute) comes back afterwards.
    ObservatoryPanel obsPanel;
    obs::Observatory observatory;
    SignalBook book;
    SkyModel sky;
    bool obsShown = false, obsRunning = false;
    bool obsMoving = false;        // the tour itself is at the dial
    struct { RadioSettings radio; double rate; bool decoderOn; dec::Kind kind; } obsBefore;
    struct { double ppm, rate; } obsSet;  // what the tour set: given back only where still so
    double obsHeardAt = 0;
    void toggleObservatory();
    void startTour(bool crisis);
    void stopTour();
    void pauseTour();              // the user took the dial
    void obeyTour(const obs::Order& order);
    void endUserDecoder();
    void emergencyNoteTour(bool on);
    void updateObservatory(const Theme& t);
    void cycleObservatoryRegion();
    // The emergency panel (D61, spec 6p): the body's place while shown.
    // The session starts when it first opens and runs until quit: the log,
    // the received lines and the forms go on when the panel is left.
    bool emgShown = false;
    bool emgSession = false;
    bool emgFormOpen = false;      // the ICS-213 form in the big text's place
    Panel emgPanel, emgChannelsPanel, emgRxPanel;
    BigText emgClock, emgRec;
    BigText emgBig[kEmergencyBigLines];
    gfx::ui::Label emgInfo, emgRxStatus, emgKeys;
    Button emgRegion;              // the region: a click cycles it
    Button emgWatch;               // crisis watch: the tour, over the bands that matter
    gfx::ui::Label emgNet;         // the mobile and radio networks heard
    DataGrid emgAlerts;            // pages, calls, alarms
    unsigned long long emgAlertsSeen = 0, emgAlertsShown = 0;
    ListBox emgChannels;
    TextView emgLog;
    Form emgForm;
    emergency::Ics213 emgIcs;
    std::vector<emergency::Channel> emgList;  // the region's channels, as shown
    int emgListRegion = -1;                   // the region emgList was made for
    double emgListTop = -1;                   // ... and the receiver's top (Hz)
    size_t emgReachable = 0;                  // emgList's first rows the receiver tunes
    emergency::WrapScanner emgWrap;
    emergency::RateLimit emgForms{emergency::kMaxFormsPerWindow, emergency::kFormWindowSeconds};
    emergency::LineGatherer emgLines;
    std::string emgRx;             // received text for the big view (newest kEmergencyRxKeep bytes)
    bool emgLogFailed = false;     // said once
    void toggleEmergency();
    void openEmergency();
    void closeEmergency();
    void emergencyTune(int index);
    // text: as shown (printable); raw: the decoder's own bytes (the wrap checksum).
    void emergencyFeed(const std::string& text, const std::string& raw);
    bool ics213Edited() const;
    void emergencyLog(const std::string& tag, const std::string& text, bool good = true);
    void fillEmergency();
    void updateEmergency(const Theme& t);
    void openIcs213();
    void closeIcs213();
    void saveIcs213();
    void cycleEmergencyRegion();
    // ISDB-T / DVB-T2 TV (p): the picture, with the programme and the signal beside
    // it, in place of the spectrum and waterfall while the decoder runs.
    Panel tvPanel;
    ImageView tvPicture;
    gfx::ui::Label tvNoPicture;  // in the picture's place while there is none (why)
    gfx::ui::Label tvNow;
    // The radio's view with a TV decoder on (p): the picture small, beside
    // the decoder's text (as the FT8 map), so it is always in sight.
    Panel tvMiniPanel;
    ImageView tvMini;
    gfx::ui::Label tvMiniNote;
    Table tvSignal;
    Scatter tvIq;
    bool tvFull = true;                   // the TV screen shown (else the usual one)
    // The big panel's channel badge (D54, §6k): shown until tvBadgeUntil
    // (pcNow), from entering the big panel or a change of its text.
    TvBadge tvBadge;
    double tvBadgeUntil = 0;
    unsigned tvChosenId = 0;  // Space's last choice, and when
    double tvChosenAt = -1e9;
    static constexpr double kTvChoiceFreshSeconds = 2;
    bool tvWasScreen = false;
    bool tvBadgeOn() const { return tvScreen() && pcNow() < tvBadgeUntil && tvBadge.shown(); }
    void nextTvService();  // Space in the big panel
    std::shared_ptr<const dec::Decoder::VideoFrame> tvShownFrame;
    // A TV decoder (ISDB-T, DVB-T2, DATV) on, and its channels.
    bool tvOn() const { return snap.decoderOn && isTvKind(snap.decoderKind); }
    static bool isTvKind(dec::Kind k) { return dec::isTvKind(k); }
    // ISDB-T and DVB-T2 have a channel plan (the arrows step channels, n
    // scans them); DATV has none: the arrows tune and n scans as usual.
    bool tvChannels() const { return tvOn() && snap.decoderKind != dec::Kind::Datv; }
    const std::vector<dec::TvChannel>& tvChannelList() const {
        static const std::vector<dec::TvChannel> none;
        return snap.decoderKind == dec::Kind::Dvbt2 ? dec::dvbtChannels() : snap.decoderKind == dec::Kind::Isdbt ? dec::isdbtChannels() : none;
    }
    bool tvNear(double hz, dec::TvChannel& ch, double within = 150e3) const {
        return snap.decoderKind == dec::Kind::Dvbt2   ? dec::dvbtChannelNear(hz, ch, within)
               : snap.decoderKind == dec::Kind::Isdbt ? dec::isdbtChannelNear(hz, ch, within)
                                                      : false;
    }
    // The panel's names: "DVB-T2", "ISDB-T", "DATV".
    std::string tvStandard() const { return dec::kindTitle(snap.decoderKind); }
    bool tvScreen() const { return decoderShown && tvOn() && tvFull; }
    bool tvMiniOn() const { return decoderShown && tvOn() && !tvFull; }
    void updateTv(const Theme& t);
    // The TV channel scan (n with ISDB-T on): every channel, what was found.
    struct TvFound {
        double hz, mer;
        bool locked;
        std::string text;
    };
    std::vector<TvFound> tvFound;
    bool scanSawLock = false;
    void noteTvChannel();
    void finishTvScan();
    // Made simple for the user: a TV decoder opens on the channel that worked
    // last time (saved per standard), scans every channel by itself when the
    // one it opened on stays silent, and offers a receiver fast enough
    // (DVB-T2 on an RTL-SDR: the HackRF, if one is plugged in).
    std::string tvSavedHz;       // as in the store (written when it changes)
    static const char* tvChannelKey(dec::Kind k) {
        return k == dec::Kind::Dvbt2 ? "tv_channel_dvbt2" : k == dec::Kind::Datv ? "tv_channel_datv" : "tv_channel_isdbt";
    }
    void decoderRefused(dec::Kind kind, const std::string& reason);
    unsigned refusalsSeen = 0;  // snap.decoderRefusals already shown
    void tvTick();
    // The world map's lines (Natural Earth, built in), read once for both maps.
    std::vector<MapView::Line> worldLines;
    bool worldLoaded = false;
    std::string worldError;
    const std::vector<MapView::Line>& world();
    // FT8 / FT4: a small world map beside the decoded text, a marker on every
    // station heard with a locator (given or remembered) and a great-circle
    // line from the receiver to it (wheel or + / -: zoom, drag: pan).
    Panel ft8Panel;
    WorldView ft8World;
    MapView& ft8Map = ft8World.map;
    bool ft8ViewSet = false;
    double ft8MapAt = -1e9;                // when the markers were last made (pcNow)
    std::vector<Radio::HeardSpot> ft8Spots;  // ft8Map.markers[i] -> station
    std::string ft8SelectedCall;
    bool ft8MapOn() const {
        return decoderShown && snap.decoderOn && (snap.decoderKind == dec::Kind::Ft8 || snap.decoderKind == dec::Kind::Ft4);
    }
    void updateFt8Map(const Theme& t, bool force = false);
    // The FT8 / FT4 dashboard (p): under a strip of the spectrum and waterfall (the
    // decoder panel and its map below keep their size): every station heard,
    // filtered by distance, mode, band and time, sorted by the most heard
    // (or distance, signal, latest), with the distances and directions charted.
    Panel ftxDashPanel;
    Dropdown ftxDistance, ftxSort, ftxTop, ftxMode, ftxBand, ftxWindow;
    std::string ftxBandName;               // the band picked ("" = all)
    Table ftxTable;
    gfx::ui::Label ftxSummary;
    Panel ftxDistPanel, ftxDirPanel;
    BarChart ftxDistChart, ftxDirChart;
    bool ftxDashFull = false;
    double ftxDashAt = -1e9;
    bool ftxDashScreen() const { return ft8MapOn() && ftxDashFull && !ftxMapFull; }
    // The FT8 / FT4 map big (m), in the same place, under the same strip.
    bool ftxMapFull = false;
    bool ftxMapScreen() const { return ft8MapOn() && ftxMapFull; }
    // Weather fax / SSTV: the picture big (m), under the spectrum strip, in
    // place of the spectrum and waterfall (the decoder panel then hidden:
    // the same picture view moves up); s cycles Graphicx's pixel styles.
    bool pictureBig = false;
    bool pictureOn() const {
        return decoderShown && snap.decoderOn && (snap.decoderKind == dec::Kind::Fax || snap.decoderKind == dec::Kind::Sstv);
    }
    bool pictureScreen() const { return pictureOn() && pictureBig; }
    void cyclePictureStyle();
    void setupFtxDash();
    void updateFtxDash();
    ListBox decServices;
    TextView decServiceText;
    ImageView decSlide;
    unsigned slideService = 0;   // the station the slide (logo) belongs to (0: none chosen yet)
    bool slideIsLogo = true;     // the picture shown is the station's logo (a SlideShow picture replaces it)
    std::map<unsigned, Image> stationLogos;  // DAB SPI logos by station ID (the ensemble's, at most 64)
    std::vector<dec::Service> services;
    void setDecoderTitle(const std::string& title);
    void savePictureIfAny();
    gfx::ui::Label rdsLabel;
    // side
    Panel listPanel, controlsPanel;
    // Mouse-dragged bars (Graphicx Splitter): the side bar's lists over
    // Settings (on the lists' bottom border), JS8's band activity over its
    // messages.  Their places are kept in the store.
    Splitter sideSplit, js8Split;
    void restoreSplit(Splitter& s, const char* key, double fallback);
    // The tone waterfall (D58, §6o): FT8, FT4, JS8 and MTX's sound, 0 Hz to
    // the audio panel's span, its rows made by Radio at a fixed hop.  Normal
    // view: under the band waterfall, the audio panel under it, then the
    // decoder panel; big panel (FTx map / dashboard, JS8): at its bottom.
    Waterfall toneWaterfall;
    Scatter toneIq;                                      // D74: the live constellation
    std::deque<std::vector<Scatter::Point> > toneIqTrail;
    double tonePeakHz = 0;                               // the newest tone row's strongest tone
    std::vector<std::complex<float> > toneIqDots;
    bool toneIqFits() const { return toneIq.bounds.width > 0; }
    void updateToneIq();
    gfx::ui::Label toneTitle;
    std::deque<double> toneTimes;     // each row's time (true UTC), newest first
    dec::Kind toneKind = dec::Kind::Cw;
    bool toneWasOn = false;
    double toneSpan = 0;
    double toneNoise = 0, bandNoise = 0;
    bool haveToneNoise = false, haveBandNoise = false;
    long long toneSlot = 0;
    bool haveToneSlot = false;
    bool showTones = true;   // the toolbar's Tones button (y)
    bool showBandWaterfall = true;   // the toolbar's Waterfall button (Y): the band waterfall
    // Any decoder or none (the button on by default); not over the screens
    // that replace the radio's (ADS-B, TV, a big picture).
    bool toneOn() const { return showTones && !adsbScreen() && !tvScreen() && !pictureScreen(); }
    // FT8, FT4, JS8: the decoder panel's lines coloured by what they say.
    bool colourLines() const {
        return snap.decoderOn && (snap.decoderKind == dec::Kind::Ft8 || snap.decoderKind == dec::Kind::Ft4 || snap.decoderKind == dec::Kind::Js8);
    }
    bool bigTonePage() const { return ftxMapScreen() || ftxDashScreen() || js8Screen(); }
    bool toneNormal() const { return toneOn() && !bigTonePage(); }
    double toneSlotSeconds() const;   // 0: no slot lines
    Rgb decodeColour(DecodeClass c, const Theme& t) const;
    void updateToneRows(const Theme& t);
    void labelTone(const ToneDecode& d, Rgb colour);
    // Its bars.  Normal view (fractions, kept in the store after a drag):
    // bar 1 between the band view and the tone waterfall (the tone
    // waterfall's rows, kept), bar 2 above the decoder panel (its share,
    // kept; only the band view gives or takes rows, down to its least: the
    // tone waterfall and the audio panel keep theirs).
    // Big panel (sizes kept in rows: the fraction is set from the rows
    // before each layout and turned back into rows after a drag): the band
    // strip's lower edge, the tone waterfall's upper edge.
    Splitter toneBandSplit, toneDecSplit, stripSplit, bigToneSplit;
    // Tones off: the decoder panel's bar (one size with toneDecSplit's: a
    // drag on either moves both).
    Splitter todayDecSplit;
    // The big panel's sizes asked for (dragged, kept in the store) and the
    // sizes given (within what the window has room for; a small window does
    // not change what was asked for).
    int stripRows = kStripRows, bigToneRows = kDefaultBigToneRows;
    int stripRowsNow = 0, bigToneRowsNow = 0;
    double stripSet = -1, bigToneSet = -1;   // fractions as last set
    // Normal view: the tone waterfall's rows asked for (bar 1; < 0: none
    // kept yet, kDefaultToneShare of the first room it is given).
    int toneRows = -1, toneRowsNow = 0;
    double toneBandSet = -1;
    bool toneBarsMoved = false;   // a drag ended: save the sizes
    Layout rootLayout;            // measured before the bars are set
    // The audio panel under the tone waterfall: v, and room for it (a
    // small window drops it first, as the usual screen does).
    bool toneAudioFits = true;
    bool toneAudioShown() const { return showAudio && toneAudioFits; }
    // Tones off: room for the audio panel under the band view (18 rows).
    bool todayAudioRoom();
    // The strip carries the sound's spectrum in its right quarter in every
    // mode, Tones on or off (D61, D72): the DVB-T2 strip is the minimal view.
    bool stripAudio() const { return showAudio; }
    // The band view takes the strip's form (the sound on its right) when the
    // audio panel is not under it: Tones off, no room for it; Tones on, no
    // room for it under the tone waterfall (D72).
    bool bandSoundRight() { return showAudio && (toneNormal() ? !toneAudioFits : !todayAudioRoom()); }
    bool todayStripPage() const { return pictureScreen() || ftxMapScreen() || ftxDashScreen(); }
    void restoreRows(int& rows, const char* key, int fallback, int least);
    void syncToneBars();
    // The Settings panel (as SDR++'s side bar): Source, Radio, Display and
    // Recorder sections of one Graphicx Form.  The sliders and toggles of
    // the old Controls panel live in it; new options are bound variables
    // applied by applySetting() as soon as they change.
    Form settings;
    Button settingsCollapse, settingsExpand;  // [-] [+] on the Settings panel's top right: every section closed / open
    void setAllSections(bool open);
    bool settingsShown = false;     // narrow windows: the panel in place of the spectrum
    bool lastInputMouse = false;    // the last event was the mouse (App::eventFilter)
    std::vector<DeviceChoice> settingsDevices;
    std::vector<double> rateChoices;
    std::vector<double> spanChoices;  // a transceiver's scope widths (ICOM), in place of the rates
    int setSpan = 0;
    // Settings > ICOM radios: the profiles (icom.ini, 0600) and the one in
    // the fields.  The choices' lists are those of the last build.
    icom::Profiles icomProfiles;
    bool icomLoaded = false, icomBuilt = false, icomFresh = false, icomBuiltUsb = false;  // fresh: icomForm just loaded (nothing to collect)
    std::vector<icom::SerialPortInfo> icomSerials;
    std::vector<icom::AudioDevice> icomAudios;
    int icomSel = 0;          // "Radio profile": an index, or the last ("New radio")
    std::string icomEditing;  // the profile's saved name ("" = a new one)
    icom::Profile icomForm;   // the fields
    int icomLink = 0, icomRateIdx = 3, icomSerialIdx = 0, icomBaudIdx = 5, icomAudioIdx = 0, icomModelIdx = 0;
    std::string icomCivText;
    void icomToForm(int index);
    void icomCollect();
    bool icomFromForm(icom::Profile& p);
    void buildIcomSection();
    void icomSave(bool connect);
    void icomDelete();
    // Device > ICOM radios...: the list, one radio's actions, editing, all
    // through icom::ProfileStore (icom.ini).
    Menu icomMenu;
    Dialog icomAsk;
    std::vector<std::string> icomListed;  // icomMenu's rows: the profile names
    void icomReload();
    void icomConnect(const std::string& name);
    void icomAskDelete(const std::string& name, bool backToList);
    void openIcomRadios();
    void icomActions(const std::string& name);
    void icomEdit(const std::string& name);
    int setDevice = 0, setRate = 0, setDirect = 0, setPpm = 0, setOffsetMode = 0, setModeIdx = 0, setStep = 0, setDeemph = 1,
        setNr = 0, setRecType = 0;
    double setOffsetMhz = 0;
    bool setOffsetTuning = true, setRtlAgc = false, setIqCorr = true, setInvert = false, setHighPass = false, setLowPass = true,
         setRds = true, setHideSpike = true;
    // A receiver with gain stages (a HackRF, D35): its own rows.
    int setLna = 16, setVga = 24, setBaseband = 0;
    bool setAmp = false;
    std::string vgaLabel = "VGA gain", ampLabel = "Amp (+14 dB)";  // (an MSi2500: "IF gain", "Mixer (+19 dB)")
    std::vector<double> filterChoices;  // Hz; index 0 = automatic
    std::string settingsSourceId;       // the receiver the Source rows were built for
    int followedBand = -1, followedTab = -1;  // the Bands list follows the dial (the last band / tab seen)
    // RTTY by hand (D39): the settings, the panel's bound values, a drag.
    RttyTuning rtty;
    int setRttyTones = 0, setRttyMark = 1585, setRttySpace = 1415, setRttyShift = 0, setRttyBaud = 0, setRttyPolarity = 0;
    int rttyDrag = 0;  // 0 none, 1 space, 2 mark, 3 both
    double rttyDragFrom = 0, rttyDragMark = 0, rttyDragSpace = 0;
    std::string settingsDecoderKey;  // the decoder the Decoder section was built for
    // Every other decoder's controls (DecoderControls.h, D39): the values
    // set (saved as dec_*), the panel's bound fields, a marker being dragged.
    DecoderValues decValues;
    std::vector<DecoderControl> decControls;
    std::map<std::string, int> decChoiceIdx, decNumber;
    std::map<std::string, std::string> decTextValue, decLabelKey;  // (label -> key for the decoder shown)
    std::string decDragKey;
    double decDragOffset = 0;
    std::function<void(dec::Decoder&)> controlsSetup(dec::Kind kind) const;
    void applyDecoderValues();           // to the running decoder, its resets, the store
    void loadDecoderValues();
    // GNSS in Settings (R6q.20): the run's values (the command line's until
    // the field is edited), applying one while GNSS runs, antenna power.
    bool setGnssBias = false;
    std::string gnssNmeaTarget() const;
    std::string gnssOrbitFile() const;
    bool gnssSetsLocator() const;
    std::string gnssLocator() const;
    void applyGnssOption(const std::string& key);
    void applyGnssTexts(bool tell = true);        // [ Apply GNSS ]: the NMEA output and orbit file, if changed
    std::string gnssAppliedNmea, gnssAppliedEph;  // what the running GNSS uses
    void askGnssBias();
    void askBiasTee();                // D71: on only after the warning and Power on
    std::vector<DeviceChoice> shownDevices() const;
    std::function<void(dec::Decoder&)> rttySetup() const;
    void applyRtty();                 // to the running decoder, its resets, the store
    // Auto + lock: the pair the decoder found, centred on 1500 Hz by moving the dial
    // (so the dial reads the signal's frequency).  Called every frame.
    void rttyLock();
    double rttyLockSince = -1;        // when the pair was first seen off centre (s, -1 = not)
    double rttyLockErr = 0;           // by how much (Hz)
    double rttyLockLast = -1;         // the last move (s)
    bool rttyTones(double& mark, double& space) const;  // the tones shown (found or set)
    void loadRtty();
    std::string fmList = kDefaultList;  // the Frequency Manager's list being edited (D36)
    int setTrace = 1;                   // 0 Line (thin dots), 1 Shaded (a soft glow under it), 2 Filled, 3 ASCII (+ glow), 4 ASCII line, 5 Dots (a halftone of dots under it)
    // Frequency Manager (D36): the list being edited, its bookmarks.
    std::vector<std::string> fmListNames;
    int setFmList = 0, setFmDisplay = 0;  // display: 0 top, 1 bottom, 2 off
    bool setFmShown = true;
    ListBox fmBox;
    std::vector<size_t> fmRows;           // fmBox row -> store.memories index
    void fillFmBox();
    int fmSelected() const;               // store.memories index, -1 = none
    void fmAdd();
    void fmEdit();
    void fmRemove();
    void fmApply();
    void fmImport();
    void fmExport();
    void fmNewList();
    void fmRenameList();
    void fmDeleteList();
    // Band plan (D37).
    std::vector<BandPlan> plans;
    int setPlan = 0, setPlanPos = 0;      // position: 0 top, 1 bottom
    bool setPlanOn = true;
    // Display: theme and waterfall colours as choices (t / c cycle them).
    int setThemeIdx = 0, setMapIdx = 0;   // map: 0 = the theme's own
    bool settingsBuilt = false;
    std::map<std::string, bool> sectionFolds;  // sections the user opened or closed (kept across rebuilds)
    int setTraceColor = 0;              // 0 = the theme's (follows it), else kTraceColors[i - 1]
    void applyTraceColor() {
        if (spectrum.series.empty()) return;
        Plot::Series& line = spectrum.series[0];  // (only the line: peak hold, markers, theme untouched)
        line.useColor = setTraceColor > 0 && setTraceColor <= kTraceColorCount;
        if (line.useColor) {
            const TraceColor& c = kTraceColors[setTraceColor - 1];
            line.color = rgb(c.r, c.g, c.b);
        }
    }
    void applyTrace() {
        const Plot::Style st = setTrace == 0   ? Plot::Style::Line
                               : setTrace == 2 ? Plot::Style::Filled
                               : setTrace == 3 ? Plot::Style::Ascii
                               : setTrace == 4 ? Plot::Style::AsciiLine
                               : setTrace == 5 ? Plot::Style::Dots
                                               : Plot::Style::Shaded;
        spectrum.style = st;
        audioSpectrum.style = Plot::Style::Line;  // the sound's spectrum: always the thin line (Gustavo)
    }
    std::string recFolder = ".", recTemplate = "$t_$f_$h-$m-$s_$d-$M-$y";
    // The Settings panel's VARA section (options.vara as text and choices).
    std::string varaLevels, varaBandwidths, varaSeedsText, varaPhrases, varaLessons, varaSave;
    int varaReceiver = 2, varaThreads = 0;
    double varaWindow = 8;
    bool varaControl = true, varaRaw = false, varaBrief = false;
    void varaToForm();
    void applyVara(const std::string& label);
    // Decoding a recording from the panel (a thread of its own; its lines
    // are shown in the decoder panel as they come).
    std::thread varaFileThread;
    std::mutex varaFileMutex;
    std::string varaFileLines;
    bool varaFileBusy = false;
    void buildSettings();
    void syncSettings();
    void applySetting(const std::string& label);
    Tabs listTabs;
    ListBox list;
    Slider volume, squelch, gain, bandwidth, zoom, wfFloor, wfRange;
    Toggle autoGain, stereo, biasTee;
    // The control bar under the toolbar, at every width: the everyday
    // controls with clickable arrows (and the wheel), mirroring the sliders
    // and the keys (they call the same set() / tune()).
    SpinBox tuneSpin, stepSpin, filterSpin, volSpin, sqlSpin, gainSpin;
    Button matchButton;  // [match]: the step = the bandwidth
    Toggle muteToggle;
    Button tuneButton;  // the transceiver's ATU (ICOM), in the control bar
    int lastTuner_ = 0;
    void setupControlBar();
    void syncControlBar();
    StatusBar status;
    StatusBar ftxLegend;  // the big FT8 map's colours: SNR, dim = older
    int ftxLegendWidth = 0;
    // popups (message, ask and confirm are the App's own: app.message() ...)
    Dialog help;
    // the toolbar (every action, by mouse) and the header's background
    Toolbar toolbar;
    Panel headerBack;

    // state
    int stepIndex;
    std::vector<double> gainSteps;
    std::vector<std::string> themes;
    size_t themeIndex;
    std::vector<Colormap> maps;
    int mapIndex;              // -1 = the theme's
    double winLow, winHigh;    // Hz shown by the spectrum / waterfall
    unsigned lastSerial;
    bool autoFloor;
    int framesSinceStart;
    Snapshot snap;
    std::vector<float> wfHold; // peak of the frames since the last waterfall row
    unsigned wfPhase;
    std::vector<LogEntry> logCache;
    std::unique_ptr<dec::Decoder> probe;  // asked for the decoder's audio centre (tuning marker)
    // scan
    enum ScanKind { ScanOff, ScanBand, ScanMemories, ScanTv } scanKind;
    double scanLow, scanHigh, scanStep;
    size_t scanIndex;
    int scanDwell;             // frames left on this channel before judging
    int scanHold;              // frames of silence left before moving on
    bool scanStopped;          // a signal holds the scan here
    bool showMessageLater;     // first run: the welcome message once the screen exists
    dec::ClockCorrection clock;  // the corrected time (time signals), kept in clock.txt

    void build();
    void buildLayout();      // where everything goes (Graphicx layout tree)
    void registerActions();  // every command: keys, menus and toolbar (Graphicx actions)
    void update();
    void tune(double hz, bool snap = true);
    void setMode(dsp::Mode m);
    void syncControls();
    // The Device menu: the receivers on the bus now, then network ones.
    std::vector<DeviceChoice> deviceChoices;
    bool sawSourceDown = false;       // the receiver link, as last shown
    bool sawRateShort = false;        // a rate asked but not delivered (D59), as last said
    unsigned sawReconnects = 0;
    bool adviceShown = false;  // sayAdvice: shown for adviceFor
    std::string adviceFor;     // the receiver's name and id when last shown
    std::string adviceHeadline;  // its advice's headline, in the status bar
    void fillDeviceMenu(Menu& m);
    // The network (Server.h): this receiver shared, and the servers found.
    std::unique_ptr<SharedRadio> share;
    void toggleShare();
    DiscoveryListener discovery;
    Menu serversMenu;
    bool serversShown = false;
    double serversRefreshed = 0;
    std::vector<FoundServer> serversListed;  // serversMenu's rows (the first ones)
    void openServers();
    void refreshServers();
    void useSource(std::unique_ptr<Source> next, const std::string& what);
    void showMessage(const std::string& title, const std::string& text);
    void ask(const std::string& title, const std::string& label, const std::string& initial,
             std::function<void(const std::string&)> action, const std::string& hint = std::string());
    void toggleRecording();
    // The sound (or the baseband, iq) into folder; path = the file.
    bool startRecording(bool iq, const std::string& folder, std::string& path);
    void toggleTsRecording();
    // The tuning step: the list's, or the bandwidth itself after [match]
    // (until another step is chosen).
    double customStep = 0;
    int customStepAt = -1;  // the list index it replaced ([match] keeps the spin there)
    double step() const { return customStep > 0 && customStepAt == stepIndex ? customStep : kSteps[stepIndex]; }
    void setStepIndex(int i) {
        stepIndex = std::max(0, std::min(kStepCount - 1, i));
        customStep = 0;
    }
    void matchStep();  // step = the bandwidth
    // n steps from the dial on the step's grid: up from 1.333.600 with 1 kHz
    // is 1.334.000 (the next multiple above), down is 1.333.000.
    double stepped(int n) const;
    void passband(double& lo, double& hi) const;
    void fillList();
    double channelsTabHz = -1;  // the dial the decoder's channels tab was filled for
    // The side list's sixth tab, the decoder's channels (Channels.h): there while a decoder runs.
    void syncChannelsTab();
    std::string channelsTabFor;    // the decoder it lists ("" = no tab)
    bool selectChannelsTab = false;  // startDecoder(): show it
    void startDecoder(dec::Kind kind);
    void stopDecoder();
    void startScan(ScanKind kind);
    void stopScan();
    void scanStep_();
    void calibrate();
    void saveState();
    // Actions shared by keys, toolbar and mouse.
    void askFrequency();
    void openDecoderMenu();
    void saveMemory();
    void labelHere();
    void logHere();
    void showHelp();
    void savePicture(const Image& img, const std::string& kind);
    void setClock();
    // Band survey: FT8 on each band from 80 m to 10 m in turn, two slots
    // each, so the Heard list shows which bands are open.
    std::vector<double> surveyDials;
    size_t surveyIndex;
    double surveyNext;   // corrected time of the next move (0 = off)
    void toggleSurvey();
    void surveyStep();
    void snapshotPicture();
    // Clean-up filters, AUTO, the Signal Monitor, peak hold and alerts.
    void setFilter(int which);  // 0 blanker, 1 NR, 2 hum, 3 notch, 4 voice, 5 limiter, 6 all off
    void stepService(int dir);  // DAB / DRM: next / previous station
    void deleteSelected();      // Del: the selected memory or watched signal
    void startAuto();
    void autoStep();
    bool autoWaiting;          // AUTO is listening
    double autoDabUntil;       // AUTO picked DAB or VARA: it must confirm by then (else NFM / USB), 0 = no
    void monitorHere();
    void saveMonitorCsv();
    double monitorStart;       // Unix time of the monitor's first signal
    dsp::SpectrumExtras extras;
    bool peakHold, averaging, alerts;
    bool showAudio;            // the audio panel (v, View menu)
    AudioView audioNow;
    std::vector<double> audioAvg;  // the audio spectrum, smoothed (dB)
    void updateAudio();
    double audioSpan() const;  // Hz shown by the audio spectrum
    void setup();
    static double pcNow() {
        timeval tv;
        gettimeofday(&tv, 0);
        return tv.tv_sec + tv.tv_usec * 1e-6;
    }
    // A short notice in the status bar (Graphicx notices).
    void say(const std::string& text) { app.notify(text, 5); }
    // The receiver's own warning (D73), held longer than a notice: once
    // for each receiver used (at start, after a switch by any path, after
    // it comes back from a reconnect).
    void sayAdvice() {
        const std::string id = radio.sourceName() + '\n' + radio.sourceId();
        if (adviceShown && id == adviceFor) return;
        adviceShown = true;
        adviceFor = id;
        const std::string a = radio.sourceAdvice();
        adviceHeadline = a.substr(0, a.find(": "));
        if (!a.empty()) app.notify(a, kAdviceSeconds, Tone::Warn);
    }
};

Ui::Impl::Impl(Radio& r, const Options& o, Store& s)
    : radio(r),
      options(o),
      store(s),
      app(theme(o.theme)),
      ledStereo("ST"),
      ledRds("RDS"),
      ledSquelch("SQL"),
      ledOverload("OVL"),
      ledRecord("REC"),
      ledMute("MUTE"),
      ledScan("SCAN"),
      ledDecoder("DEC"),
      listPanel(""),
      controlsPanel("Settings"),
      volume("Volume", 0, 200, 80),
      squelch("Squelch", -120, 0, -120),
      gain("RF gain", 0, 1, 0),
      bandwidth("Filter", 1000, 250000, 150000),
      zoom("Zoom", 0, 5, 0),
      wfFloor("WF floor", -140, -20, -90),
      wfRange("WF range", 10, 100, 50),
      autoGain("Auto gain", true),
      stereo("Stereo", true),
      biasTee("Bias-T", false),
      stepIndex(14),
      themeIndex(0),
      mapIndex(-1),
      winLow(0),
      winHigh(1),
      lastSerial(0),
      autoFloor(true),
      framesSinceStart(0),
      wfPhase(0),
      scanKind(ScanOff),
      scanLow(0),
      scanHigh(0),
      scanStep(0),
      scanIndex(0),
      scanDwell(0),
      scanHold(0),
      scanStopped(false),
      showMessageLater(false),
      surveyIndex(0),
      surveyNext(0),
      autoWaiting(false),
      autoDabUntil(0),
      monitorStart(0),
      peakHold(false),
      averaging(false),
      alerts(false),
      showAudio(true) {
    decoderShown = false;
    decoderPage = PageText;
    pictureId = ~0u;
    themes = themeNames();
    for (size_t i = 0; i < themes.size(); ++i)
        if (themes[i] == o.theme) themeIndex = i;
    maps = allColormaps();
    Colormap m;
    if (!o.colormap.empty() && parseColormap(o.colormap, m))
        for (size_t i = 0; i < maps.size(); ++i)
            if (maps[i] == m) mapIndex = static_cast<int>(i);
    app.setColorMode(o.trueColor ? ColorMode::TrueColor : ColorMode::Palette256);
    app.autoFocus = false;
    gainSteps = radio.gains();
    // The step: the saved one, else one that suits the band we start in.
    const Band* b = bandAt(radio.settings().frequency);
    if (b)
        for (int i = 0; i < kStepCount; ++i)
            if (std::fabs(kSteps[i] - b->step) < 1) stepIndex = i;
    if (store.has("step")) stepIndex = store.getInt("step", 0, kStepCount - 1, stepIndex);
    if (store.getNumber("step_match", 0) >= 1) {  // a [match]ed step
        customStep = store.getNumber("step_match", 0);
        customStepAt = stepIndex;
    }
    if (store.has("zoom")) zoom.set(store.getNumber("zoom", 0));            // (set() clamps to the slider's range)
    if (store.has("wf_range")) wfRange.set(store.getNumber("wf_range", 50));
    showAudio = store.get("audio_panel", "1") == "1";
    radio.setHideCentreSpike(store.get("hide_centre_spike", "1") == "1");
}

void Ui::Impl::passband(double& lo, double& hi) const {
    RadioSettings s = radio.settings();
    double bw = s.bandwidth > 0 ? s.bandwidth : dsp::defaultBandwidth(s.mode);
    // Where the receiver really is: a transceiver demodulates at its own dial
    // (the decoder's shift moves only an SDR's receiver).
    double f = radio.transceiver() ? s.frequency : s.frequency - s.decoderShift;
    if (s.mode == dsp::Mode::USB) {
        lo = f;
        hi = f + bw;
    } else if (s.mode == dsp::Mode::LSB) {
        lo = f - bw;
        hi = f;
    } else {
        lo = f - bw / 2;
        hi = f + bw / 2;
    }
}

double Ui::Impl::stepped(int n) const {
    const double f = radio.settings().frequency, s = step();
    const double k = n > 0 ? std::floor(f / s + 1e-6) + n : std::ceil(f / s - 1e-6) + n;
    return k * s;
}

void Ui::Impl::matchStep() {
    const RadioSettings s = radio.settings();
    const double bw = s.bandwidth > 0 ? s.bandwidth : dsp::defaultBandwidth(s.mode);
    if (!(bw >= 1)) return;
    int best = 0;
    for (int i = 1; i < kStepCount; ++i)
        if (std::fabs(std::log(kSteps[i] / bw)) < std::fabs(std::log(kSteps[best] / bw))) best = i;
    stepIndex = best;
    customStepAt = best;
    customStep = std::floor(bw + 0.5);
    say("step " + formatShort(customStep) + ", the bandwidth");
}

void Ui::Impl::tune(double hz, bool snapToStep) {
    pauseTour();
    if (snapToStep) {
        double s = step();
        hz = std::floor(hz / s + 0.5) * s;
    }
    radio.tune(hz);
    const Band* b = bandAt(radio.settings().frequency);
    if (b) store.bandMemory[b->name] = radio.settings().frequency;
}

void Ui::Impl::setMode(dsp::Mode m) {
    pauseTour();
    radio.setMode(m);
    modes.selected = modeIndex(m);
    syncControls();
}

void Ui::Impl::setData(bool on) {
    radio.setDataMode(on);
    store.set("data_mode", on ? "1" : "0");
    dataButton.active = on;
    say(on ? "DATA on: the sound as it is for a digital mode (filters bypassed, SSB 3 kHz; a transceiver in USB-D)"
           : "DATA off");
}

void Ui::Impl::syncControls() {
    RadioSettings s = radio.settings();
    double lo, hi, st;
    bandwidthRange(s.mode, lo, hi, st);
    bandwidth.min = lo;
    bandwidth.max = hi;
    bandwidth.step = st;
    bandwidth.value = s.bandwidth > 0 ? s.bandwidth : dsp::defaultBandwidth(s.mode);
    modes.selected = modeIndex(s.mode);
    volume.value = s.volume * 100;
    squelch.value = s.squelchDb < -120 ? -120 : s.squelchDb;
    const double gainNow = radio.currentGainDb();
    autoGain.checked = isAutoGain(gainNow);
    if (!isAutoGain(gainNow) && !gainSteps.empty()) {
        size_t best = 0;
        for (size_t i = 0; i < gainSteps.size(); ++i)
            if (std::fabs(gainSteps[i] - gainNow) < std::fabs(gainSteps[best] - gainNow)) best = i;
        gain.value = static_cast<double>(best);
    }
    stereo.checked = s.stereo;
    stereo.enabled = s.mode == dsp::Mode::WFM;
    biasTee.checked = s.biasTee;
}

void Ui::Impl::showMessage(const std::string& title, const std::string& text) { app.message(title, text); }

void Ui::Impl::ask(const std::string& title, const std::string& label, const std::string& initial,
                   std::function<void(const std::string&)> action, const std::string& hint) {
    app.ask(title, label, initial, action, hint);
}

// Record (R, the toolbar, the Settings panel's Recorder): the sound as WAV
// or the baseband as .cu8, into the Recorder's folder, named from its
// template (SafeText recordingName: one safe file-name component, numbered
// rather than over another file).
void Ui::Impl::toggleRecording() {
    if (radio.recording() || radio.basebandRecording()) {
        const bool iq = radio.basebandRecording();
        radio.stopRecording();
        radio.stopBasebandRecording();
        say(iq ? "baseband recording stopped" : "recording stopped");
        return;
    }
    std::string path;
    startRecording(setRecType == 1, recFolder.empty() ? std::string(".") : recFolder, path);
}

bool Ui::Impl::startRecording(bool iq, const std::string& folder, std::string& path) {
    if (!isDirectory(folder)) {
        showMessage("Recording", "The Recorder's folder \"" + printable(folder, false, 120) +
                                     "\" is not a folder that exists (Settings, Recorder).");
        return false;
    }
    std::time_t now = std::time(0);
    std::tm local;
    std::memset(&local, 0, sizeof local);
    localtime_r(&now, &local);
    const std::string base = folder + "/" + recordingName(recTemplate, iq ? "baseband" : "audio", radio.settings().frequency, local);
    std::string error;
    const bool ok = iq ? radio.startBasebandRecording(base, error, true, &path) : radio.startRecording(base, error, true, &path);
    if (!ok) showMessage("Recording", error);
    else say(std::string(iq ? "recording the baseband to " : "recording to ") + printable(path, false, 160));
    return ok;
}

// Record TS (View menu, ISDB-T / DVB-T2): the whole multiplex as the
// decoder delivers it, into the Recorder's folder as a numbered .ts file.
void Ui::Impl::toggleTsRecording() {
    if (radio.tsRecording()) {
        radio.stopTsRecording();
        say(fmt("transport stream recording stopped (%.1f MB)", radio.tsRecordedMegabytes()));
        return;
    }
    if (!tvOn()) return;
    const std::string folder = recFolder.empty() ? std::string(".") : recFolder;
    if (!isDirectory(folder)) {
        showMessage("Record TS", "The Recorder's folder \"" + printable(folder, false, 120) +
                                     "\" is not a folder that exists (Settings, Recorder).");
        return;
    }
    std::time_t now = std::time(0);
    std::tm local;
    std::memset(&local, 0, sizeof local);
    localtime_r(&now, &local);
    const std::string base = folder + "/" + recordingName(recTemplate, "ts", radio.settings().frequency, local);
    std::string error, path;
    if (!radio.startTsRecording(base, error, true, &path)) showMessage("Record TS", error);
    else say("recording the transport stream to " + printable(path, false, 160));
}

// ------------------------------------------------------- decoders, scan, cal --

void Ui::Impl::startDecoder(dec::Kind kind) {
    pauseTour();
    if (radio.tsRecording()) toggleTsRecording();  // (a recording belongs to one multiplex)
    if (kind != dec::Kind::Gnss && gnssBiasBefore >= 0) stopGnss();  // (GNSS to another decoder: its bias-tee back, gnss.ini saved, NMEA closed)
    // Each decoder listens in the mode it needs; the dial stays where it is
    // (the spectrum marks where the signal should sit: dial + the decoder's
    // audio centre).
    DecoderPlan plan = planDecoder(kind, radio.settings().frequency);
    if (radio.settings().mode != plan.mode) setMode(plan.mode);
    if (plan.bandwidth > 0) radio.setBandwidth(plan.bandwidth);
    radio.setDecoderShift(plan.shift);  // the dial shows the signal's frequency
    radio.setCenterOnDial(plan.centerOnDial);
    syncControls();
    if (kind == dec::Kind::Vara) plan.setup = varaSetup(options.vara, Store::directory());
    {  // the hand settings (D39) after the plan's
        const std::function<void(dec::Decoder&)> first = plan.setup,
                                                  mine = kind == dec::Kind::Rtty ? rttySetup() : controlsSetup(kind);
        plan.setup = [first, mine](dec::Decoder& d) {
            if (first) first(d);
            mine(d);
        };
    }
    if (kind == dec::Kind::Gnss) startGnss(plan);
    radio.setDecoder(true, kind, plan.setup);
    savePictureIfAny();
    varaSelected = -1;
    varaShownLooks = ~0u;
    decText.clear();
    if (SignalPanel::handles(kind)) decSignals.start(kind);
    varaText.clear();
    decStrip.clear();
    decPicture.clear();
    pictureId = ~0u;
    decServiceText.clear();
    decSlide.image = Image();
    slideService = 0;
    slideIsLogo = true;
    stationLogos.clear();
    services.clear();
    decoderPage = kind == dec::Kind::Hell ? PageStrip
                  : kind == dec::Kind::Fax || kind == dec::Kind::Sstv ? PagePicture
                  : kind == dec::Kind::Dab || kind == dec::Kind::Drm || kind == dec::Kind::Isdbt || kind == dec::Kind::Dvbt2 ? PageServices
                  : kind == dec::Kind::Vara                          ? PageVara
                  : SignalPanel::handles(kind)                       ? PageSignals
                                                                     : PageText;
    if (kind == dec::Kind::Fax || kind == dec::Kind::Sstv) pictureBig = store.get("picture_big", "0") == "1";
    if (kind == dec::Kind::Ft8 || kind == dec::Kind::Ft4) {
        ft8ViewSet = false;
        ft8MapAt = -1e9;
        ft8SelectedCall.clear();
        if (ft8Map.lines().empty()) ft8Map.setLines(world());
        ftxDashFull = store.get("ftx_dash", "0") == "1";
        ftxMapFull = store.get("ftx_map", "0") == "1";
        ftxDashAt = -1e9;
    }
    if (kind == dec::Kind::Js8) {
        js8Full = store.get("js8_screen", "1") == "1";
        js8Call.clear();
        js8Activity.rows.clear();
        js8Calls.rows.clear();
        js8Calls.selected = -1;
        js8Messages.clear();
        js8ShownTotal = ~0u;
        js8At = -1e9;
    }
    if (kind == dec::Kind::Adsb) {
        // (the receiver's rate: the decoder's input, D48-D49, Radio::applyDecoderInput)
        adsbFull = store.get("adsb_map", "1") == "1";
        adsbViewSet = adsbWorldSet = false;
        adsbSelected = 0;
        adsbShownTable.reset();
        adsbMap.markers.clear();
        adsbMarkerIcao.clear();
        adsbTable.rows.clear();
        adsbLog.clear();
        loadAdsbMap();
    }
    if (kind == dec::Kind::Isdbt) {
        tvFull = store.get("tv_screen", "1") == "1";
        tvShownFrame.reset();
        tvPicture.image = Image();
        tvMini.image = Image();
        tvIq.points.clear();
        // On a channel or near one: that one; else the one that worked last
        // time; else channel 14.
        dec::TvChannel ch;
        const double saved = std::atof(store.get(tvChannelKey(kind), "").c_str());
        if (!dec::isdbtChannelNear(radio.settings().frequency, ch, 1e3) && !dec::isdbtChannelNear(radio.settings().frequency, ch, 3e6) &&
            !(saved > 0 && dec::isdbtChannelNear(saved, ch, 1e3)))
            ch = dec::isdbtChannels()[7];  // (outside the TV bands: channel 14)
        if (std::fabs(ch.hz - radio.settings().frequency) > 1e3) tune(ch.hz, false);
    }
    if (kind == dec::Kind::Dvbt2) {
        tvFull = store.get("tv_screen", "1") == "1";
        tvShownFrame.reset();
        tvPicture.image = Image();
        tvMini.image = Image();
        tvIq.points.clear();
        dec::TvChannel ch;
        const double saved = std::atof(store.get(tvChannelKey(kind), "").c_str());
        if (!dec::dvbtChannelNear(radio.settings().frequency, ch, 1e3) && !dec::dvbtChannelNear(radio.settings().frequency, ch, 4e6) &&
            !(saved > 0 && dec::dvbtChannelNear(saved, ch, 1e3)))
            ch = dec::dvbtChannels()[8];  // (outside the TV bands: channel 21, 474 MHz)
        if (std::fabs(ch.hz - radio.settings().frequency) > 1e3) tune(ch.hz, false);
    }
    if (kind == dec::Kind::Datv) {  // (no channel plan: it stays where it is tuned)
        tvFull = store.get("tv_screen", "1") == "1";
        tvShownFrame.reset();
        tvPicture.image = Image();
        tvMini.image = Image();
        tvIq.points.clear();
    }
    if (isTvKind(kind)) {
        tvSavedHz = store.get(tvChannelKey(kind), "");
    }
    if (kind == dec::Kind::Dab && !dabChannelAt(radio.settings().frequency)) {
        // As the browser version: DAB opens on a channel (the nearest one).
        tune(dabNearest(radio.settings().frequency).hz, false);
    }
    decoderShown = true;
    store.set("decoder", dec::kindName(kind));
    selectChannelsTab = true;
    app.relayout();
}

// A decoder this receiver cannot feed (D49: Radio refused it): why, and a
// receiver that can, if one is plugged in (asked), else what is needed.
// The receivers to offer.  findDevices off (the interface tests, the
// screenshots): no USB receiver listed but the one in use, whatever is plugged in.
std::vector<DeviceChoice> Ui::Impl::shownDevices() const {
    std::vector<DeviceChoice> v = availableDevices(radio.sourceId(), radio.sourceName());
    if (options.findDevices) return v;
    std::vector<DeviceChoice> shown;
    for (size_t i = 0; i < v.size(); ++i) {
        const bool usb = v[i].kind == DeviceChoice::Rtl || v[i].kind == DeviceChoice::HackRf || v[i].kind == DeviceChoice::Msi;
        if (!usb || v[i].id == radio.sourceId()) shown.push_back(v[i]);
    }
    return shown;
}

void Ui::Impl::decoderRefused(dec::Kind kind, const std::string& reason) {
    if (decoderShown) stopDecoder();  // (the Radio did not start it: the panel closes too)
    const dec::InputSpec in = dec::inputFor(kind, radio.settings().frequency);
    const double need = in.bandwidthHz * dec::kInputGuard;
    const std::vector<DeviceChoice> found = options.findDevices ? availableDevices() : std::vector<DeviceChoice>();
    for (size_t i = 0; i < found.size(); ++i) {
        const DeviceChoice c = found[i];
        const double top = c.kind == DeviceChoice::HackRf ? 20e6 : c.kind == DeviceChoice::Msi ? 10e6 : c.kind == DeviceChoice::Rtl ? 3.2e6 : 0;
        if (top < need || c.id == radio.sourceId()) continue;
        const double rate = std::max(in.rate, std::ceil(need));
        app.confirm(std::string(dec::kindTitle(kind)), printable(reason, false, 200) + " The " + printable(c.label, false, 80) + " can: use it?",
                    [this, c, kind, rate]() {
                        useSource(makeSource(c, rate, radio.settings().frequency), c.label);
                        startDecoder(kind);
                    },
                    "Use it", "Not now");
        return;
    }
    showMessage(std::string(dec::kindTitle(kind)), printable(reason, false, 200) +
                                                      " Plug in a faster receiver (a HackRF One reaches 20 MS/s, an MSi 10) and choose it in "
                                                      "Device, or use a TUIRadio server with one over a wired network.");
}

// Every frame with a TV decoder on: remember the channel that locks.  A
// silent channel never starts a scan by itself: only n (or Scan) does.
void Ui::Impl::tvTick() {
    if (!tvOn()) return;
    const double hz = radio.settings().frequency;
    if (snap.decoder.locked && scanKind == ScanOff) {
        const std::string now = fmt("%.0f", hz);
        if (now != tvSavedHz) {
            tvSavedHz = now;
            store.set(tvChannelKey(snap.decoderKind), now);
        }
    }
}

void Ui::Impl::stopDecoder() {
    pauseTour();
    if (gnssBiasBefore >= 0) stopGnss();
    if (radio.tsRecording()) toggleTsRecording();
    radio.setCenterOnDial(false);
    savePictureIfAny();
    radio.setDecoder(false);
    radio.setDecoderShift(0);
    decoderShown = false;
    store.set("decoder", "");
    app.relayout();
}

void Ui::Impl::startScan(ScanKind kind) {
    pauseTour();
    if (kind == ScanMemories && store.memories.empty()) {
        showMessage("Scan", "There are no memories to scan yet: M saves the frequency you are on.");
        return;
    }
    if (kind == ScanBand) {
        const Band* b = bandAt(radio.settings().frequency);
        if (!b || b->high - b->low < step()) {
            showMessage("Scan", "Tune into a band first (b opens the band list): n scans the band you are in, in steps of its channel spacing.");
            return;
        }
        scanLow = b->low;
        scanHigh = b->high;
        scanStep = b->step;
        scanIndex = static_cast<size_t>(std::max(0.0, std::floor((radio.settings().frequency - scanLow) / scanStep + 0.5)));
    } else {
        scanIndex = 0;
    }
    if (kind == ScanTv) {
        scanIndex = static_cast<size_t>(-1);  // (the step goes to the first channel)
        tvFound.clear();
        decServiceText.append("Scanning the TV channels (2 s each, longer where there is a signal)\n");
    }
    scanKind = kind;
    scanSawLock = false;
    scanStopped = false;
    scanDwell = 0;
    scanHold = 0;
    scanStep_();
}

void Ui::Impl::stopScan() { scanKind = ScanOff; }

// Moves the scan to the next channel.
void Ui::Impl::scanStep_() {
    if (scanKind == ScanBand) {
        size_t count = static_cast<size_t>((scanHigh - scanLow) / scanStep) + 1;
        scanIndex = (scanIndex + 1) % count;
        radio.tune(scanLow + scanIndex * scanStep);
    } else if (scanKind == ScanMemories) {
        scanIndex = (scanIndex + 1) % store.memories.size();
        const Memory& m = store.memories[scanIndex];
        if (radio.settings().mode != m.mode) setMode(m.mode);
        radio.tune(m.hz);
        if (m.bandwidth > 0) radio.setBandwidth(m.bandwidth);
    }
    if (scanKind == ScanTv) {
        const std::vector<dec::TvChannel>& c = tvChannelList();
        if (scanIndex + 1 >= c.size() && scanIndex != static_cast<size_t>(-1)) {
            finishTvScan();
            return;
        }
        ++scanIndex;
        tune(c[scanIndex].hz, false);
        scanDwell = 60;  // 2 s: the guard search, then a TMCC frame
        return;
    }
    scanDwell = 6;  // 0.2 s at 30 frames a second
}

// The TV scan's verdict on the channel it is on.
void Ui::Impl::noteTvChannel() {
    const std::vector<dec::TvChannel>& c = tvChannelList();
    if (scanIndex >= c.size()) return;
    std::shared_ptr<const dec::TvInfo> info = radio.tvInfo();
    TvFound f;
    f.hz = c[scanIndex].hz;
    f.locked = snap.decoder.locked;
    f.mer = snap.decoder.snrDb;
    f.text = fmt("TV %.0f (", static_cast<double>(c[scanIndex].number)) + formatShort(f.hz) + "Hz): ";
    if (f.locked) {
        std::string name = info ? info->network : std::string();
        if (info && !info->serviceName.empty()) name += (name.empty() ? "" : " / ") + info->serviceName;
        f.text += (name.empty() ? std::string(snap.decoderKind == dec::Kind::Dvbt2 ? "DVB-T2" : "one-seg") : name) + fmt(", MER %.1f dB", f.mer);
    } else {
        f.text += "a signal, not decoded";
    }
    tvFound.push_back(f);
    decServiceText.append("  " + f.text + "\n");
}

void Ui::Impl::finishTvScan() {
    stopScan();
    int best = -1;
    for (size_t i = 0; i < tvFound.size(); ++i)
        if (tvFound[i].locked && (best < 0 || tvFound[i].mer > tvFound[static_cast<size_t>(best)].mer)) best = static_cast<int>(i);
    decServiceText.append(fmt("TV scan done: %.0f channels with a signal", static_cast<double>(tvFound.size())) +
                          (best >= 0 ? "; tuned to the best, " + tvFound[static_cast<size_t>(best)].text : std::string()) + "\n");
    if (best >= 0) {
        tune(tvFound[static_cast<size_t>(best)].hz, false);
    } else {
        decServiceText.append(std::string("No TV channel decoded. Is a UHF TV antenna connected? (") +
                              (snap.decoderKind == dec::Kind::Dvbt2 ? "470-790 MHz" : "470-806 MHz") +
                              "; an FM or VHF antenna hears little there.)\n");
    }
    say(fmt("TV scan: %.0f channels found", static_cast<double>(tvFound.size())));
}

void Ui::Impl::calibrate() {
    RadioSettings s = radio.settings();
    if (s.mode != dsp::Mode::WFM && s.mode != dsp::Mode::NFM && s.mode != dsp::Mode::SAM) {
        showMessage("Calibrate",
                    "Tune exactly to a station whose frequency you know (an FM broadcaster in WFM, a time signal "
                    "or AM broadcaster in SAM), wait a few seconds, then press K.");
        return;
    }
    if (std::isnan(snap.carrierHz) || snap.channelDbfs - snap.noiseDbfs < 10) {
        showMessage("Calibrate", "No steady carrier here (the signal must be at least 10 dB over the noise).");
        return;
    }
    double errorPpm = -snap.carrierHz / s.frequency * 1e6;
    double proposed = s.ppm + errorPpm;
    app.confirm("Calibrate",
                "The carrier is " + fmt("%+.1f Hz", snap.carrierHz) + " from " + formatShort(s.frequency) + ": the stick is off by " +
                    fmt("%+.2f ppm", errorPpm) + ".\nCorrection now " + fmt("%+.2f ppm", s.ppm) + ", new " +
                    fmt("%+.2f ppm", proposed) + " (kept for next time).",
                [this, proposed]() {
                    radio.setPpm(proposed);
                    store.setNumber("ppm", proposed);
                    radio.resetDecoder();
                },
                "Apply", "Cancel");
}

// ----------------------------------------------------------------- actions --

void Ui::Impl::askFrequency() {
    // (starts with the dial as shown, 1.840.000 = Hz with the group dots, to edit)
    app.ask("Frequency", "MHz / kHz / Hz:", formatFrequency(radio.settings().frequency), [this](const std::string& text) {
        double hz;
        if (!parseFrequency(text, hz)) return;
        stopScan();
        const Band* band = bandAt(hz);
        if (band && band->mode != radio.settings().mode && (band->name == "FM broadcast" || band->name == "Airband"))
            setMode(band->mode);
        tune(hz, false);
    }, "e.g. 100.3  7074k  145.8M   Enter tunes, Esc cancels", [](const std::string& text) {
        double hz;
        return parseFrequency(text, hz) ? std::string() : "not a frequency: " + text;
    });
}

// The decoder menu opens under its toolbar button (also from d and the
// decoder panel's title).
void Ui::Impl::openDecoderMenu() { toolbar.activate(kToolbarDecoder); }

// ----------------------------------------------------------------- devices --

void Ui::Impl::fillDeviceMenu(Menu& m) {
    deviceChoices = shownDevices();  // (scanned each time the menu opens: plugged in or out since)
    const std::string current = radio.sourceId();
    m.items.clear();
    for (size_t i = 0; i < deviceChoices.size(); ++i)
        m.addItem(deviceChoices[i].label, std::string(), deviceChoices[i].id == current);
    m.addSeparator();
    m.addItem("rtl_tcp server...");
    m.addItem("SDRconnect (SDRplay)...");
    m.addItem("ICOM radios...", "add, edit, connect, delete");
    m.addSeparator();
    m.addItem("Network servers...", "found on the network");
    m.addItem("Share this receiver on the network",
              share && share->running() ? ":" + std::to_string(share->port()) + ", " + clientsText(share->clients()) : std::string(),
              share && share->running());
    const size_t n = deviceChoices.size();
    m.onPick = [this, n](int pick) {
        if (pick < 0) return;
        const size_t i = static_cast<size_t>(pick);
        if (i < n) {
            const DeviceChoice c = deviceChoices[i];
            if (c.id == radio.sourceId()) return;  // (already on it)
            useSource(makeSource(c, snap.sampleRate > 0 ? snap.sampleRate : 2048000, radio.settings().frequency), c.label);
        } else if (i == n + 1) {
            ask("rtl_tcp server", "Host:port", "localhost:1234", [this](const std::string& text) {
                if (!text.empty()) useSource(makeTcpSource(text), "rtl_tcp " + printable(text));
            });
        } else if (i == n + 2) {
            ask("SDRconnect", "Host:port", "localhost:5454", [this](const std::string& text) {
                if (!text.empty()) useSource(makeSdrConnectSource(text), "SDRconnect " + printable(text));
            });
        } else if (i == n + 3) {
            openIcomRadios();
        } else if (i == n + 5) {
            openServers();
        } else if (i == n + 6) {
            toggleShare();
        }
    };
}

void Ui::Impl::toggleShare() {
    if (share && share->running()) {
        share->stop();
        store.set("share", "0");
        say("no longer shared on the network");
        return;
    }
    if (!share) share.reset(new SharedRadio(radio));
    std::string error;
    const int port = store.getInt("server_port", 1, 65535, kServerPort), clients = store.getInt("server_clients", 1, 32, 4);
    if (!share->start(port, clients, store.get("server_name"), store.get("server_bind"), options.serverBiasTee, error)) {
        showMessage("Share this receiver", printable(error) + "\n\n(the port is set by server_port in settings.ini)");
        return;
    }
    store.set("share", "1");  // (shared again at the next start)
    if (!error.empty()) showMessage("Share this receiver", printable(error));
    say("shared on the network: port " + std::to_string(port) + ", found by Device > Network servers on the other computers");
}

// The servers the network announces (every 2 s), in a list to pick from; refreshed while open.
void Ui::Impl::openServers() {
    std::string error;
    if (!discovery.running() && !discovery.start(error)) {
        showMessage("Network servers", printable(error));
        return;
    }
    serversMenu.title = "Network servers";
    serversMenu.selected = 0;
    serversMenu.onPick = [this](int pick) {
        serversShown = false;
        discovery.stop();
        if (pick < 0) return;
        const size_t i = static_cast<size_t>(pick);
        if (i < serversListed.size()) {
            const FoundServer f = serversListed[i];
            if (share && share->running() && f.info.id == share->id()) return;  // (this one)
            useSource(makeTcpSource(f.address(), f.info.maxHz, f.info.sampleRate, f.info.centerHz, f.info.minRate, f.info.maxRate),
                      printable(f.info.name) + " (" + f.address() + ")");
        } else if (i == serversMenu.items.size() - 1) {
            ask("rtl_tcp server", "Host:port", "localhost:1234", [this](const std::string& text) {
                if (!text.empty()) useSource(makeTcpSource(text), "rtl_tcp " + printable(text));
            });
        }
    };
    serversShown = true;
    serversRefreshed = 0;
    refreshServers();
    app.openPopup(serversMenu, true);
}

void Ui::Impl::refreshServers() {
    const std::vector<FoundServer> found = discovery.servers();
    const int keep = serversMenu.selected;
    serversListed.clear();
    serversMenu.items.clear();
    const std::string mine = share && share->running() ? share->id() : std::string();
    for (size_t i = 0; i < found.size() && i < 20; ++i) {
        const FoundServer& f = found[i];
        serversListed.push_back(f);
        const ServerInfo& s = f.info;
        // "(this one)" first: a long line is cut at its end
        std::string text = std::string(!mine.empty() && s.id == mine ? "(this one) " : "") + s.name + " \xC2\xB7 " + (s.device.empty() ? std::string("receiver") : s.device);
        if (s.centerHz > 0) text += " \xC2\xB7 " + formatShort(s.centerHz);
        if (s.sampleRate > 0) text += fmt(" \xC2\xB7 %.3g MS/s", s.sampleRate / 1e6);
        text += " \xC2\xB7 " + std::to_string(s.clients) + "/" + std::to_string(s.maxClients);
        serversMenu.addItem(printable(text, false, 90), f.address());
        if ((!mine.empty() && s.id == mine) || (s.maxClients > 0 && s.clients >= s.maxClients)) serversMenu.items.back().disabled = true;
    }
    if (found.empty()) {
        serversMenu.addItem("Looking for servers on the network...", "every 2 s");
        serversMenu.items.back().disabled = true;
    }
    serversMenu.addSeparator();
    serversMenu.addItem("Type an address (any rtl_tcp server)...");
    serversMenu.place(0, 0, app.screen());
    serversMenu.bounds.width = std::max(serversMenu.bounds.width, std::min(72, app.screen().width - 4));
    serversMenu.bounds.x = std::max(0, (app.screen().width - serversMenu.bounds.width) / 2);
    serversMenu.bounds.y = std::max(1, app.screen().height / 5);
    serversMenu.selected = std::max(0, std::min(keep, static_cast<int>(serversMenu.items.size()) - 1));
    if (serversMenu.items[static_cast<size_t>(serversMenu.selected)].disabled || serversMenu.items[static_cast<size_t>(serversMenu.selected)].separator)
        serversMenu.selected = static_cast<int>(serversMenu.items.size()) - 1;  // (on something that can be picked)
}

void Ui::Impl::useSource(std::unique_ptr<Source> next, const std::string& what) {
    stopTour();  // (another receiver: another reach, another rate)
    std::string error;
    if (!radio.switchSource(std::move(next), error)) {
        showMessage("Device", "Could not use " + what + ": " + printable(error));
        return;
    }
    // Another receiver: other gain steps, range and name.
    gainSteps = radio.gains();
    gain.max = gainSteps.empty() ? 1 : static_cast<double>(gainSteps.size() - 1);
    syncControls();
    say("receiving from " + radio.sourceName());
}

void Ui::Impl::saveMemory() {
    RadioSettings s = radio.settings();
    std::string name = snap.rds.ps;
    while (!name.empty() && name[name.size() - 1] == ' ') name.erase(name.size() - 1);
    if (name.empty()) name = formatShort(s.frequency) + " " + dsp::modeName(s.mode);
    ask("Save memory", "Name:", name, [this, s](const std::string& text) {
        Memory m = {text.empty() ? formatShort(s.frequency) : text, s.frequency, s.mode, s.bandwidth, fmList};
        store.addMemory(m);
        listTabs.selected = 1;
        fillFmBox();  // (the Frequency Manager's rows; fills the list too)
        say("memory saved: " + m.name);
    });
}

void Ui::Impl::labelHere() {
    double hz = radio.settings().frequency;
    std::string current;
    for (size_t i = 0; i < store.labels.size(); ++i)
        if (std::fabs(store.labels[i].hz - hz) <= 500) current = store.labels[i].text;
    ask("Label " + formatShort(hz), "Text:", current, [this, hz](const std::string& text) {
        if (text.empty()) store.removeLabelNear(hz, 500);
        else store.addLabel(hz, text);
    }, "shown on the spectrum; empty removes it");
}

void Ui::Impl::logHere() {
    RadioSettings s = radio.settings();
    Snapshot at = snap;
    std::string station = at.rds.ps;
    while (!station.empty() && station[station.size() - 1] == ' ') station.erase(station.size() - 1);
    ask("Log " + formatShort(s.frequency), "Notes:", std::string(), [this, s, at, station](const std::string& text) {
        LogEntry e;
        e.utc = utcNow();
        e.hz = s.frequency;
        e.mode = at.decoderOn ? dec::kindName(at.decoderKind) : dsp::modeName(s.mode);
        e.levelDb = at.channelDbfs;
        e.snrDb = at.channelDbfs - at.noiseDbfs;
        e.station = station;
        e.notes = text;
        std::string error;
        if (emgSession) emergencyLog("NOTE", formatShort(s.frequency) + " " + e.mode + ": " + text);
        if (!Store::appendLog(e, error)) app.message("Log", error);
        else {
            if (listTabs.selected == 2) fillList();
            say("logged " + formatShort(s.frequency));
        }
    }, "station " + (station.empty() ? std::string("-") : station) + "; written to " + Store::logPath());
}

// ---------------------------------------------------------------- emergency --
// The emergency panel (D61, spec 6p).  Nothing here draws: Emergency.* holds
// the logic, the widgets show it.

namespace {

// "14.300.000": MHz, kHz and Hz, dots between (the log and the list).
std::string emergencyHz(double hz) {
    const long long h = static_cast<long long>(hz + 0.5);
    char b[32];
    std::snprintf(b, sizeof b, "%lld.%03lld.%03lld", h / 1000000, (h / 1000) % 1000, h % 1000);
    return b;
}

std::string utcClock(std::time_t t, const char* format) {
    std::tm tm;
    char b[32] = "";
    if (gmtime_r(&t, &tm)) std::strftime(b, sizeof b, format, &tm);
    return b;
}

}  // namespace

void Ui::Impl::toggleEmergency() {
    if (emgShown) closeEmergency();
    else openEmergency();
}

void Ui::Impl::openEmergency() {
    if (obsShown) toggleObservatory();
    if (!emgSession) {
        emgSession = true;
        emgAlertsSeen = book.alertsTotal;  // (heard before: not this log's)
        const std::string loc = store.get("locator");
        emergencyLog("OPEN", "TUIRadio emergency session; locator " + (loc.empty() ? std::string("unset") : loc) + "; log " +
                                 emergency::logPath(std::time(0)));
    }
    emgShown = true;
    emgListRegion = -1;  // (made again: the locator or the receiver may have changed)
    fillEmergency();
    if (!radio.recording() && !radio.basebandRecording()) {
        // The Recorder's folder when one was chosen, else the emergency folder.
        const std::string folder = recFolder.empty() || recFolder == "." ? emergency::directory() : recFolder;
        std::string path;
        if (startRecording(false, folder, path)) emergencyLog("REC", path);
    }
    app.clearFocus();
    say("EMERGENCY: 1-9 tune a channel, A what is this?, L note, M ICS-213; E or Esc back (the log and recording go on)");
}

void Ui::Impl::closeEmergency() {
    if (emgFormOpen) closeIcs213();
    stopTour();
    emgShown = false;
    app.clearFocus();
    say("emergency panel closed: the log" + std::string(radio.recording() ? " and the recording go on" : " goes on") + " (E opens it again)");
}

void Ui::Impl::fillEmergency() {
    const int region = emergency::regionFor(store.get("emergency_region"), store.get("locator"));
    const double top = radio.maxFrequency();
    if (region == emgListRegion && top == emgListTop) return;
    emgListRegion = region;
    emgListTop = top;
    // The channels this receiver tunes first (the keys 1-9 are theirs); the
    // rest dimmed at the bottom, to know they exist (D61).
    emgList = emergency::reachableFirst(emergency::channels(region), kMinDialHz, top, emgReachable);
    emgChannels.items.clear();
    for (size_t i = 0; i < emgList.size(); ++i) {
        const emergency::Channel& c = emgList[i];
        const bool reach = i < emgReachable;
        const std::string key = reach && i < static_cast<size_t>(kEmergencyKeys) ? std::to_string(i + 1) : std::string(" ");
        std::string hz = emergencyHz(c.hz), mode = dsp::modeName(c.mode);
        hz.insert(0, hz.size() < kEmergencyHzCols ? kEmergencyHzCols - hz.size() : 0, ' ');
        mode.resize(std::max<size_t>(mode.size(), kEmergencyModeCols), ' ');
        ListBox::Item it = {key + " " + hz + " " + mode + " " + c.what + (reach ? std::string() : std::string(" (beyond this receiver)")),
                            std::string(), false, reach ? app.theme().text : app.theme().dim};
        emgChannels.items.push_back(it);
    }
    emgChannels.selected = -1;
}

void Ui::Impl::cycleEmergencyRegion() {
    const int next = (emergency::regionChoiceIndex(store.get("emergency_region")) + 1) % emergency::kRegionChoiceCount;
    store.set("emergency_region", emergency::kRegionChoices[next]);
    fillEmergency();
    say("emergency channels: " + emergency::regionName(emgListRegion) + (next == 0 ? " (Auto, from the locator)" : ""));
}

void Ui::Impl::emergencyTune(int index) {
    if (index < 0 || index >= static_cast<int>(emgList.size())) return;
    const emergency::Channel c = emgList[static_cast<size_t>(index)];
    if (static_cast<size_t>(index) >= emgReachable) {
        // Tuning would stop at the receiver's edge: no row would be the dial.
        say(emergencyHz(c.hz) + " " + c.what + ": beyond this receiver (it tunes up to " + emergencyHz(emgListTop) + ")");
        return;
    }
    stopScan();
    dec::Kind kind = dec::Kind::Cw;
    const bool wantDecoder = c.decoder[0] && dec::parseKind(c.decoder, kind);
    if (snap.decoderOn && !(wantDecoder && snap.decoderKind == kind)) stopDecoder();
    if (radio.settings().dataMode) setData(false);
    setMode(c.mode);  // (the mode's default filter)
    tune(c.hz, false);
    radio.setSquelch(-200);  // fully open: hear the weakest call
    syncControls();
    if (wantDecoder && !(snap.decoderOn && snap.decoderKind == kind)) startDecoder(kind);
    // A new channel: a block half heard on the old one must not join its text.
    emgWrap.reset();
    std::vector<std::string> rest;
    emgLines.flush(pcNow(), rest, true);
    for (size_t i = 0; i < rest.size(); ++i) emergencyLog("RX", rest[i]);
    emgChannels.selected = index;
    emergencyLog("TUNE", emergencyHz(c.hz) + " " + dsp::modeName(c.mode) + " " + c.what);
}

void Ui::Impl::emergencyLog(const std::string& tag, const std::string& text, bool good) {
    const std::time_t now = std::time(0);
    std::string error;
    if (!emergency::appendLog(tag, text, now, error) && !emgLogFailed) {
        emgLogFailed = true;  // (said once; the panel's log still shows it)
        showMessage("Emergency log", error);
    }
    const std::string line = utcClock(now, "%H:%M:%S") + " " + tag + (text.empty() ? std::string() : " " + dec::safeText(text));
    if (tag == "FORM" || tag == "ALERT") emgLog.appendLine(line, good ? app.theme().good : app.theme().bad);
    else emgLog.appendLine(line);
}

void Ui::Impl::emergencyFeed(const std::string& text, const std::string& raw) {
    if (!emgSession || (text.empty() && raw.empty())) return;
    const std::string kind = snap.decoderOn ? dec::kindName(snap.decoderKind) : std::string("RX");
    std::vector<std::string> lines;
    emgLines.feed(text, pcNow(), lines);
    for (size_t i = 0; i < lines.size(); ++i) emergencyLog("RX", kind + ": " + lines[i]);
    emgRx += dec::safeText(text, true);
    if (emgRx.size() > kEmergencyRxKeep) {
        size_t cut = emgRx.size() - kEmergencyRxKeep;
        while (cut < emgRx.size() && (static_cast<unsigned char>(emgRx[cut]) & 0xC0) == 0x80) ++cut;  // a whole character
        emgRx.erase(0, cut);
    }
    std::vector<emergency::WrapBlock> blocks;
    emgWrap.feed(raw, blocks);
    for (size_t i = 0; i < blocks.size(); ++i) {
        const emergency::WrapBlock& b = blocks[i];
        if (!b.hasSum || b.body.empty()) continue;  // noise, not a form
        if (!emgForms.allow(pcNow())) continue;     // a flood: counted, logged below
        const std::string name = dec::safeName(b.name.empty() ? std::string("form") : b.name);
        std::string path, error;
        if (!emergency::saveForm(b.ok ? name : name + "-damaged", b.body, std::time(0), path, error)) {
            emergencyLog("FORM", "not saved: " + error, false);
            continue;
        }
        emergencyLog("FORM", std::string(b.ok ? "\xE2\x9C\x94 " : "\xE2\x9C\x96 damaged (checksum) ") + name +
                                 (b.compressed ? " compressed (open it in flmsg)" : "") + " -> " + path,
                     b.ok);
        say(std::string(b.ok ? "form received: " : "damaged form received: ") + name + " (saved to " + printable(path, false, 120) + ")");
    }
    if (const int dropped = emgForms.takeDropped())
        emergencyLog("FORM", fmt("%.0f more forms this minute not saved (too many)", dropped), false);
}

void Ui::Impl::updateEmergency(const Theme& t) {
    std::vector<std::string> lines;
    emgLines.flush(pcNow(), lines);
    const std::string kind = snap.decoderOn ? dec::kindName(snap.decoderKind) : std::string("RX");
    for (size_t i = 0; i < lines.size(); ++i) emergencyLog("RX", kind + ": " + lines[i]);
    // Urgent pages and alarms also go to the log, marked.
    const size_t freshAlerts = static_cast<size_t>(std::min<unsigned long long>(book.alertsTotal - emgAlertsSeen, book.alerts.size()));
    emgAlertsSeen = book.alertsTotal;
    for (size_t i = freshAlerts; i-- > 0;) {
        const Alert& al = book.alerts[i];
        if (al.urgent) emergencyLog("ALERT", al.source + " " + al.kind + ": " + al.text, false);
    }
    if (!emgShown) return;
    fillEmergency();
    const std::time_t now = std::time(0);
    emgClock.setText(utcClock(now, "%H:%M:%S") + " UTC");
    emgClock.useColor = true;
    emgClock.color = t.text;
    const bool rec = radio.recording() || radio.basebandRecording();
    emgRec.setText(rec ? "REC" : "rec off");
    emgRec.useColor = true;
    emgRec.color = rec ? t.bad : t.dim;
    const std::string loc = store.get("locator");
    const int choice = emergency::regionChoiceIndex(store.get("emergency_region"));
    emgInfo.setText(utcClock(now, "%Y-%m-%d") + " \xC2\xB7 " + (loc.empty() ? std::string("locator unset (Tools, Setup)") : printable(loc, false, 12)) +
                    " \xC2\xB7 " + emergency::regionName(emgListRegion) + (rec ? " \xC2\xB7 \xE2\x97\x8F REC" : " \xC2\xB7 not recording (R)"));
    static const char* const choiceNames[emergency::kRegionChoiceCount] = {"Auto", "Region 1", "Region 2", "Region 3", "All"};
    emgRegion.setLabel(std::string("Region: ") + choiceNames[choice]);
    emgWatch.active = obsRunning;
    // Do the networks still stand?  What was heard lately.
    {
        const double pc = pcNow();
        size_t cellsNow = 0;
        double lastCell = 0;
        std::set<std::string> names;
        for (size_t i = 0; i < book.cells.size(); ++i) {
            lastCell = std::max(lastCell, book.cells[i].last);
            if (pc - book.cells[i].last > kNetworkFreshSeconds) continue;
            ++cellsNow;
            if (!book.cells[i].network.empty()) names.insert(book.cells[i].network);
        }
        std::string line = "Mobile networks: ";
        if (cellsNow) line += fmt("%.0f cells", static_cast<double>(cellsNow));
        else line += lastCell > 0 ? "none lately (last " + agoText(pc, lastCell) + " ago)" : std::string("not looked at yet (Crisis watch)");
        for (std::set<std::string>::const_iterator i = names.begin(); i != names.end(); ++i) line += (i == names.begin() ? ": " : ", ") + *i;
        if (!book.networks.empty()) line += fmt(" \xC2\xB7 %.0f radio networks", static_cast<double>(book.networks.size()));
        if (book.pages) line += fmt(" \xC2\xB7 %.0f pages", static_cast<double>(book.pages)) + (book.pagesUrgent ? fmt(" (%.0f urgent)", static_cast<double>(book.pagesUrgent)) : std::string());
        emgNet.setText(printable(line, false, kEmergencyNetBytes)).setColor(cellsNow ? t.good : lastCell > 0 ? t.warn : t.dim);
    }
    fillAlerts(emgAlerts, book, emgAlertsShown, t);
    // The selected channel follows the dial.
    const double dial = radio.settings().frequency;
    int at = -1;
    for (size_t i = 0; i < emgList.size() && at < 0; ++i)
        if (std::fabs(emgList[i].hz - dial) < 1) at = static_cast<int>(i);
    if (at != emgChannels.selected) emgChannels.selected = at;
    // The newest received text, wrapped to the panel, in big letters.
    const int cols = std::max(1, (emgRxPanel.bounds.width - 2) / kEmergencyBigCols - 1);
    std::vector<std::string> rows;
    std::string cur;
    for (size_t i = 0; i < emgRx.size(); ++i) {
        const char ch = emgRx[i];
        if (ch == '\n') {
            if (!cur.empty()) rows.push_back(cur);
            cur.clear();
            continue;
        }
        if ((static_cast<unsigned char>(ch) & 0xC0) != 0x80 && columns(cur) >= cols) {
            rows.push_back(cur);
            cur.clear();
        }
        cur += ch;
    }
    if (!cur.empty()) rows.push_back(cur);
    const size_t first = rows.size() > static_cast<size_t>(kEmergencyBigLines) ? rows.size() - kEmergencyBigLines : 0;
    for (int i = 0; i < kEmergencyBigLines; ++i) {
        const size_t r = first + static_cast<size_t>(i);
        emgBig[i].setText(r < rows.size() ? rows[r] : std::string());
    }
    if (rows.empty()) emgBig[0].setText("listening...");
    emgRxStatus.setText(" " + (snap.decoderOn ? std::string(dec::kindTitle(snap.decoderKind)) : std::string("no decoder (A: what is this?)")) +
                        " \xC2\xB7 " + emergencyHz(dial) + " " + dsp::modeName(radio.settings().mode) +
                        fmt(" \xC2\xB7 S/N %.0f dB", snap.channelDbfs - snap.noiseDbfs));
}

void Ui::Impl::openIcs213() {
    emgIcs = emergency::ics213Now(std::time(0));
    emgForm.refresh();
    emgFormOpen = true;
    emgForm.focusFirst();
}

bool Ui::Impl::ics213Edited() const {
    return !(emgIcs.incident.empty() && emgIcs.to.empty() && emgIcs.from.empty() && emgIcs.subject.empty() && emgIcs.message.empty() &&
             emgIcs.approvedBy.empty() && emgIcs.reply.empty());
}

void Ui::Impl::closeIcs213() {
    emgFormOpen = false;
    app.clearFocus();
}

void Ui::Impl::saveIcs213() {
    std::string path, error;
    if (!emergency::saveForm("ICS213.txt", emergency::ics213Text(emgIcs), std::time(0), path, error)) {
        showMessage("ICS-213", error);
        return;
    }
    emergencyLog("ICS213", printable(emgIcs.subject, false, 60) + " -> " + path);
    say("ICS-213 saved to " + printable(path, false, 160));
    closeIcs213();
}

// ------------------------------------------------------------- observatory --

void Ui::Impl::toggleObservatory() {
    if (obsShown) {
        obsShown = false;
        stopTour();
        app.clearFocus();
        return;
    }
    if (emgShown) closeEmergency();
    startTour(false);
    if (!obsRunning) return;
    obsShown = true;
    app.clearFocus();
}

void Ui::Impl::startTour(bool crisis) {
    if (obsRunning) return;
    if (radio.transceiver()) {
        say("the Observatory needs an SDR receiver: a transceiver stays where you put it");
        return;
    }
    if (radio.replaying()) {
        say("the Observatory needs a receiver, not a recording");
        return;
    }
    if (share && share->clients() > 0) {
        say("this receiver is shared and in use on the network: the Observatory would tune it away from them");
        return;
    }
    stopScan();
    surveyNext = 0;
    obsBefore.decoderOn = snap.decoderOn;
    obsBefore.kind = snap.decoderKind;
    obsBefore.radio = radio.settings();
    obsBefore.rate = radio.userSampleRate();
    if (snap.decoderOn) stopDecoder();
    if (obsPanel.globe.selected() == 0 && sky.state().satellites == 0) {
        obsPanel.globe.setMapLines(world());
        sky.load();
    }
    const int region = emergency::regionFor(store.get(crisis ? "emergency_region" : "observatory_region"), store.get("locator"));
    if (region != observatory.region()) observatory.setRegion(region);
    observatory.setReach(kMinDialHz, radio.maxFrequency());
    observatory.setCrisis(crisis);
    obsRunning = true;
    observatory.setMode(obs::Mode::Pause);  // (so that it starts afresh)
    observatory.setMode(obs::Mode::Tour);
    radio.setMuted(true);  // (hopping about is noise)
    if (obsBefore.radio.fftSize < kTourFft) radio.setFftSize(kTourFft);  // (narrow channels told apart in a wide span)
    // The clock error measured on an earlier tour (0 = the user set none).
    const double known = std::atof(store.get("clock_ppm:" + radio.sourceId(), "0").c_str());
    if (obsBefore.radio.ppm == 0 && known != 0 && std::fabs(known) < kMaxClockPpm) radio.setPpm(known);
    observatory.setClockKnown(obsBefore.radio.ppm != 0 || known != 0);
    book.restartClock(pcNow());
    // A board that can: more at once, a shorter look at each band.  (Not one
    // that is shared: its clients were told its rate.)
    const std::vector<double> rates = sampleRateChoices(radio.sourceId(), snap.sampleRate, radio.sampleRateRanges());
    double best = 0;
    for (size_t i = 0; i < rates.size(); ++i)
        if (rates[i] <= kTourRate) best = std::max(best, rates[i]);
    if (best >= kTourRateFrom && best > obsBefore.rate + 1 && !(share && share->running())) radio.setSampleRate(best);
    obsSet.ppm = radio.settings().ppm;
    obsSet.rate = radio.userSampleRate();
    if (radio.recording()) emergencyNoteTour(true);
    say(crisis ? "crisis watch: emergency services, pagers, aircraft, ships, mobile networks, in turn"
               : "the Observatory tours the bands; click a band to stay there, u or Esc back (your dial and decoder come back)");
}

void Ui::Impl::pauseTour() {
    if (!obsRunning || obsMoving || observatory.mode() == obs::Mode::Pause) return;
    observatory.setMode(obs::Mode::Pause);
    say("tour paused: the dial is yours (Tour goes on)");
}

void Ui::Impl::stopTour() {
    if (!obsRunning) return;
    obsRunning = false;
    endUserDecoder();
    const RadioSettings s = obsBefore.radio, is = radio.settings();
    radio.setDecoder(false);
    radio.setCenterOnDial(false);
    radio.setDecoderShift(0);
    decoderShown = false;
    // What the user changed meanwhile (a calibration, the rate, Mute) stays.
    if (obsBefore.rate > 0 && std::fabs(radio.userSampleRate() - obsSet.rate) < 1) radio.setSampleRate(obsBefore.rate);
    radio.setMode(s.mode);
    if (s.bandwidth > 0) radio.setBandwidth(s.bandwidth);
    if (is.muted) radio.setMuted(s.muted);
    if (is.ppm == obsSet.ppm) {
        radio.setPpm(s.ppm);
        if (std::fabs(is.ppm - s.ppm) > kClockGoodPpm)
            say(fmt("this receiver's clock needs %+.1f ppm (measured on mobile cells): Settings > PPM correction keeps it", is.ppm));
    }
    if (radio.recording()) emergencyNoteTour(false);
    if (s.fftSize < kTourFft && is.fftSize == kTourFft) radio.setFftSize(s.fftSize);
    radio.tune(s.frequency);
    syncControls();
    if (obsBefore.decoderOn) startDecoder(obsBefore.kind);
    app.relayout();
}

// A decoder the user started while the tour was paused may have more than
// itself on: GNSS the antenna power and the NMEA output, TV a recording.
void Ui::Impl::endUserDecoder() {
    if (gnssBiasBefore >= 0) stopGnss();
    if (radio.tsRecording()) toggleTsRecording();
}

// The tour mutes the receiver, and with it the recording: said, and logged.
void Ui::Impl::emergencyNoteTour(bool on) {
    if (emgSession) emergencyLog("WATCH", on ? "the receiver tours the bands: the recording is silent meanwhile" : "the tour has ended: the recording has sound again", true);
}

// Tunes and starts a decoder as the tour says; none of the decoders' own
// screens open, nothing is written to the settings.
void Ui::Impl::obeyTour(const obs::Order& order) {
    endUserDecoder();
    obsMoving = true;
    radio.setDecoder(false);
    radio.setDecoderShift(0);
    decoderShown = false;
    if (!order.decode) {
        radio.setCenterOnDial(false);
        radio.tuneCenter(order.hz);
    } else {
        DecoderPlan plan = planDecoder(order.kind, order.hz);
        if (order.kind == dec::Kind::Gnss) {
            std::string note;
            plan.setup = gnssSetup(radio.sourceId(), std::string(), gnssLocator(), plan.setup, note);
        }
        radio.setMode(plan.mode);
        if (plan.bandwidth > 0) radio.setBandwidth(plan.bandwidth);
        radio.setDecoderShift(plan.shift);
        radio.setCenterOnDial(plan.centerOnDial);
        radio.tune(order.hz);
        radio.setDecoder(true, order.kind, plan.setup);
    }
    obsMoving = false;
}

void Ui::Impl::cycleObservatoryRegion() {
    const int next = (emergency::regionChoiceIndex(store.get("observatory_region")) + 1) % emergency::kRegionChoiceCount;
    store.set("observatory_region", emergency::kRegionChoices[next]);
    observatory.setRegion(emergency::regionFor(emergency::kRegionChoices[next], store.get("locator")));
    observatory.setReach(kMinDialHz, radio.maxFrequency());
}

void Ui::Impl::updateObservatory(const Theme& t) {
    const double now = pcNow(), dial = radio.settings().frequency;
    const SignalViews live = radio.signalViews();
    // Also with a decoder the user started: the emergency panel shows it.
    if (snap.decoderOn) book.take(live, now, dial, observatory);
    const std::vector<unsigned> satellites = book.takeHeardSatellites();
    for (size_t i = 0; i < satellites.size(); ++i) sky.heard(satellites[i], now, obsPanel.globe);
    std::string fetched;
    if (sky.poll(fetched)) say(printable(fetched, false, kGnssNoteMax));
    if (obsRunning && share && share->clients() > 0) {  // (somebody else listens now)
        if (obsShown) toggleObservatory();
        else stopTour();
        say("a client uses this receiver over the network: the tour has ended");
    }
    if (obsRunning && observatory.mode() == obs::Mode::Pause) book.restartClock(now);  // (the dial and the correction are the user's)
    if (obsRunning) {
        observatory.spectrum(now, snap.spectrum, snap.centerHz, snap.sampleRate, snap.spectrumSerial);
        const obs::Order order = observatory.step(now, snap.sampleRate);
        if (order.change) obeyTour(order);
        double off = 0;
        bool sure = false;
        if (book.takeClockError(now, off, sure)) {
            observatory.setClockKnown(true);
            const double ppm = radio.settings().ppm - off;
            if (std::fabs(off) > kClockGoodPpm && std::fabs(ppm) < kMaxClockPpm) {
                radio.setPpm(ppm);
                obsSet.ppm = radio.settings().ppm;
                if (sure) store.setNumber("clock_ppm:" + radio.sourceId(), ppm);
                observatory.event(now, obs::Group::Mobile, fmt("clock %.0f", ppm), fmt("clock corrected by %+.1f ppm while touring (measured on mobile cells)", ppm));
            }
        }
        // The decoders that have no view of their own here.
        if (snap.decoderOn && observatory.mode() != obs::Mode::Pause && (now - obsHeardAt >= 1 || now < obsHeardAt)) {  // (once a second, not a frame)
            obsHeardAt = now;
            if (snap.decoderKind == dec::Kind::Adsb) {
                const std::shared_ptr<const std::vector<dec::AdsbAircraft> > craft = radio.adsbAircraft();
                if (craft && !craft->empty() && radio.adsbMessageRate() > 0) {
                    observatory.heard(now, 1);
                    observatory.event(now, obs::Group::Air, "adsb", "aircraft on 1090 MHz");
                }
            } else if (snap.decoderKind == dec::Kind::Gnss) {
                const std::shared_ptr<const gnss::View> v = radio.gnssView();
                if (v && v->tracked > 0) {
                    observatory.heard(now, 1);
                    observatory.event(now, obs::Group::Space, "gnss", "GPS satellites tracked");
                }
            } else if (snap.decoder.locked)
                observatory.heard(now, 1);
        }
        if (!emgSession) {  // (nobody else reads the text)
            std::string text;
            radio.takeDecoderText(text);
        }
    }
    if (!obsShown) return;
    double lat = 0, lon = 0;
    const bool here = dsp::locatorToLatLon(store.get("locator"), &lat, &lon);
    sky.setDial(dial);
    sky.update(now, here, lat, lon, obsPanel.globe);
    static const char* const kRegions[emergency::kRegionChoiceCount] = {"Auto", "Region 1", "Region 2", "Region 3", "All"};
    obsPanel.region.setLabel(kRegions[emergency::regionChoiceIndex(store.get("observatory_region"))]);
    obsPanel.orbits.setLabel(sky.fetching() ? "Fetching..." : "Orbits");
    obsPanel.update(observatory, book, sky.state(), live, obsRunning, now, t);
}

// Snapshot: the spectrum and the recent waterfall as one PNG, with a strip
// along the top saying what it shows (as the browser version's Picture).
void Ui::Impl::snapshotPicture() {
    if (spectrum.series.empty() || spectrum.series[0].y.empty()) {
        say("nothing to picture yet");
        return;
    }
    RadioSettings s = radio.settings();
    std::time_t now = static_cast<std::time_t>(clock.now(pcNow()));
    char when[40];
    std::strftime(when, sizeof(when), "%Y-%m-%d %H:%M UTC", std::gmtime(&now));
    std::string head = formatFrequency(s.frequency) + " " + dsp::modeName(s.mode) +
                       (snap.decoderOn ? std::string(" ") + dec::kindName(snap.decoderKind) : std::string()) +
                       fmt("  %.1f dBFS  ", snap.channelDbfs) + when;
    // Graphicx's picture composer: a caption, the spectrum, the waterfall.
    ImageComposer picture(1024, app.theme());
    picture.caption(head, 14).plot(spectrum, 200).waterfall(waterfall, std::min(300, waterfallRows(waterfall)));
    savePicture(picture.result(), "snapshot");
}

void Ui::Impl::toggleSurvey() {
    if (surveyNext > 0) {
        surveyNext = 0;
        say("band survey stopped");
        return;
    }
    surveyDials.clear();
    const std::vector<dec::FtxDial>& all = dec::ft8Dials();
    for (size_t i = 0; i < all.size(); ++i)
        if (all[i].hz >= 3.5e6 && all[i].hz <= 29.7e6) surveyDials.push_back(all[i].hz);  // 80 m to 10 m
    if (surveyDials.empty()) return;
    surveyIndex = 0;
    if (!(snap.decoderOn && snap.decoderKind == dec::Kind::Ft8)) startDecoder(dec::Kind::Ft8);
    tune(surveyDials[0], false);
    double now = clock.now(pcNow());
    surveyNext = (std::floor(now / 15.0) + 3) * 15.0 + 1;  // this slot's rest, then two whole slots
    listTabs.selected = 3;
    fillList();
    say("band survey: FT8 on each band, two slots each (Survey again: stop)");
}

void Ui::Impl::surveyStep() {
    if (surveyNext <= 0 || clock.now(pcNow()) < surveyNext) return;
    surveyIndex = (surveyIndex + 1) % surveyDials.size();
    tune(surveyDials[surveyIndex], false);
    surveyNext += 30;
}

// Setup: where you are (locator or a city), for distances and bearings;
// the clock and the stick's correction follow from T and K.
void Ui::Impl::setup() {
    app.ask("Setup: your location", "Locator or city:", store.get("locator"), [this](const std::string& text) {
        std::string grid = text;
        double lat, lon;
        if (!dec::Locator::toLatLon(grid, lat, lon)) {
            const dec::City* city = dec::findCity(text);
            if (!city) return;
            grid = dec::Locator::fromLatLon(city->lat, city->lon);
        }
        store.set("locator", grid);
        radio.setLocator(grid);
        say("location " + grid + "; next: K calibrates the stick on a known station, T sets the clock from a time signal");
    }, "a Maidenhead locator (JO21ek) or a city (Amsterdam, London, Sao Paulo)", [](const std::string& text) {
        double lat, lon;
        return dec::Locator::toLatLon(text, lat, lon) || dec::findCity(text)
                   ? std::string()
                   : "not a locator (e.g. JO21) and not a city I know: " + text;
    });
}

// T / "Set clock": the decoded time code becomes the clock's correction.
void Ui::Impl::setClock() {
    const dec::Status& d = snap.decoder;
    if (!snap.decoderOn || snap.decoderKind != dec::Kind::Time) {
        showMessage("Set clock", "Start the time-signal decoder (d, Time signal) on CHU (3330/7850/14670 kHz), WWV/WWVH "
                                 "(2.5/5/10/15/20 MHz) or RWM (4996/9996/14996 kHz), wait for a full minute's time code, then press T.");
        return;
    }
    if (!d.timeValid) {
        showMessage("Set clock", "No full time code yet (" + d.info + "). CHU and WWV send one every minute.");
        return;
    }
    double pc = pcNow();
    clock.set(-d.clockOffset, d.station + " " + formatShort(radio.settings().frequency), dec::ClockSetKind::Code, pc);
    say("clock set from " + d.station + fmt(": the computer was %+.3f s off", -d.clockOffset));
}

// The keys, from the action table (so it is always complete).
void Ui::Impl::showHelp() {
    help.title = "Keys";
    help.buttons.assign(1, "Close");
    help.message = app.actions().helpText(16) +
                   "\nMouse: click or drag on the spectrum or waterfall to tune, the wheel steps. Every key is also in a "
                   "toolbar menu or button, each item showing its key.";
    help.place(app.screen(), std::min(96, app.screen().width - 2));
    help.bounds.y = 1;
    help.bounds.height = app.screen().height - 2;
    app.openPopup(help, true);
}

void Ui::Impl::setDecoderTitle(const std::string& title) {
    decText.title = title;
    decSignals.setTitle(title);
    decStrip.title = title;
    decPicture.title = title;
    decServicesPanel.title = title;
}

namespace {
// Graphicx's pixel styles, in the order s cycles them, with their stored names.
const PixelMode kPictureModes[] = {PixelMode::HalfBlocks, PixelMode::Quadrants, PixelMode::Braille, PixelMode::Ascii, PixelMode::Dots};
const char* const kPictureModeNames[] = {"half", "quadrants", "braille", "ascii", "dots"};
const int kPictureModeCount = 5;
int pictureModeIndex(PixelMode m) {
    for (int i = 0; i < kPictureModeCount; ++i)
        if (kPictureModes[i] == m) return i;
    return 0;
}
}  // namespace

void Ui::Impl::cyclePictureStyle() {
    const int i = (pictureModeIndex(decPicture.mode) + 1) % kPictureModeCount;
    decPicture.mode = kPictureModes[i];
    store.set("picture_pixels", kPictureModeNames[i]);
    say(std::string("picture: ") + (i == 0 ? "half blocks (best colour)" : kPictureModeNames[i]));
}

// A fax or SSTV picture on screen is kept as a PNG when the next one starts,
// the decoder changes or the program ends.
void Ui::Impl::savePictureIfAny() {
    if (decoderPage != PagePicture || decPicture.empty()) return;
    savePicture(decPicture.picture(), snap.decoderOn ? std::string(dec::kindName(snap.decoderKind)) : std::string("picture"));
    decPicture.clear();
}

// Pictures are saved where the program was started, like WAV recordings.
void Ui::Impl::savePicture(const Image& img, const std::string& kind) {
    if (img.empty()) return;
    std::time_t now = std::time(0);
    char name[96] = "00000000-000000";
    std::tm local;
    if (localtime_r(&now, &local)) std::strftime(name, sizeof(name), "%Y%m%d-%H%M%S", &local);
    std::string path, error;
    if (writeNewFile("tuiradio-" + fileNamePart(kind) + "-" + name, ".png", encodePng(img), path, error))
        say("picture saved: " + path);
    else say(error);
}

// ------------------------------------------- filters, AUTO, monitor, view --

// The clean-up filters, one at a time (Filters menu, F).
void Ui::Impl::setFilter(int which) {
    RadioSettings f = radio.settings();
    std::string what;
    static const char* nr[] = {"off", "low", "medium", "high"};
    static const char* vc[] = {"off", "light", "medium", "strong", "full"};
    switch (which) {
        case 0: f.noiseBlanker = !f.noiseBlanker; what = std::string("noise blanker ") + (f.noiseBlanker ? "on" : "off"); break;
        case 1: f.noiseReduction = (f.noiseReduction + 1) % 4; what = std::string("noise reduction ") + nr[f.noiseReduction]; break;
        case 2: f.humFilterHz = f.humFilterHz == 0 ? 50 : (f.humFilterHz == 50 ? 60 : 0);
                what = f.humFilterHz ? fmt("hum filter %d Hz", f.humFilterHz) : std::string("hum filter off"); break;
        case 3: f.autoNotch = !f.autoNotch; what = std::string("auto notch ") + (f.autoNotch ? "on" : "off"); break;
        case 4: f.voiceCleaner = (f.voiceCleaner + 1) % 5; what = std::string("AI voice cleaner ") + vc[f.voiceCleaner]; break;
        case 5: f.limiter = !f.limiter; what = std::string("limiter ") + (f.limiter ? "on" : "off"); break;
        default:
            f.noiseBlanker = f.autoNotch = false;
            f.noiseReduction = f.humFilterHz = f.voiceCleaner = 0;
            what = "filters off (limiter kept)";
            break;
    }
    radio.setFilters(f);
    dsp::Mode m = f.mode;
    bool voice = m == dsp::Mode::AM || m == dsp::Mode::SAM || m == dsp::Mode::USB || m == dsp::Mode::LSB;
    if (!voice && which != 5 && !((which == 0 || which == 2) && m == dsp::Mode::CW)) what += " (works in AM, SAM, USB, LSB)";
    say(what);
}

void Ui::Impl::stepService(int dir) {
    const std::vector<dec::Service>& sv = services;
    if (sv.empty()) return;
    int cur = 0;
    for (size_t i = 0; i < sv.size(); ++i)
        if (sv[i].selected) cur = static_cast<int>(i);
    int next = (cur + dir + static_cast<int>(sv.size())) % static_cast<int>(sv.size());
    unsigned id = sv[static_cast<size_t>(next)].id;
    radio.decoderCommand([id](dec::Decoder& d) { d.selectService(id); });
}

void Ui::Impl::nextTvService() {
    services = radio.decoderServices();
    // The decoder's list may not show the last choice yet (Radio refreshes
    // it every few blocks): a press soon after the last one goes on from it.
    if (pcNow() - tvChosenAt < kTvChoiceFreshSeconds)
        for (size_t k = 0; k < services.size(); ++k) services[k].selected = services[k].id == tvChosenId;
    const int i = app::nextTvService(services);
    if (i < 0) {
        say("No programmes found in this channel yet");
        return;
    }
    for (size_t k = 0; k < services.size(); ++k) services[k].selected = static_cast<int>(k) == i;  // (a second Space goes one further)
    const unsigned id = services[static_cast<size_t>(i)].id;
    tvChosenId = id;
    tvChosenAt = pcNow();
    radio.decoderCommand([id](dec::Decoder& d) { d.selectService(id); });
}

void Ui::Impl::deleteSelected() {
    if (listTabs.selected == 4 && list.selected >= 0 && list.selected / 2 < radio.monitorCount()) {
        radio.monitorRemove(list.selected / 2);
        fillList();
        say("stopped watching");
        return;
    }
    if (listTabs.selected != 1 || list.selected < 0 || list.selected >= static_cast<int>(store.memories.size())) {
        listTabs.selected = 1;
        fillList();
        say("choose the memory in the Memories list, then Delete again");
        return;
    }
    const std::string name = store.memories[static_cast<size_t>(list.selected)].name;
    store.memories.erase(store.memories.begin() + list.selected);
    fillList();
    fillFmBox();  // (its rows point into memories)
    say("memory deleted: " + name);
}

void Ui::Impl::startAuto() {
    stopScan();
    autoDabUntil = 0;
    radio.startAuto();
    autoWaiting = true;
    say("AUTO: listening...");
}

// Applies AUTO's verdict (as the browser version: the mode, the decoder and
// where to tune); DAB must then lock within 6 s, else NFM.
void Ui::Impl::autoStep() {
    if (autoDabUntil > 0) {
        if (snap.decoderOn && snap.decoderKind == dec::Kind::Dab && snap.decoder.locked) {
            autoDabUntil = 0;
            say("AUTO: DAB ensemble found");
        } else if (snap.decoderOn && snap.decoderKind == dec::Kind::Vara && radio.varaConfirmed()) {
            autoDabUntil = 0;
            say("AUTO: VARA HF confirmed (a frame decoded)");
        } else if (pcNow() > autoDabUntil) {
            const bool vara = snap.decoderOn && snap.decoderKind == dec::Kind::Vara;
            autoDabUntil = 0;
            stopDecoder();
            setMode(vara ? dsp::Mode::USB : dsp::Mode::NFM);
            say(vara ? "AUTO: no VARA frame decoded; USB" : "AUTO: no DAB ensemble here; NFM");
        }
    }
    if (!autoWaiting) return;
    dsp::AutoResult r;
    if (!radio.takeAutoResult(r)) return;
    autoWaiting = false;
    dec::Kind kind;
    dsp::Mode mode;
    if (!r.decoder.empty() && dec::parseKind(r.decoder, kind)) {
        // AUTO's tuneHz is the signal's frequency, as the dial in decoder
        // modes (the receiver sits the decoder's shift lower).
        if (kind != dec::Kind::Dab && r.tuneHz > 0) tune(r.tuneHz, false);
        if (!(snap.decoderOn && snap.decoderKind == kind)) startDecoder(kind);
        // DAB locks within seconds; VARA may first need its seeds learned from the air (two tone-shift frames).
        if (r.needsConfirm) autoDabUntil = pcNow() + (kind == dec::Kind::Vara ? 90 : 6);
    } else {
        if (snap.decoderOn) stopDecoder();
        if (dsp::parseMode(r.mode, mode)) setMode(mode);
        if (r.tuneHz > 0) tune(r.tuneHz, false);
    }
    syncControls();
    std::string text = "AUTO: " + (r.label.empty() ? r.mode : r.label);
    if (!r.sure.empty()) text += " (" + r.sure + ")";
    if (r.tuneHz > 0) text += " at " + formatFrequency(r.tuneHz);
    if (!r.found) text = "AUTO: nothing recognised; " + (r.label.empty() ? r.mode : r.label);
    say(text);
}

void Ui::Impl::monitorHere() {
    if (radio.monitorCount() >= 8) {
        say("the monitor watches 8 signals at most (Del removes one from its list)");
        return;
    }
    RadioSettings s = radio.settings();
    double lo, hi;
    passband(lo, hi);
    std::string name = snap.rds.ps;
    while (!name.empty() && name[name.size() - 1] == ' ') name.erase(name.size() - 1);
    for (size_t i = 0; i < store.labels.size() && name.empty(); ++i)
        if (std::fabs(store.labels[i].hz - s.frequency) <= 500) name = store.labels[i].text;
    if (name.empty()) name = formatShort(s.frequency) + " " + dsp::modeName(s.mode);
    if (radio.monitorAdd((lo + hi) / 2, hi - lo, dsp::modeName(s.mode), name) < 0) {
        say("cannot watch that signal");
        return;
    }
    if (monitorStart == 0) monitorStart = clock.now(pcNow());
    listTabs.selected = 4;
    fillList();
    say("watching " + name + " (Monitor list; Monitor menu: follow, save the log)");
}

void Ui::Impl::saveMonitorCsv() {
    if (radio.monitorCount() == 0) {
        say("nothing watched yet (O watches the signal you are on)");
        return;
    }
    std::time_t now = std::time(0);
    char name[64] = "tuiradio-monitor";
    std::tm local;
    if (localtime_r(&now, &local)) std::strftime(name, sizeof(name), "tuiradio-monitor-%Y%m%d-%H%M%S", &local);
    std::string path, error;
    if (writeNewFile(name, ".csv", radio.monitorCsv(monitorStart), path, error)) say("saved " + path);
    else say(error);
}

// ------------------------------------------------------------- audio panel --

// What the audio spectrum spans: the sound the mode can carry.
double Ui::Impl::audioSpan() const {
    RadioSettings s = radio.settings();
    double span;
    if (snap.decoderOn && (snap.decoderKind == dec::Kind::Dab || snap.decoderKind == dec::Kind::Drm)) span = 16000;
    else {
        switch (s.mode) {
            case dsp::Mode::WFM: span = 16000; break;
            case dsp::Mode::NFM: span = 5000; break;
            case dsp::Mode::AM:
            case dsp::Mode::SAM: span = s.bandwidth > 0 ? std::max(3000.0, s.bandwidth / 2 + 500) : 6000; break;
            case dsp::Mode::CW: span = 2000; break;
            case dsp::Mode::DSB: span = s.bandwidth > 0 ? std::max(3000.0, s.bandwidth / 2 + 500) : 4000; break;
            case dsp::Mode::RAW: span = 24000; break;
            default: span = s.bandwidth > 0 ? std::max(2000.0, s.bandwidth + 500) : 3500; break;  // USB, LSB
        }
    }
    return audioNow.rate > 0 ? std::min(span, audioNow.rate / 2) : span;
}

void Ui::Impl::updateAudio() {
    if (!audioSpectrum.visible) return;
    const Theme& t = app.theme();
    // 4096 points: ~12 Hz bins at 48 kHz; the scope shows 20 ms.
    const int scopeSamples = static_cast<int>((audioNow.rate > 0 ? audioNow.rate : 48000) * 0.02);
    radio.audioView(4096, scopeSamples, audioNow);
    const double span = audioSpan();
    audioSpectrum.xMin = 0;
    audioSpectrum.xMax = span;
    // Round grid steps (250 Hz ... 4 kHz), at most 8 divisions; the tone
    // waterfall takes these.  The sound's own plot: also a label every
    // kAudioTickColumns at least, so a strip's narrow quarter (D72) keeps
    // its labels apart.
    {
        static const double steps[] = {250, 500, 1000, 2000, 4000};
        const size_t kSteps = sizeof(steps) / sizeof(steps[0]);
        double step = steps[kSteps - 1];
        for (size_t i = 0; i < kSteps; ++i)
            if (span / steps[i] <= kMaxAudioDivisions) {
                step = steps[i];
                break;
            }
        audioSpanTicks = std::max(1, static_cast<int>(span / step + 0.5));
        // (fewer labels: a divisor of the round divisions, so each stays a multiple of the step)
        const int columns = audioSpectrum.plotArea().width;
        int ticks = audioSpanTicks;
        while (ticks > 1 && columns > 0 && (ticks * kAudioTickColumns > columns || audioSpanTicks % ticks != 0)) --ticks;
        audioSpectrum.xTicks = ticks;
    }
    if (audioNow.rate > 0 && !audioNow.spectrum.empty()) {
        const double binHz = audioNow.rate / (2.0 * (audioNow.spectrum.size() - 1));
        const size_t n = std::min(audioNow.spectrum.size(), static_cast<size_t>(span / binHz) + 1);
        if (audioAvg.size() != n) audioAvg.assign(audioNow.spectrum.begin(), audioNow.spectrum.begin() + static_cast<long>(n));
        // rises at once, falls smoothly (easier to read than the raw FFT)
        for (size_t k = 0; k < n; ++k) {
            const double v = audioNow.spectrum[k];
            audioAvg[k] = v > audioAvg[k] ? v : audioAvg[k] + 0.35 * (v - audioAvg[k]);
        }
        audioSpectrum.series[0].y = audioAvg;
        audioScope.series[0].y.assign(audioNow.scope.begin(), audioNow.scope.end());
        audioScope.xMin = 0;
        audioScope.xMax = static_cast<double>(audioNow.scope.size());
    } else {
        audioSpectrum.series[0].y.clear();
        audioScope.series[0].y.clear();
    }
    // RTTY: the two tones, S and M, shaded between (dragged to tune, D39).
    audioSpectrum.markers.clear();
    audioSpectrum.bands.clear();
    double mk = 0, sp = 0;
    if (rttyTones(mk, sp)) {
        const Rgb c = rtty.manual ? t.warn : t.good;
        audioSpectrum.bands.push_back(Plot::BandArea(std::min(mk, sp), std::max(mk, sp), lerp(t.background, c, 0.18)));
        audioSpectrum.markers.push_back(Plot::Marker(sp, c, "S"));
        audioSpectrum.markers.push_back(Plot::Marker(mk, c, "M"));
    } else if (snap.decoderOn) {  // any other decoder's tones (D39)
        const std::vector<AudioMarker> am = audioMarkers(snap.decoderKind, decValues, snap.decoder);
        bool set = false;
        for (size_t i = 0; i < am.size(); ++i) set = set || decValues.numbers.count(am[i].key) != 0;
        const Rgb c = set ? t.warn : t.good;
        for (size_t i = 0; i < am.size(); ++i) audioSpectrum.markers.push_back(Plot::Marker(am[i].hz, c, am[i].label));
    }
    audioScope.series[0].useColor = true;
    audioScope.series[0].color = audioNow.levels.clipped ? t.bad : t.good;
    const dsp::AudioLevels& l = audioNow.levels;
    audioLevels.set(0, std::max(-60.0, l.rmsL), l.rmsL <= -119 ? std::string("-- dB") : fmt("%5.1f dB", l.rmsL));
    audioLevels.set(1, std::max(-60.0, l.rmsR), l.rmsR <= -119 ? std::string("-- dB") : fmt("%5.1f dB", l.rmsR));
    audioLevels.tooltip = fmt("RMS L %.1f", l.rmsL) + fmt(" / R %.1f dBFS", l.rmsR) + fmt(", peaks L %.1f", l.peakL) +
                          fmt(" / R %.1f dBFS", l.peakR);
}

// ------------------------------------------------------------------- lists --

// The short name on the decoder's tab (the side bar is 40 columns: six tabs fit with five letters).
static std::string channelsTabName(dec::Kind k) {
    std::string n = dec::kindName(k);
    if (k == dec::Kind::Navtex) return "NAVTX";
    if (k == dec::Kind::SpeedX) return "SpdX";
    if (k == dec::Kind::Meshtastic) return "Mesh";
    return n;
}

void Ui::Impl::syncChannelsTab() {
    const std::string want = snap.decoderOn ? std::string(dec::kindName(snap.decoderKind)) : std::string();
    const bool select = selectChannelsTab && !want.empty();
    selectChannelsTab = false;
    if (want == channelsTabFor) {
        if (select && listTabs.selected != 5) {
            listTabs.selected = 5;
            listTabs.onChange(5);
        }
        return;
    }
    const bool wasShown = listTabs.selected == 5;
    if (!channelsTabFor.empty() && listTabs.tabs.size() > 5) listTabs.tabs.pop_back();
    channelsTabFor = want;
    if (!want.empty()) listTabs.tabs.push_back(channelsTabName(snap.decoderKind));
    if (select || (wasShown && !want.empty())) {
        listTabs.selected = 5;
        listTabs.onChange(5);
    } else if (wasShown) {
        listTabs.selected = 0;
        listTabs.onChange(0);
    }
}

void Ui::Impl::fillList() {
    list.items.clear();
    if (listTabs.selected == 5 && snap.decoderOn) {
        // The decoder's channels: where what it reads is on the air (Enter tunes and re-plans).
        ListBox::Item note = {app::channelsNote(snap.decoderKind), std::string(), true, app.theme().dim};
        list.items.push_back(note);
        const std::vector<app::Channel>& c = app::channelsFor(snap.decoderKind);
        const double f = radio.settings().frequency;
        channelsTabHz = f;
        // The channel the dial is in (TV: anywhere in its 6-8 MHz, so tuning
        // by hand keeps it marked and selected), else one within 500 Hz.
        const double within = !isTvKind(snap.decoderKind) ? 500 : snap.decoderKind == dec::Kind::Dvbt2 ? 4e6 : 3e6;
        int here = -1;
        for (size_t i = 0; i < c.size(); ++i)
            if (std::fabs(c[i].hz - f) < within && (here < 0 || std::fabs(c[i].hz - f) < std::fabs(c[static_cast<size_t>(here)].hz - f)))
                here = static_cast<int>(i);
        for (size_t i = 0; i < c.size(); ++i) {
            ListBox::Item it = {(static_cast<int>(i) == here ? "\xE2\x96\xB8" : " ") + c[i].name, formatShort(c[i].hz), false, rgb(0, 0, 0)};
            list.items.push_back(it);
        }
        if (here >= 0) {
            list.selected = here + 1;  // (row 0: the note)
            list.ensureVisible();
        }
        return;
    }
    if (listTabs.selected == 0) {
        const std::vector<Band>& b = bands();
        for (size_t i = 0; i < b.size(); ++i) {
            ListBox::Item it = {b[i].name, b[i].group.substr(0, 5), false, rgb(0, 0, 0)};
            list.items.push_back(it);
        }
    } else if (listTabs.selected == 1) {
        for (size_t i = 0; i < store.memories.size(); ++i) {
            const Memory& m = store.memories[i];
            ListBox::Item it = {m.name, formatShort(m.hz) + " " + dsp::modeName(m.mode), false, rgb(0, 0, 0)};
            list.items.push_back(it);
        }
        if (store.memories.empty()) {
            ListBox::Item it = {"(M saves a memory)", std::string(), true, app.theme().dim};
            list.items.push_back(it);
        }
    } else if (listTabs.selected == 4) {
        // The Signal Monitor: one line a signal (Enter tunes to it).
        for (int i = 0; i < radio.monitorCount(); ++i) {
            dsp::MonitorStats st = radio.monitorStats(i);
            std::string name = radio.monitorName(i);
            if (radio.monitorFollowing(i)) name = "\xE2\x86\x94" + name;  // following
            std::string right = st.away ? std::string("out of view")
                                        : std::string(st.on ? "\xE2\x97\x8F" : " ") + fmt("%2.0f dB", st.snr) +
                                              fmt(" %3.0f%%", st.duty * 100);
            ListBox::Item it = {name, right, false, rgb(0, 0, 0)};
            list.items.push_back(it);
            std::string detail = fmt("  %d tx", st.nTx);
            if (st.interval == st.interval) detail += fmt(", every %.1f s", st.interval);
            if (st.driftPerMin == st.driftPerMin && st.driftPerMin != 0) detail += fmt(", %+.1f Hz/min", st.driftPerMin);
            ListBox::Item d = {detail, std::string(), true, app.theme().dim};
            list.items.push_back(d);
        }
        if (radio.monitorCount() == 0) {
            ListBox::Item it = {"(O watches the signal you are on)", std::string(), true, app.theme().dim};
            list.items.push_back(it);
        }
    } else if (listTabs.selected == 3) {
        // Heard: likely bands open (from the locator, or the time zone), then
        // who this station hears, band by band, the last hour (every FT8 /
        // FT4 / WSPR decode).
        {
            double lat = 0, lon = 0;
            bool fromLocator = dsp::locatorToLatLon(store.get("locator"), &lat, &lon);
            if (!fromLocator) {
                std::time_t t = std::time(0);
                std::tm local, utc;
                if (!localtime_r(&t, &local) || !gmtime_r(&t, &utc)) local = utc = std::tm();
                local.tm_isdst = 0;
                int east = static_cast<int>(std::difftime(std::mktime(&local), std::mktime(&utc)) / 60);
                dsp::placeFromUtcOffset(east, &lat, &lon);
            }
            double now = clock.now(pcNow());
            dsp::PropGuide ham = dsp::propagationGuide(now, lat, lon, true, fromLocator);
            dsp::PropGuide bc = dsp::propagationGuide(now, lat, lon, false, fromLocator);
            std::string open, sw;
            for (size_t i = 0; i < ham.open.size(); ++i) open += (i ? ", " : "") + ham.open[i];
            for (size_t i = 0; i < bc.open.size(); ++i) sw += (i ? ", " : "") + bc.open[i];
            ListBox::Item a = {"Open: " + (open.empty() ? std::string("none likely") : open), std::string("ham"), true, app.theme().good};
            list.items.push_back(a);
            if (!ham.possible.empty()) {
                std::string p;
                for (size_t i = 0; i < ham.possible.size(); ++i) p += (i ? ", " : "") + ham.possible[i];
                ListBox::Item b = {"Possible: " + p, std::string(), true, app.theme().dim};
                list.items.push_back(b);
            }
            ListBox::Item c = {"Open: " + (sw.empty() ? std::string("none likely") : sw), std::string("SW"), true, app.theme().good};
            list.items.push_back(c);
            if (!fromLocator) {
                ListBox::Item d = {"(Setup: your locator for a better guess)", std::string(), true, app.theme().dim};
                list.items.push_back(d);
            }
        }
        size_t guideLines = list.items.size();
        std::string text = radio.heardText(pcNow() - clock.offsetAt(pcNow()), 3600, false);
        size_t start = 0;
        while (start < text.size()) {
            size_t nl = text.find('\n', start);
            std::string line = text.substr(start, nl == std::string::npos ? std::string::npos : nl - start);
            if (!line.empty()) {
                ListBox::Item it = {line, std::string(), false, rgb(0, 0, 0)};
                list.items.push_back(it);
            }
            if (nl == std::string::npos) break;
            start = nl + 1;
        }
        if (list.items.size() == guideLines) {
            ListBox::Item it = {"(FT8, FT4 and WSPR decodes show here)", std::string(), true, app.theme().dim};
            list.items.push_back(it);
        }
    } else {
        logCache = Store::readLog(200);
        for (size_t i = 0; i < logCache.size(); ++i) {
            const LogEntry& e = logCache[i];
            ListBox::Item it = {e.utc.substr(5, 11) + " " + (e.station.empty() ? e.notes : e.station), formatShort(e.hz), false,
                                rgb(0, 0, 0)};
            list.items.push_back(it);
        }
        if (logCache.empty()) {
            ListBox::Item it = {"(L logs what you hear)", std::string(), true, app.theme().dim};
            list.items.push_back(it);
        }
    }
    if (list.selected >= static_cast<int>(list.items.size())) list.selected = static_cast<int>(list.items.size()) - 1;
    if (list.selected < 0 && !list.items.empty()) list.selected = 0;
}

void Ui::Impl::saveState() {
    const double rate = obsRunning ? obsBefore.rate : snap.sampleRate;
    stopTour();  // (what is saved is the user's, not the tour's)
    if (gnssBiasBefore >= 0) stopGnss();  // (GNSS given back after a tour, at the end)
    RadioSettings s = radio.settings();
    store.setNumber("frequency", s.frequency);
    store.set("mode", dsp::modeName(s.mode));
    store.setNumber("bandwidth", s.bandwidth);
    store.setNumber("volume", s.volume);
    store.setNumber("squelch", s.squelchDb);
    if (isAutoGain(s.gainDb)) store.set("gain", "auto");
    else store.setNumber("gain", s.gainDb);
    store.setNumber("ppm", s.ppm);
    store.set("stereo", s.stereo ? "1" : "0");
    store.setNumber("deemphasis", s.deemphasisUs);
    store.set("noise_blanker", s.noiseBlanker ? "1" : "0");
    store.setNumber("noise_reduction", s.noiseReduction);
    store.setNumber("hum_filter", s.humFilterHz);
    store.set("auto_notch", s.autoNotch ? "1" : "0");
    store.setNumber("voice_cleaner", s.voiceCleaner);
    store.set("limiter", s.limiter ? "1" : "0");
    // The Settings panel (bias-tee is never saved: it powers the antenna).
    store.set("offset_tuning", s.offsetTuning ? "1" : "0");
    store.set("rtl_agc", s.rtlAgc ? "1" : "0");
    store.setNumber("hackrf_lna", s.stageLna);
    store.setNumber("hackrf_vga", s.stageVga);
    store.set("hackrf_amp", s.stageAmp ? "1" : "0");
    store.set("hackrf_auto_gain", s.stageAutoGain ? "1" : "0");
    store.setNumber("hackrf_filter", s.basebandFilterHz);
    store.set("iq_correction", s.iqCorrection ? "1" : "0");
    store.set("invert_iq", s.invertIq ? "1" : "0");
    store.set("rds", s.rds ? "1" : "0");
    store.set("audio_high_pass", s.audioHighPass ? "1" : "0");
    store.set("audio_low_pass", s.audioLowPass ? "1" : "0");
    if (rate > 0) store.setNumber("sample_rate", rate);
    store.set("theme", themes[themeIndex]);
    store.set("fm_list", fmList);
    store.set("fm_display", setFmDisplay == 1 ? "bottom" : setFmDisplay == 2 ? "off" : "top");
    if (setPlan >= 0 && setPlan < static_cast<int>(plans.size())) store.set("bandplan", plans[static_cast<size_t>(setPlan)].name);
    store.set("bandplan_pos", setPlanPos == 1 ? "bottom" : "top");
    store.set("bandplan_on", setPlanOn ? "1" : "0");
    store.set("colormap", mapIndex < 0 ? std::string() : std::string(colormapName(maps[static_cast<size_t>(mapIndex)])));
    store.setNumber("step", stepIndex);
    store.setNumber("step_match", customStep > 0 && customStepAt == stepIndex ? customStep : 0);
    store.setNumber("zoom", zoom.value);
    store.setNumber("wf_range", wfRange.value);
    store.set("audio_panel", showAudio ? "1" : "0");
    store.set("rec_type", setRecType ? "1" : "0");
    store.set("rec_folder", recFolder);
    store.set("rec_template", recTemplate);
    std::string error;
    store.save(error);  // nothing useful to do with an error at exit
}

// ------------------------------------------------------------------- build --

void Ui::Impl::build() {
    freqText.unit = "MHz";  // on the LCD's glass, after the digits
    toolbar.bar = true;      // one colour side to side: it reads as a menu bar
    // (5 rows: no room for a label under the value, so the value says what it is)
    for (int i = 0; i < kModeCount; ++i) modes.options.push_back(dsp::modeName(kModes[i]));
    modes.onChange = [this](int i) {
        stopScan();
        setMode(kModes[i]);
    };
    dataButton.label = "DATA";
    dataButton.brackets = false;
    dataButton.tooltip = "DATA (0): the sound for digital modes, as a transceiver's USB-D (every decoder turns it on)";
    dataButton.onPress = [this]() { setData(!radio.settings().dataMode); };

    meter.label = "S";
    meter.min = -120;
    meter.max = -10;
    meter.warnAt = -40;
    meter.badAt = -20;
    meter.segmented = true;
    meter.scale.push_back(std::make_pair(-100.0, std::string("-100")));
    meter.scale.push_back(std::make_pair(-80.0, std::string("-80")));
    meter.scale.push_back(std::make_pair(-60.0, std::string("-60")));
    meter.scale.push_back(std::make_pair(-40.0, std::string("-40")));
    meter.scale.push_back(std::make_pair(-20.0, std::string("-20 dB")));
    levelHistory.min = -120;
    levelHistory.max = -10;

    // The audio panel.
    audioSpectrum.showGrid = true;
    audioSpectrum.maxDecimation = true;
    audioSpectrum.xTicks = 6;
    audioSpectrum.yTicks = 2;
    audioSpectrum.yMin = -100;
    audioSpectrum.yMax = 0;
    audioSpectrum.formatX = [](double hz) {
        char b[32];
        if (hz < 999.5) std::snprintf(b, sizeof(b), "%.0f", hz);
        else std::snprintf(b, sizeof(b), "%gk", std::floor(hz / 10 + 0.5) / 100);
        return std::string(b);
    };
    audioSpectrum.formatY = [](double v) { return fmt("%.0f", v); };
    // RTTY by hand (D39): drag S or M to move that tone, between them to
    // move both; one dragged past the other flips the polarity.
    audioSpectrum.onMouse = [this](double x, double, const Event& e) {
        using terminal::MouseAction;
        using terminal::MouseButton;
        double mk = 0, sp = 0;
        if (e.button != MouseButton::Left) return;
        if (!rttyTones(mk, sp)) {  // any other decoder: its markers (D39)
            if (!snap.decoderOn) return;
            const dec::Kind kind = snap.decoderKind;
            if (e.action == MouseAction::Release) {
                decDragKey.clear();
                return;
            }
            if (e.action == MouseAction::Press) {
                const Rect a = audioSpectrum.plotArea();
                const double perCol = a.width > 1 ? (audioSpectrum.xMax - audioSpectrum.xMin) / a.width : 1;
                const std::vector<AudioMarker> am = audioMarkers(kind, decValues, snap.decoder);
                decDragKey.clear();
                double best = kDragColumns * perCol;
                for (size_t i = 0; i < am.size(); ++i)
                    if (!am[i].key.empty() && std::fabs(x - am[i].hz) <= best) {
                        best = std::fabs(x - am[i].hz);
                        decDragKey = am[i].key;
                        decDragOffset = am[i].offset;
                    }
                return;
            }
            if (e.action == MouseAction::Drag && !decDragKey.empty()) {
                decValues.numbers[decDragKey] = clampDecoderValue(kind, decDragKey, x - decDragOffset);
                applyDecoderValues();
            }
            return;
        }
        if (e.action == MouseAction::Release) {
            rttyDrag = 0;
            return;
        }
        if (e.action == MouseAction::Press) {
            const Rect a = audioSpectrum.plotArea();
            const double perCol = a.width > 1 ? (audioSpectrum.xMax - audioSpectrum.xMin) / a.width : 1;
            const double near = kDragColumns * perCol;
            rttyDrag = std::fabs(x - sp) <= near ? 1 : std::fabs(x - mk) <= near ? 2
                     : (x > std::min(mk, sp) && x < std::max(mk, sp)) ? 3 : 0;
            rttyDragFrom = x;
            rttyDragMark = mk;
            rttyDragSpace = sp;
            return;
        }
        if (e.action != MouseAction::Drag || rttyDrag == 0) return;
        double m = rttyDragMark, s2 = rttyDragSpace;
        if (rttyDrag == 1) s2 = x;
        else if (rttyDrag == 2) m = x;
        else {
            m += x - rttyDragFrom;
            s2 += x - rttyDragFrom;
        }
        const bool wasReversed = rttyDragMark < rttyDragSpace, reversedNow = m < s2;
        rtty.manual = true;
        rtty.mark = m;
        rtty.space = s2;
        // The panel follows the drag: crossing sets the polarity; the shift is now the distance.
        if (wasReversed != reversedNow || rtty.polarity != 0) rtty.polarity = reversedNow ? 2 : 1;
        applyRtty();
    };
    {
        Plot::Series as;
        as.fill = true;  // (drawn filled only with Trace: Filled)
        as.useColor = false;
        as.color = rgb(0, 0, 0);
        audioSpectrum.series.push_back(as);
        Plot::Series wave;
        wave.fill = false;
        wave.useColor = false;
        wave.color = rgb(0, 0, 0);
        audioScope.series.push_back(wave);
    }
    audioScope.showAxes = false;
    audioScope.showGrid = true;
    audioScope.xTicks = 4;
    audioScope.yTicks = 2;
    // The scope follows the sound's size (quiet audio still shows its
    // shape): up at once, down slowly; the meters give the level.
    audioScope.setAutoRange(true, 0.05, 0.01);
    audioLevels.setChannels({"L", "R"}).setRange(-60, 0).setZones(-12, -1);

    waterfall.keepRows = 300;  // the last 300 rows, for Snapshot
    spectrum.showGrid = true;
    spectrum.maxDecimation = true;
    spectrum.xTicks = 6;
    spectrum.yTicks = 4;
    spectrum.formatX = [this](double hz) {
        // Enough decimals that neighbouring ticks differ (a 5 kHz scope:
        // ticks 833 Hz apart, 7.0583 then 7.0592).
        const double tick = std::fabs(spectrum.xMax - spectrum.xMin) / std::max(1, spectrum.xTicks);
        char b[32];
        if (hz >= 1e6) {
            int d = tick > 0 ? static_cast<int>(std::ceil(-std::log10(tick / 1e6) - 1e-9)) : 3;
            std::snprintf(b, sizeof(b), "%.*f", std::max(3, std::min(6, d)), hz / 1e6);
        } else {
            int d = tick > 0 ? static_cast<int>(std::ceil(-std::log10(tick / 1e3) - 1e-9)) : 1;
            std::snprintf(b, sizeof(b), "%.*fk", std::max(1, std::min(3, d)), hz / 1e3);
        }
        return std::string(b);
    };
    spectrum.formatY = [](double v) { return fmt("%.0f", v); };
    Plot::Series series;
    series.fill = true;  // (drawn filled only with Trace: Filled)
    series.useColor = false;
    series.color = rgb(0, 0, 0);
    spectrum.series.push_back(series);
    Plot::Series peak;  // peak hold (View menu)
    peak.fill = false;
    peak.useColor = true;
    peak.color = rgb(0, 0, 0);
    spectrum.series.push_back(peak);
    spectrum.onMouse = [this](double x, double, const Event& e) {
        using terminal::MouseAction;
        using terminal::MouseButton;
        if (e.button == MouseButton::WheelUp) tune(stepped(1), false);
        else if (e.button == MouseButton::WheelDown) tune(stepped(-1), false);
        else if (e.button == MouseButton::Left && (e.action == MouseAction::Press || e.action == MouseAction::Drag)) {
            stopScan();
            tune(x);
        }
    };
    waterfall.onMouse = [this](double f, const Event& e) {
        using terminal::MouseAction;
        using terminal::MouseButton;
        if (e.button == MouseButton::WheelUp) tune(stepped(1), false);
        else if (e.button == MouseButton::WheelDown) tune(stepped(-1), false);
        else if (e.button == MouseButton::Left && (e.action == MouseAction::Press || e.action == MouseAction::Drag)) {
            stopScan();
            tune(winLow + f * (winHigh - winLow));
        }
    };
    // The decoder panel's pages; a click on any title opens the decoder menu.
    decText.setMarkup(false);  // decoded text is shown as it is
    varaText.setMarkup(false);
    varaInfo.wrap = true;
    varaText.setBorder(Border::None);
    decServiceText.setMarkup(false);
    decServiceText.setBorder(Border::None);
    decText.setOnTitleClick([this]() { openDecoderMenu(); });
    // ISDB-T: the picture, the programme, the signal
    tvPanel.title = "TV";
    tvPanel.onTitleClick = [this]() { openDecoderMenu(); };
    tvPicture.keepAspect = true;
    {
        const std::string px = store.get("tv_pixels", "half");
        tvPicture.mode = px == "quadrants" ? PixelMode::Quadrants
                         : px == "braille" ? PixelMode::Braille
                         : px == "dots"    ? PixelMode::Dots
                                           : PixelMode::HalfBlocks;
    }
    tvNow.wrap = true;
    tvNoPicture.align = Align::Center;
    tvNoPicture.wrap = true;
    tvMini.keepAspect = true;
    tvMiniNote.align = Align::Center;
    tvMiniNote.wrap = true;
    tvMiniPanel.title = "TV";
    tvMiniPanel.onTitleClick = [this]() { openDecoderMenu(); };
    tvSignal.title = "signal";
    tvSignal.addColumn("", 9);
    tvSignal.addColumn("", 26);
    tvIq.title = "constellation";
    tvIq.setRange(1.5).setAxes(true);
    // JS8: band activity, call activity, messages
    // The emergency panel (D61).
    emgPanel.title = "EMERGENCY";
    emgChannelsPanel.title = "Channels: 1-9 or a click";
    emgRxPanel.title = "Received";
    emgLog.title = "Log (UTC)";  // (its own frame)
    emgClock.font = Font::Font3x5;
    emgClock.mode = PixelMode::Quadrants;
    emgClock.scale = kEmergencyClockScale;
    emgRec.font = Font::Font3x5;
    emgRec.mode = PixelMode::Quadrants;
    emgRec.scale = kEmergencyClockScale;
    emgRec.align = Align::Right;
    for (int i = 0; i < kEmergencyBigLines; ++i) {
        emgBig[i].font = Font::Font3x5;
        emgBig[i].mode = PixelMode::Quadrants;
    }
    emgChannels.border = false;
    emgChannels.onSelect = [this](int i) { emergencyTune(i); };
    emgChannels.onActivate = [this](int i) { emergencyTune(i); };
    emgLog.setMarkup(false);
    emgLog.setMaxLines(kEmergencyLogLines);
    emgLog.setPlaceholder("every tune, received line, note and form, with the UTC time");
    emgRegion.onPress = [this]() { cycleEmergencyRegion(); };
    emgWatch.setLabel("Crisis watch");
    emgWatch.onPress = [this]() {
        if (obsRunning) stopTour();
        else startTour(true);
    };
    setUpAlerts(emgAlerts);
    obsPanel.onTour = [this]() {
        if (!obsRunning) startTour(observatory.crisis());
        else observatory.setMode(obs::Mode::Tour);
    };
    obsPanel.onPause = [this]() { pauseTour(); };
    obsPanel.onSkip = [this]() {
        if (obsRunning) observatory.skip(pcNow());
    };
    obsPanel.onBand = [this](int band) {
        if (!obsRunning) startTour(observatory.crisis());
        if (obsRunning) observatory.hold(band < 0 ? observatory.current() : band);
    };
    obsPanel.onRegion = [this]() { cycleObservatoryRegion(); };
    obsPanel.onCrisis = [this]() { observatory.setCrisis(!observatory.crisis()); };
    obsPanel.onOrbits = [this]() {
        std::string why;
        say(sky.fetch(why) ? "fetching satellite orbits from celestrak.org (with curl) ..." : why);
    };
    obsPanel.onClose = [this]() { toggleObservatory(); };
    obsPanel.onSatellite = [this](int id) { obsPanel.globe.select(id); };
    emgKeys.text = " 1-9 tune \xC2\xB7 A what is this? \xC2\xB7 L note \xC2\xB7 M ICS-213 \xC2\xB7 R record \xC2\xB7 E / Esc back (the log and recording go on)";
    emgForm.text("Incident", &emgIcs.incident)
        .text("To", &emgIcs.to)
        .text("From", &emgIcs.from)
        .text("Subject", &emgIcs.subject)
        .text("Date", &emgIcs.date)
        .text("Time", &emgIcs.time)
        .text("Message", &emgIcs.message)
        .text("Approved by", &emgIcs.approvedBy)
        .text("Reply", &emgIcs.reply)
        .button("Save", [this]() { saveIcs213(); })
        .button("Cancel", [this]() { closeIcs213(); });
    js8Panel.title = "JS8";
    restoreSplit(js8Split, "split_js8", 0.6);
    js8Split.onBorder = true;   // (on band activity's bottom border)
    js8Split.minFirst = js8Split.minSecond = 4;
    restoreSplit(sideSplit, "split_side", 1.0 / 3);
    sideSplit.onBorder = true;
    sideSplit.minFirst = 8;
    sideSplit.minSecond = 10;
    // The tone waterfall: a scale on top, the theme's colours (as the band
    // waterfall), its bars' sizes from the store.
    toneWaterfall.showScale = true;
    toneIq.setRange(kToneIqRange).setAxes(true).setDensity(false).setTitle("constellation");   // (one bright colour: few dots per spot would be dark in a colormap)
    toneWaterfall.formatScale = [](double hz) {
        const double kKilo = 1000;
        char b[16];
        if (hz < kKilo) std::snprintf(b, sizeof b, "%.0f", hz);
        else std::snprintf(b, sizeof b, "%gk", std::floor(hz / kKilo * 10 + 0.5) / 10);
        return std::string(b);
    };
    toneTitle.text = "Tones";
    toneTitle.tooltip = "the decoder's audio, 0 Hz to the audio panel's span: callsigns at their tones, a line at each slot";
    showTones = store.get("tone_waterfall", "1") == "1";
    showBandWaterfall = store.get("band_waterfall", "1") == "1";
    restoreSplit(toneDecSplit, "split_tone_decoder", 1 - kDecoderPanelPercent / 100);
    toneRows = store.has("tone_rows") ? static_cast<int>(store.getNumber("tone_rows", -1)) : -1;
    if (toneRows < kMinToneRows || toneRows > kMaxStoredRows) toneRows = -1;
    todayDecSplit.fraction = toneDecSplit.fraction;
    todayDecSplit.minFirst = kMinBandRows;
    todayDecSplit.minSecond = kMinToneDecoderRows;
    {
        Splitter* both[] = {&toneDecSplit, &todayDecSplit};
        for (size_t i = 0; i < 2; ++i)
            both[i]->onChange = [this](double v) {
                toneDecSplit.fraction = todayDecSplit.fraction = v;
                store.setNumber("split_tone_decoder", v);
            };
    }
    restoreRows(stripRows, "tone_strip_rows", kStripRows, kMinStripRows);
    restoreRows(bigToneRows, "tone_big_rows", kDefaultBigToneRows, kMinToneRows);
    {
        Splitter* bars[] = {&toneBandSplit, &stripSplit, &bigToneSplit};
        for (size_t i = 0; i < sizeof bars / sizeof bars[0]; ++i) bars[i]->onChange = [this](double) { toneBarsMoved = true; };
    }
    js8Panel.onTitleClick = [this]() { openDecoderMenu(); };
    js8Activity.title = "band activity";
    js8Activity.addColumn("Offset", 6, Align::Right);
    js8Activity.addColumn("Spd", 3);
    js8Activity.addColumn("Age", 4, Align::Right);
    js8Activity.addColumn("SNR", 4, Align::Right);
    js8Activity.addColumn("Text", 0);
    js8Activity.sortable = false;
    js8Calls.title = "call activity";
    js8Calls.addColumn("Callsign", 9);
    js8Calls.addColumn("Age", 4, Align::Right);
    js8Calls.addColumn("SNR", 4, Align::Right);
    js8Calls.addColumn("Grid", 6);
    js8Calls.addColumn("km", 6, Align::Right);
    js8Calls.addColumn("Offset", 6, Align::Right);
    js8Calls.onSelect = [this](int row) {  // a station picked: its messages only
        if (row < 0 || row >= static_cast<int>(js8Calls.rows.size()) || js8Calls.rows[static_cast<size_t>(row)].empty()) return;
        js8Call = js8Calls.rows[static_cast<size_t>(row)][0];
        js8At = -1e9;
    };
    js8Calls.onActivate = [this](int) {  // Enter on the picked station: every message again
        js8Call.clear();
        js8Calls.selected = -1;
        js8At = -1e9;
    };
    js8Messages.title = "messages";
    js8Messages.setPlaceholder("Messages heard appear here, put together from their frames.");
    // ADS-B: the map, the table, the events
    adsbPanel.title = "ADS-B";
    adsbPanel.onTitleClick = [this]() { openDecoderMenu(); };
    adsbLog.setMarkup(false);
    adsbLog.title = "events";
    adsbTable.title = "aircraft";
    adsbTable.addColumn("Flight", 8);
    adsbTable.addColumn("ICAO", 6);
    adsbTable.addColumn("Sqk", 4);
    adsbTable.addColumn("Alt ft", 6, Align::Right);
    adsbTable.addColumn("kt", 4, Align::Right);
    adsbTable.addColumn("Trk", 4, Align::Right);
    adsbTable.addColumn("V/S", 6, Align::Right);
    adsbTable.addColumn("km", 5, Align::Right);
    adsbTable.addColumn("Seen", 4, Align::Right);
    adsbTable.addColumn("Msgs", 5, Align::Right);
    adsbTable.onSelect = [this](int row) {  // a row picked: that aircraft, centred on the map
        if (row < 0 || row >= static_cast<int>(adsbTable.rows.size()) || adsbTable.rows[static_cast<size_t>(row)].size() < 2) return;
        selectAdsb(static_cast<std::uint32_t>(std::strtoul(adsbTable.rows[static_cast<size_t>(row)][1].c_str(), 0, 16)), true);
    };
    setupWorld(adsbWorld, "adsb_globe");
    setupWorld(ft8World, "ftx_globe");
    setupWorld(gnssPanel.world, "gnss_globe");
    adsbMap.setRings(-1);
    adsbMap.onSelect = [this](int i) {  // a click on an aircraft on the map: its row
        if (i < 0 || i >= static_cast<int>(adsbMarkerIcao.size())) return;
        selectAdsb(adsbMarkerIcao[static_cast<size_t>(i)], false);
    };
    adsbCardPanel.title = "nearest";
    adsbCountsPanel.title = "airspace";
    adsbComingPanel.title = "coming up \xC2\xB7 passing near you";
    adsbCallsign.font = Font::Font3x5;
    adsbCallsign.mode = PixelMode::Quadrants;
    adsbCard.wrapValues = false;
    adsbCounts.wrapValues = false;
    adsbCounts.keyWidth = 15;
    adsbComing.addColumn("Flight", 8);
    adsbComing.addColumn("Alt ft", 6, Align::Right);
    adsbComing.addColumn("km", 4, Align::Right);
    adsbComing.addColumn("Pass", 4, Align::Right);
    adsbComing.addColumn("min", 4, Align::Right);
    adsbComing.onSelect = [this](int row) {
        if (row >= 0 && row < static_cast<int>(adsbComingIcao.size())) selectAdsb(adsbComingIcao[static_cast<size_t>(row)], true);
    };
    setupFtxDash();
    ft8Panel.title = "map";
    ft8Map.setRings(-1);
    ft8Map.onSelect = [this](int i) {  // a click on a station: what is known of it
        if (i < 0 || i >= static_cast<int>(ft8Spots.size())) return;
        const Radio::HeardSpot& s = ft8Spots[static_cast<size_t>(i)];
        ft8SelectedCall = s.call;
        ft8Map.selected = i;
        std::string line = s.call + " " + s.grid + " \xC2\xB7 " + std::to_string(s.snr) + " dB \xC2\xB7 " + s.proto + " " + s.band;
        double hl = 0, ho = 0;
        if (radio.heardHome(hl, ho)) {
            double km = 0, deg = 0;
            dec::Locator::distanceBearing(hl, ho, s.lat, s.lon, km, deg);
            line += " \xC2\xB7 " + fmt("%.0f km", km) + " at " + fmt("%.0f\xC2\xB0", deg);
        }
        say(line);
    };
    decStrip.setOnTitleClick([this]() { openDecoderMenu(); });
    decPicture.setOnTitleClick([this]() { openDecoderMenu(); });
    {
        const std::string px = store.get("picture_pixels", "half");
        for (int i = 0; i < kPictureModeCount; ++i)
            if (px == kPictureModeNames[i]) decPicture.mode = kPictureModes[i];
    }
    decServicesPanel.onTitleClick = [this]() { openDecoderMenu(); };
    decVaraPanel.onTitleClick = [this]() { openDecoderMenu(); };
    varaTimeline.lanes = {"data", "call", "control", "tone"};
    varaTimeline.units = "s";
    varaTimeline.onSelect = [this](int span) {
        if (span >= 0 && span < static_cast<int>(varaSpanEvent.size())) varaSelected = varaSpanEvent[static_cast<size_t>(span)];
        varaShownLooks = ~0u;  // draw the selection at once
    };
    varaIq.setRange(1.6).setTitle("constellation");
    varaTrace.setYRange(0, 128);
    varaSpectrum.setColormap(Colormap::Inferno);
    decStrip.setRows(-1);
    decServices.border = false;
    decServices.onSelect = [this](int i) {  // a click (or the arrows) chooses the station
        if (i < 0 || i >= static_cast<int>(services.size()) || services[static_cast<size_t>(i)].selected) return;
        unsigned id = services[static_cast<size_t>(i)].id;
        radio.decoderCommand([id](dec::Decoder& d) { d.selectService(id); });
        say("station chosen");
    };
    listTabs.tabs.push_back("Bands");
    listTabs.tabs.push_back("Memories");
    listTabs.tabs.push_back("Log");
    listTabs.tabs.push_back("Heard");
    listTabs.tabs.push_back("Monitor");
    listTabs.onChange = [this](int) {
        list.selected = 0;
        fillList();
    };
    list.border = false;
    list.onActivate = [this](int i) {
        stopScan();
        if (listTabs.selected == 0) {
            const Band& band = bands()[static_cast<size_t>(i)];
            std::map<std::string, double>::const_iterator mem = store.bandMemory.find(band.name);
            double f = mem != store.bandMemory.end() && mem->second >= band.low && mem->second <= band.high ? mem->second : band.start;
            radio.setMode(band.mode);
            for (int k = 0; k < kStepCount; ++k)
                if (std::fabs(kSteps[k] - band.step) < 1) setStepIndex(k);
            tune(f, false);
            dec::Kind kind;
            if (!band.decoder.empty() && dec::parseKind(band.decoder, kind) && !(snap.decoderOn && snap.decoderKind == kind)) startDecoder(kind);
        } else if (listTabs.selected == 1 && i < static_cast<int>(store.memories.size())) {
            const Memory& m = store.memories[static_cast<size_t>(i)];
            radio.setMode(m.mode);
            if (m.bandwidth > 0) radio.setBandwidth(m.bandwidth);
            tune(m.hz, false);
        } else if (listTabs.selected == 2 && i < static_cast<int>(logCache.size())) {
            tune(logCache[static_cast<size_t>(i)].hz, false);
        } else if (listTabs.selected == 4 && i / 2 < radio.monitorCount()) {  // two lines a signal
            tune(radio.monitorCentre(i / 2), false);
        } else if (listTabs.selected == 5 && snap.decoderOn && i >= 1) {  // row 0 is the note
            const dec::Kind kind = snap.decoderKind;
            const std::vector<app::Channel>& c = app::channelsFor(kind);
            if (static_cast<size_t>(i - 1) < c.size()) {
                tune(c[static_cast<size_t>(i - 1)].hz, false);
                startDecoder(kind);  // the mode, filter and shift for this frequency (AX.25: 300 Bd on HF)
                fillList();
                list.selected = i;
            }
        }
        syncControls();
        app.clearFocus();
    };

    volume.step = 5;
    volume.format = [](double v) { return fmt("%.0f%%", v); };
    volume.onChange = [this](double v) { radio.setVolume(v / 100.0); };
    squelch.step = 1;
    squelch.format = [](double v) { return v <= -120 ? std::string("off") : fmt("%.0f dB", v); };
    squelch.onChange = [this](double v) { radio.setSquelch(v <= -120 ? -200 : v); };
    gain.min = 0;
    gain.max = gainSteps.empty() ? 1 : static_cast<double>(gainSteps.size() - 1);
    gain.step = 1;
    gain.value = gain.max * 0.7;
    gain.format = [this](double v) {
        if (isAutoGain(radio.currentGainDb())) return std::string("auto");
        size_t i = static_cast<size_t>(v + 0.5);
        return gainSteps.empty() ? std::string("-") : fmt("%.1f dB", gainSteps[std::min(i, gainSteps.size() - 1)]);
    };
    gain.onChange = [this](double v) {
        if (gainSteps.empty()) return;
        size_t i = std::min(static_cast<size_t>(v + 0.5), gainSteps.size() - 1);
        radio.setGain(gainSteps[i]);
        autoGain.checked = false;
    };
    autoGain.onChange = [this](bool on) {
        if (radio.hasGainStages()) radio.setStageAutoGain(on);
        else if (on) radio.setGain(kAutoGain);
        else if (!gainSteps.empty()) radio.setGain(gainSteps[std::min(static_cast<size_t>(gain.value + 0.5), gainSteps.size() - 1)]);
    };
    bandwidth.format = [](double v) { return formatShort(v); };
    bandwidth.onChange = [this](double v) { radio.setBandwidth(v); };
    setupControlBar();
    recFolder = store.get("rec_folder", ".");
    recTemplate = store.get("rec_template", recTemplate);
    setRecType = store.get("rec_type", "0") == "1" ? 1 : 0;
    setOffsetMhz = store.getNumber("upconverter", 0) / 1e6;
    setOffsetMode = offsetModeFor(setOffsetMhz);
    {
        const std::string tr = store.get("trace", "shaded");
        setTrace = tr == "line" ? 0 : tr == "filled" ? 2 : tr == "ascii" ? 3 : tr == "ascii_line" ? 4 : tr == "dots" ? 5 : 1;
        const std::string tc = store.get("trace_color", "theme");
        setTraceColor = 0;  // (an unknown name: the theme's)
        for (int i = 0; i < kTraceColorCount; ++i)
            if (tc == kTraceColors[i].name) setTraceColor = i + 1;
    }
    applyTraceColor();
    loadRtty();
    loadDecoderValues();
    applyTrace();
    // Frequency Manager and band plan (D36, D37).
    store.ensureList(kDefaultList);
    fmList = store.get("fm_list", kDefaultList);
    if (!store.findList(fmList)) fmList = store.lists.empty() ? std::string(kDefaultList) : store.lists[0].name;
    const std::string fmd = store.get("fm_display", "top");
    setFmDisplay = fmd == "bottom" ? 1 : fmd == "off" ? 2 : 0;
    fmBox.border = false;
    fmBox.onActivate = [this](int) { fmApply(); };
    {
        std::vector<std::string> problems;
        plans = loadBandPlans(&problems);
        if (!problems.empty()) say("band plan not read: " + printable(problems[0], false, 120));
        const std::string want = store.get("bandplan", "General");
        for (size_t i = 0; i < plans.size(); ++i)
            if (plans[i].name == want) setPlan = static_cast<int>(i);
        setPlanPos = store.get("bandplan_pos", "top") == "bottom" ? 1 : 0;
        setPlanOn = store.get("bandplan_on", "1") == "1";
    }
    buildSettings();
    zoom.step = 1;
    zoom.format = [](double v) { return fmt("x%.0f", std::pow(2.0, std::floor(v + 0.5))); };
    wfFloor.step = 1;
    wfFloor.format = [](double v) { return fmt("%.0f dB", v); };
    wfFloor.onChange = [this](double) { autoFloor = false; };
    wfRange.step = 1;
    wfRange.format = [](double v) { return fmt("%.0f dB", v); };
    stereo.onChange = [this](bool on) { radio.setStereo(on); };
    biasTee.onChange = [this](bool on) {
        if (!on) {
            radio.setBiasTee(false);
            return;
        }
        biasTee.checked = false;  // (stays off unless confirmed, D71)
        askBiasTee();
    };

    headerBack.border = Border::None;
    Slider* sliders[] = {&volume, &squelch, &gain, &bandwidth, &zoom, &wfFloor, &wfRange};
    // In the Settings form, whose label column names them.
    for (size_t i = 0; i < 7; ++i) {
        sliders[i]->label.clear();
        sliders[i]->labelWidth = 0;
    }
    autoGain.label.clear();
    stereo.label.clear();
    biasTee.label.clear();
    registerActions();
    buildLayout();
    syncControls();
    fillList();
    if (store.values.empty() && options.decoder.empty())
        showMessageLater = true;
    dec::Kind k;
    std::string want = !options.decoder.empty() ? options.decoder : store.get("decoder");
    if (!want.empty() && dec::parseKind(want, k)) startDecoder(k);
}

// ------------------------------------------------------------------ layout --

// Where everything goes, said once; Graphicx recomputes it every frame
// (window size, hidden panels, a toolbar that wraps).  Narrow windows
// (< 90 columns) have no side panel: its actions are in the menus.
// A splitter's place from the store (key), else `fallback`; saved there after each drag.
void Ui::Impl::restoreSplit(Splitter& s, const char* key, double fallback) {
    const double f = store.getNumber(key, fallback);
    s.fraction = f >= 0.05 && f <= 0.95 ? f : fallback;
    const std::string k = key;
    s.onChange = [this, k](double v) { store.setNumber(k, v); };
}

// A size in rows from the store (key), else `fallback`; saved by syncToneBars().
void Ui::Impl::restoreRows(int& rows, const char* key, int fallback, int least) {
    const double r = store.getNumber(key, fallback);
    rows = r >= least && r <= kMaxStoredRows ? static_cast<int>(r) : fallback;
}

namespace {

// A split's room for its two panes (its area less the bar's row).
int roomOf(const Splitter& s) { return std::max(0, s.area().height - (s.onBorder ? 0 : kBarRows)); }
// The rows its first (or second) pane has now.
int paneRows(const Splitter& s, bool first) {
    const int room = roomOf(s), a = s.firstLength(room);
    return first ? a : room - a;
}
// The fraction that gives its first (or second) pane `rows`.
double fractionFor(const Splitter& s, int rows, bool first) {
    const int room = roomOf(s);
    if (room <= 0) return s.fraction;
    return static_cast<double>(first ? rows : room - rows) / room;
}
int clampRows(int v, int least, int most) { return std::max(least, std::min(most, v)); }

}  // namespace

// The tone waterfall's slot lines: FT8 15 s, FT4 7.5 s, JS8 the period of
// its first submode on (Normal 15 s unless switched off), MTX none.
double Ui::Impl::toneSlotSeconds() const {
    if (!snap.decoderOn) return 0;   // (no decoder: no slots; the kind may be the last one's)
    switch (snap.decoderKind) {
        case dec::Kind::Ft8: return dec::ftx::protocolInfo(dec::ftx::Protocol::Ft8).slotSeconds;
        case dec::Kind::Ft4: return dec::ftx::protocolInfo(dec::ftx::Protocol::Ft4).slotSeconds;
        case dec::Kind::Js8: {
            const unsigned mask = js8Submodes(decValues);
            for (int m = 0; m < dec::js8::kSubmodes; ++m)
                if (mask & (1u << m)) return dec::js8::submodeInfo(static_cast<dec::js8::Submode>(m)).period;
            return 0;
        }
        default: return 0;
    }
}

// A decode's colour (D58): a CQ the theme's good, a call to you bad, a
// goodbye dim, anything else the text colour.
Rgb Ui::Impl::decodeColour(DecodeClass c, const Theme& t) const {
    switch (c) {
        case DecodeClass::Cq: return t.good;
        case DecodeClass::ToMe: return t.bad;
        case DecodeClass::Bye: return t.dim;
        default: return t.text;
    }
}

// The rows Radio made since the last frame, onto the tone waterfall: 0 Hz to
// the audio panel's span, the band waterfall's colours and range, a line on
// the first row of each slot.
void Ui::Impl::updateToneRows(const Theme& t) {
    const bool on = toneOn();
    if (!on || toneKind != snap.decoderKind) {   // off, or another decoder: start clean
        if (toneWasOn) {
            radio.setToneWaterfall(false, 0);
            toneWaterfall.clear();
            toneTimes.clear();
            haveToneNoise = haveToneSlot = false;
            toneSpan = 0;
            toneIqTrail.clear();
            toneIq.points.clear();
            tonePeakHz = 0;
        }
        toneWasOn = false;
        toneKind = snap.decoderKind;
        if (!on) return;
    }
    const double span = audioSpan();
    if (!toneWasOn || span != toneSpan) radio.setToneWaterfall(true, span);
    if (toneWasOn && span != toneSpan) {   // a new width: old rows would not line up
        toneWaterfall.clear();
        toneTimes.clear();
    }
    toneWasOn = true;
    toneSpan = span;
    toneWaterfall.scaleMin = 0;
    toneWaterfall.scaleMax = span;
    toneWaterfall.scaleTicks = audioSpanTicks;   // (the audio panel's round steps)
    toneWaterfall.useThemeMap = mapIndex < 0;
    if (mapIndex >= 0) toneWaterfall.map = maps[static_cast<size_t>(mapIndex)];
    std::vector<dsp::ToneRow> rows;
    radio.takeToneRows(rows);
    const double slot = toneSlotSeconds();
    for (size_t i = 0; i < rows.size(); ++i) {
        const dsp::ToneRow& r = rows[i];
        if (r.binHz <= 0 || r.db.empty()) continue;
        const size_t n = std::min(r.db.size(), static_cast<size_t>(span / r.binHz) + 1);
        std::vector<float> values(r.db.begin(), r.db.begin() + static_cast<long>(n));
        std::vector<float> sorted(values);
        const size_t at = static_cast<size_t>(sorted.size() * kNoisePercentile);
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(at), sorted.end());
        toneNoise = haveToneNoise ? toneNoise + kNoiseFollow * (sorted[at] - toneNoise) : sorted[at];
        haveToneNoise = true;
        // The WF floor slider moved away from the band's noise moves this
        // floor as much; the WF range slider is the range.
        const double moved = haveBandNoise ? wfFloor.value - (bandNoise - kFloorBelowNoiseDb) : 0;
        toneWaterfall.low = toneNoise - kFloorBelowNoiseDb + moved;
        toneWaterfall.high = toneWaterfall.low + wfRange.value;
        toneWaterfall.addRow(values);
        size_t peak = static_cast<size_t>(kToneIqLowHz / r.binHz);
        for (size_t k = peak; k < values.size(); ++k)
            if (values[k] > values[peak]) peak = k;
        tonePeakHz = peak < values.size() ? peak * r.binHz : 0;
        const double when = clock.now(r.time);   // (decodes' slots are in true UTC)
        toneTimes.push_front(when);
        while (toneTimes.size() > kMaxToneTimes) toneTimes.pop_back();
        if (slot > 0) {
            const long long k = static_cast<long long>(std::floor(when / slot));
            if (haveToneSlot && k != toneSlot) toneWaterfall.markRow(t.dim);
            toneSlot = k;
            haveToneSlot = true;
        }
    }
    updateToneIq();
}

// The live constellation (D74): the sound at the decoder's tone (else the
// strongest one of the newest tone row), the last frames kept as a trail.
void Ui::Impl::updateToneIq() {
    if (!toneIqFits()) return;
    const bool decoderTone = snap.decoderOn && snap.decoder.toneHz > 0 && std::isfinite(snap.decoder.toneHz);
    const double tone = decoderTone ? snap.decoder.toneHz : tonePeakHz;
    radio.toneIq(tone, decoderTone ? snap.decoder.baud : 0, toneIqDots);
    std::vector<Scatter::Point> frame;
    frame.reserve(toneIqDots.size());
    for (size_t i = 0; i < toneIqDots.size(); ++i) {
        const Scatter::Point p = {toneIqDots[i].real(), toneIqDots[i].imag()};
        frame.push_back(p);
    }
    toneIqTrail.push_front(frame);
    while (toneIqTrail.size() > kToneIqFrames) toneIqTrail.pop_back();
    toneIq.points.clear();
    for (size_t i = 0; i < toneIqTrail.size(); ++i) toneIq.points.insert(toneIq.points.end(), toneIqTrail[i].begin(), toneIqTrail[i].end());
    toneIq.title = tone > 0 && !toneIqDots.empty() ? fmt("constellation %.0f Hz", tone) : std::string("constellation");
}

bool Ui::Impl::todayAudioRoom() {
    const Rect sc = app.screen();
    const int mainH = sc.height - 2 - std::max(3, freqText.digitHeight) - (freqText.digitHeight > 3 ? 1 : 0) - toolbar.preferredSize(sc.width, 0).height - (sc.width >= 120 ? 1 : 2);  // (the row under a tall dial; the control bar)
    const int decH = decoderShown ? (paneRows(todayDecSplit, false) > 0 ? paneRows(todayDecSplit, false) : std::max(5, mainH / 3)) : 0;   // (as dragged)
    return mainH - decH >= kTodayAudioMinRows;
}

// A decode's label on the tone waterfall: at its audio frequency, on the
// row of its slot's end (the newest row made by then), in its line's colour.
void Ui::Impl::labelTone(const ToneDecode& d, Rgb colour) {
    if (d.label.empty() || d.slotEnd <= 0 || toneSpan <= 0 || toneTimes.empty()) return;
    if (!(d.hz >= 0 && d.hz <= toneSpan)) return;
    size_t ago = 0;
    while (ago < toneTimes.size() && toneTimes[ago] > d.slotEnd) ++ago;
    if (ago >= toneTimes.size()) return;   // before the first row kept
    toneWaterfall.labelRow(d.hz / toneSpan, d.label, colour, static_cast<int>(ago));
}

// The bars of the tone waterfall (D58), before each frame.  A drag since
// the last frame becomes rows (normal view: bar 1, the tone waterfall's;
// big panel: the strip's and the tone waterfall's), the layout is
// measured, and each fraction is set again from the rows.  Normal view:
// bar 2 keeps its fraction (the decoder panel's share) and the band view
// takes what is left, so only the band view grows or shrinks with it.
void Ui::Impl::syncToneBars() {
    const bool normal = toneNormal(), big = toneOn() && bigTonePage();
    if (!normal && !big) return;
    // 1. drags (the areas are the last frame's, as the drag's)
    if (normal && toneBandSet >= 0 && toneBandSplit.fraction != toneBandSet && roomOf(toneBandSplit) > 0) {
        const int now = paneRows(toneBandSplit, false);
        if (now != toneRowsNow) toneRows = now;
    }
    if (big && stripSet >= 0 && stripSplit.fraction != stripSet && roomOf(stripSplit) > 0) {
        const int now = paneRows(stripSplit, true);
        if (now != stripRowsNow) stripRows = now;   // (the tone waterfall keeps the rows it asked for)
    }
    if (big && bigToneSet >= 0 && bigToneSplit.fraction != bigToneSet && roomOf(bigToneSplit) > 0) {
        const int now = paneRows(bigToneSplit, false);
        if (now != bigToneRowsNow) bigToneRows = now;
    }
    // 2. the areas as they are now (window size, toolbar, panels)
    rootLayout.apply(app.screen());
    // 3. the rows given (within bounds), the fractions from them
    if (normal && roomOf(toneDecSplit) > 0) {
        // (a small window drops the audio panel first; bar 2 stops where the
        // band view and the tone waterfall are at their least, bar 1 at either's)
        toneAudioFits = roomOf(toneDecSplit) >= kMinBandRows + kBarRows + kMinToneRows + kAudioPanelRows + kMinToneDecoderRows;
        toneDecSplit.minFirst = kMinBandRows + kBarRows + kMinToneRows + (toneAudioShown() ? kAudioPanelRows : 0);
        toneDecSplit.minSecond = kMinToneDecoderRows;
        toneBandSplit.minFirst = kMinBandRows;
        toneBandSplit.minSecond = kMinToneRows;
        // the tone waterfall's rows (within bounds), the band view the rest
        const int room1 = roomOf(toneBandSplit);
        if (room1 > 0) {
            if (toneRows < 0) toneRows = std::max(kMinToneRows, static_cast<int>(kDefaultToneShare * room1 + 0.5));
            const int tone = clampRows(toneRows, kMinToneRows, std::max(kMinToneRows, room1 - kMinBandRows));
            toneBandSet = toneBandSplit.fraction = fractionFor(toneBandSplit, tone, false);
            toneRowsNow = tone;
            // (bar 2 stops where the band view is at its least: the tone waterfall keeps its rows)
            toneDecSplit.minFirst = kMinBandRows + kBarRows + tone + (toneAudioShown() ? kAudioPanelRows : 0);
            // (that least may move bar 2, and so bar 1's room: measured again)
            rootLayout.apply(app.screen());
            if (roomOf(toneBandSplit) > 0) toneBandSet = toneBandSplit.fraction = fractionFor(toneBandSplit, tone, false);
        }
    }
    if (big && roomOf(stripSplit) > 0) {
        const int room = roomOf(stripSplit);
        // (a short window: the tone waterfall gives rows first, down to its least,
        // then the strip, down to its least, then the view)
        const int stripTop = std::max(kMinStripRows, room - kBarRows - kBigViewRows - kMinToneRows);
        const int strip = clampRows(stripRows, kMinStripRows, std::min(stripTop, room - kBarRows - kMinBigViewRows - kMinToneRows));
        const int room1 = room - strip - kBarRows;
        const int view = std::max(kMinBigViewRows, std::min(kBigViewRows, room1 - kMinToneRows));
        const int tone = clampRows(bigToneRows, kMinToneRows, room1 - view);
        stripSet = stripSplit.fraction = fractionFor(stripSplit, strip, true);
        stripSplit.minFirst = kMinStripRows;
        stripSplit.minSecond = kBarRows + view + tone;
        bigToneSplit.minFirst = view;
        bigToneSplit.minSecond = kMinToneRows;
        bigToneSet = bigToneSplit.fraction = room1 > 0 ? static_cast<double>(room1 - tone) / room1 : bigToneSplit.fraction;
        stripRowsNow = strip;
        bigToneRowsNow = tone;
    }
    // 4. a drag ended: kept
    if (toneBarsMoved) {
        toneBarsMoved = false;
        if (toneRows >= 0) store.setNumber("tone_rows", toneRows);
        store.setNumber("tone_strip_rows", stripRows);
        store.setNumber("tone_big_rows", bigToneRows);
    }
}

void Ui::Impl::buildLayout() {
    Layout leds = row().gap(1);
    Led* all[] = {&ledStereo, &ledRds, &ledSquelch, &ledOverload, &ledRecord, &ledMute, &ledScan, &ledDecoder};
    for (size_t i = 0; i < 8; ++i) leds.add(*all[i], all[i] == &ledDecoder ? fixed(9) : fit());  // its label changes
    Layout header = row()
                        .add(spacer(), fixed(1))
                        .add(freqText, fit())
                        .add(spacer(), fixed(2))
                        // The modes, info and lights come first; the S-meter takes what is left (up to 45).
                        // (Beside a tall dial they sit a row down, centred.)
                        .add(column()
                                 .add(Layout().showIf([this]() { return freqText.digitHeight > 3; }), fixed(1))
                                 .add(row().add(dataButton, fixed(6)).add(spacer(), fixed(1)).add(modes, flex()), fixed(1))
                                 .add(infoLabel, fixed(1))
                                 .add(leds, fixed(1)),
                             flex().atLeast(61))
                        .add(column()
                                 .add(Layout().showIf([this]() { return freqText.digitHeight > 3; }), fixed(1))
                                 .add(meter, fixed(2))
                                 .add(row().add(spacer(), fixed(2)).add(levelHistory, flex()).add(clockLabel, fixed(13)), fixed(1)),
                             flex().atMost(45))
                        .add(spacer(), fixed(1));
    // The control bar: one row when it fits, two below 120 columns.
    Layout bar1 = row().gap(2).add(tuneSpin, fit()).add(row().gap(1).add(stepSpin, fit()).add(matchButton, fixed(7)), fit()).add(filterSpin, fit());
    Layout bar2 = row()
                      .gap(2)
                      .add(volSpin, fit())
                      .add(muteToggle, fit())
                      .add(sqlSpin, fit())
                      .add(gainSpin, fit())
                      .add(Layout(tuneButton).showIf([this]() { return radio.hasTuner(); }), fit());
    Layout controlBar = responsive()
                            .when(120, row().gap(3).add(bar1, fit()).add(bar2, fit()).padding(0, 0, 0, 1))
                            .otherwise(column().add(Layout(bar1).padding(0, 0, 0, 1), fixed(1)).add(Layout(bar2).padding(0, 0, 0, 1), fixed(1)));
    Layout top = overlay().add(headerBack).add(column()
                                                   .add(header, fit().atLeast(3))  // the dial's height
                                                   // a row between the tall dial and the menu (easier to click)
                                                   .add(Layout().showIf([this]() { return freqText.digitHeight > 3; }), fixed(1))
                                                   .add(toolbar, fit())
                                                   .add(controlBar, fit()));
    // The audio panel: 6 rows when the spectrum and waterfall keep 12.
    auto audioRow = [this]() {
        return row()
            .add(audioSpectrum, flex())
            .add(spacer(), fixed(1))
            .add(column().add(audioLevels, fixed(2)).add(audioScope, flex()), percent(33).atMost(44));
    };
    // (a strip page with the sound in its strip: not twice)
    Layout audio = audioRow().showIf([this]() { return showAudio && todayAudioRoom() && !(todayStripPage() && stripAudio()); });
    // The decoder panel: the page for the decoder's kind of output (made
    // twice: the screen as before, and the tone waterfall's normal view).
    auto decoderAreaOf = [this]() {
        return stack()
                             .add(row()
                                      .add(decText, flex())
                                      .add(framed(ft8Panel, ft8World.layout()).showIf([this]() {
                                               return ft8MapOn() && !ftxMapFull && app.screen().width >= kFtxMapColumns;  // (m: big, above)
                                           }),
                                           percent(36).atLeast(34).atMost(90)))
                             .add(decStrip)
                             .add(decPicture)
                             .add(framed(decServicesPanel, row()
                                                               .add(decServices, percent(25).atLeast(18).atMost(34))
                                                               .add(spacer(), fixed(1))
                                                               .add(decServiceText, flex())
                                                               .add(decSlide, percent(35))
                                                               .add(framed(tvMiniPanel, stack()
                                                                                            .add(tvMini)
                                                                                            .add(column().add(spacer(), flex()).add(tvMiniNote, fit()).add(spacer(), flex()))
                                                                                            .page([this]() { return tvMini.image.empty() ? 1 : 0; }))
                                                                        .showIf([this]() { return tvMiniOn() && app.screen().width >= 60; }),
                                                                    percent(40).atLeast(30))))
                             .add(framed(decVaraPanel,
                                         column()
                                             .add(varaTimeline, fixed(5))
                                             .add(row()
                                                      .add(varaText, flex(3))
                                                      .add(spacer(), fixed(1))
                                                      .add(column().add(varaInfo, fixed(3)).add(stack().add(varaIq).add(varaTrace).page([this]() {
                                                               return varaIq.points.empty() ? 1 : 0;
                                                           }), flex()),
                                                           percent(30).atLeast(20).atMost(44))
                                                      .add(spacer(), fixed(1))
                                                      .add(stack().add(varaSpectrum).add(varaSeeds).page([this]() {
                                                               std::shared_ptr<const dec::vara::VaraView> v = radio.varaView();
                                                               return v && !v->seedsKnown ? 1 : 0;
                                                           }),
                                                           flex(2)),
                                                  flex())))
                             .add(decSignals.layout())
                             .page([this]() { return static_cast<int>(decoderPage); })
                             .showIf([this]() { return decoderShown && !pictureScreen(); });  // (m: the fax / SSTV picture up, big)
    };
    Layout decoderArea = decoderAreaOf();
    // The FT8 / FT4 dashboard (p), under the spectrum and waterfall strip.
    Layout ftxFilters1 = row()
                             .add(ftxDistance, fit())
                             .add(spacer(), fixed(2))
                             .add(ftxSort, fit())
                             .add(spacer(), fixed(2))
                             .add(ftxTop, fit())
                             .add(spacer(), fixed(2))
                             .add(ftxMode, fit())
                             .add(spacer(), fixed(2))
                             .add(ftxBand, fit())
                             .add(spacer(), fixed(2))
                             .add(ftxWindow, fit())
                             .add(spacer(), flex());
    Layout ftxFilters2 = column()
                             .add(row()
                                      .add(ftxDistance, fit())
                                      .add(spacer(), fixed(2))
                                      .add(ftxSort, fit())
                                      .add(spacer(), fixed(2))
                                      .add(ftxTop, fit())
                                      .add(spacer(), flex()),
                                  fixed(1))
                             .add(row()
                                      .add(ftxMode, fit())
                                      .add(spacer(), fixed(2))
                                      .add(ftxBand, fit())
                                      .add(spacer(), fixed(2))
                                      .add(ftxWindow, fit())
                                      .add(spacer(), flex()),
                                  fixed(1));
    Layout ftxDashArea = framed(ftxDashPanel,
                                column()
                                    .add(responsive().when(150, column().add(ftxFilters1, fixed(1))).otherwise(ftxFilters2), fit())
                                    .add(row()
                                             .add(ftxTable, flex(3))
                                             .add(spacer(), fixed(1))
                                             .add(column()
                                                      .add(ftxSummary, fixed(5))
                                                      .add(framed(ftxDistPanel, Layout(ftxDistChart)), flex())
                                                      .add(framed(ftxDirPanel, Layout(ftxDirChart)), flex()),
                                                  percent(27).atLeast(34).atMost(56)),
                                         flex()));
    // The spectrum and waterfall collapsed to a strip over a full view (the
    // FT8 dashboard, the flight map, the TV), so the band stays in sight; p
    // switches between the full view and the radio's.  (The same widgets as
    // the radio's view: a layout places only the page shown.)
    // The sound's spectrum on the right of the strip or the band view: [ band | sound ].
    auto soundQuarter = [this](std::function<bool()> shown) {
        return row().add(spacer(), fixed(1)).add(audioSpectrum, flex()).showIf(shown);
    };
    auto strip = [this, soundQuarter]() {
        // (the band waterfall hidden: the spectrum takes the strip)
        return row()
            .add(stack()
                     .add(column().add(spectrum, fixed(kStripSpectrumRows)).add(row().add(spacer(), fixed(7)).add(waterfall, flex()), flex()))
                     .add(Layout(spectrum))
                     .page([this]() { return showBandWaterfall ? 0 : 1; }),
                 flex(kStripBandParts))
            .add(soundQuarter([this]() { return stripAudio(); }), flex(kStripAudioParts));
    };
    auto bandView = [this, soundQuarter]() {
        // (the band waterfall under the plot area; hidden: the spectrum takes its rows)
        // No audio panel under it (Tones on or off): the sound on the right, as the strip (D72).
        return row()
            .add(column()
                     .add(spectrum, flex(2).atLeast(kStripSpectrumRows))
                     .add(row().add(spacer(), fixed(7)).add(waterfall, flex()).showIf([this]() { return showBandWaterfall; }), flex(3)),
                 flex(kStripBandParts))
            .add(soundQuarter([this]() { return bandSoundRight(); }), flex(kStripAudioParts));
    };
    // The tone waterfall (D58): its title where the band waterfall has its
    // margin, so both start at the same column.
    auto toneArea = [this]() {
        const Layout title = column().add(toneTitle, fixed(1)).add(spacer(), flex());
        return responsive()
            .when(kToneTitleColumns + kToneIqMinWaterfall + kToneIqGap + kToneIqColumns,
                  row().add(title, fixed(kToneTitleColumns)).add(toneWaterfall, flex()).add(spacer(), fixed(kToneIqGap)).add(toneIq, fixed(kToneIqColumns)))
            .otherwise(row().add(title, fixed(kToneTitleColumns)).add(toneWaterfall, flex()));
    };
    // The big panel with the tone waterfall (FTx map / dashboard, JS8): the
    // band strip, the big view, the tone waterfall at the bottom; the two
    // bars between them are dragged.  Tones off: the strip over the view.
    auto bigPage = [this, strip, toneArea](const Layout& view) {
        return stack()
            .add(column().add(strip(), fixed(kStripRows)).add(view, flex()))
            .add(split(stripSplit, strip(), split(bigToneSplit, view, toneArea())))
            .page([this]() { return toneOn() ? 1 : 0; });
    };
    // Tones off: the band view (or a big page) and the audio panel, the
    // decoder bar, the decoder panel (sized as bar 2 of the tone view).
    Layout radioToday = split(todayDecSplit, column()
                            .add(stack()
                                     .add(bandView())
                                     .add(bigPage(ftxDashArea))
                                     .add(bigPage(overlay()
                                                      .add(framed(ft8Panel, ft8World.layout()))
                                                      .add(column()  // the colour legend, top left inside the frame
                                                               .add(spacer(), fixed(1))
                                                               .add(row().add(spacer(), fixed(1)).add(ftxLegend, fixed(ftxLegendWidth)).add(spacer(), flex()), fixed(1))
                                                               .add(spacer(), flex()))))
                                     .add(column().add(strip(), fixed(kStripRows)).add(decPicture, flex()))
                                     .page([this]() { return pictureScreen() ? 3 : ftxMapScreen() ? 2 : ftxDashScreen() ? 1 : 0; }),
                                 flex(5))
                            .add(audio, fixed(kAudioPanelRows)),
                            decoderArea);
    // FT8, FT4, JS8, MTX (D58): the band view, bar 1, the tone waterfall,
    // the audio panel (6 rows), bar 2, the decoder panel.  Bar 2 moves the
    // audio panel; the band view and the tone waterfall share the rest.
    Layout radioTone = split(toneDecSplit,
                             column()
                                 .add(split(toneBandSplit, bandView(), toneArea()), flex())
                                 .add(audioRow().showIf([this]() { return toneAudioShown(); }), fixed(kAudioPanelRows)),
                             decoderAreaOf());
    Layout radioArea = stack().add(radioToday).add(radioTone).page([this]() { return toneNormal() ? 1 : 0; });
    // ADS-B (p): the flight map with the table and the events beside it
    // (under it in narrow windows), in place of the spectrum and waterfall.
    // Wide: the map over the table and the events, the dashboard (card,
    // airspace, coming up) down the right.  Narrow: the map, the three
    // dashboard panels side by side, the table and the events.
    Layout adsbArea = framed(adsbPanel, responsive()
                                            .when(130, row()
                                                           .add(column()
                                                                    .add(adsbWorld.layout(), flex(3))
                                                                    .add(row()
                                                                             .add(adsbTable, flex(3))
                                                                             .add(spacer(), fixed(1))
                                                                             .add(adsbLog, flex(2))
                                                                             .add(framed(adsbCountsPanel, Layout(adsbCounts)), fixed(25)),
                                                                         flex(2)),
                                                                flex())
                                                           .add(spacer(), fixed(1))
                                                           .add(column()
                                                                    .add(framed(adsbCardPanel, column().add(adsbCallsign, fixed(3)).add(adsbCard, flex())), flex(3).atMost(19))
                                                                    .add(framed(adsbComingPanel, Layout(adsbComing)), flex(2).atLeast(6)),
                                                                percent(30).atLeast(42).atMost(58)))
                                            .otherwise(column()
                                                           .add(adsbWorld.layout(), flex(3))
                                                           .add(row()
                                                                    .add(framed(adsbCardPanel, column().add(adsbCallsign, fixed(3)).add(adsbCard, flex())), flex(3))
                                                                    .add(framed(adsbCountsPanel, Layout(adsbCounts)), flex(2))
                                                                    .add(framed(adsbComingPanel, Layout(adsbComing)), flex(3)),
                                                                flex(2).atLeast(8).atMost(17))
                                                           .add(adsbTable, flex(2))
                                                           .add(adsbLog, fixed(4))));
    // The picture, or (none yet) why not, in the middle of its place.
    // In the big panel, the channel badge over its top-left corner (D54).
    auto tvPictureArea = [this]() {
        return overlay()
            .add(stack()
                     .add(tvPicture)
                     .add(column().add(spacer(), flex()).add(tvNoPicture, fit()).add(spacer(), flex()))
                     .page([this]() { return tvPicture.image.empty() ? 1 : 0; }))
            .add(column()
                     .add(spacer(), fixed(1))
                     .add(row().add(spacer(), fixed(1)).add(tvBadge.layout(), fit()).add(spacer(), flex()), fit())
                     .add(spacer(), flex())
                     .showIf([this]() { return tvBadgeOn(); }));
    };
    // ISDB-T / DVB-T2 TV (p): the picture, the programme and the signal beside it
    // (under it, the programme only, in narrow windows).
    Layout tvArea = framed(tvPanel, responsive()
                                        .when(110, row()
                                                       .add(tvPictureArea(), flex())
                                                       .add(spacer(), fixed(1))
                                                       .add(column().add(tvNow, fixed(6)).add(tvSignal, flex(3)).add(tvIq, flex(2)),
                                                            percent(30).atLeast(36).atMost(48)))
                                        .otherwise(column().add(tvPictureArea(), flex()).add(tvNow, fixed(4))));
    // JS8 (p): band activity and the messages, call activity beside them
    // (all three stacked in narrow windows).  Band activity's bottom border
    // is a bar the mouse drags (js8Split).
    Layout js8Area = framed(js8Panel, responsive()
                                          .when(120, row()
                                                         .add(split(js8Split, js8Activity, js8Messages), flex())
                                                         .add(spacer(), fixed(1))
                                                         .add(js8Calls, percent(32).atLeast(42).atMost(52)))
                                          .otherwise(split(js8Split, js8Activity, column().add(js8Calls, flex()).add(js8Messages, flex()))));
    Layout mainArea = stack()
                          .add(radioArea)
                          .add(column().add(strip(), fixed(kStripRows)).add(adsbArea, flex()))
                          .add(column().add(strip(), fixed(kStripRows)).add(tvArea, flex()))
                          .add(bigPage(js8Area))
                          .add(column().add(strip(), fixed(kStripRows)).add(gnssPanel.layout(), flex()))
                          .page([this]() { return adsbScreen() ? 1 : tvScreen() ? 2 : js8Screen() ? 3 : gnssScreen() ? 4 : 0; });
    // The side bar: the lists, and the Settings panel (a Graphicx Form with
    // sections; the old Controls sliders are in it).
    // Settings: [-] [+] on its top border, at the right (collapse / expand every section).
    auto settingsArea = [this]() {
        return overlay()
            .add(framed(controlsPanel, Layout(settings).padding(0, 1, 0, 1)))
            .add(column()
                     .add(row().add(spacer(), flex()).add(settingsCollapse, fixed(3)).add(settingsExpand, fixed(3)).add(spacer(), fixed(2)), fixed(1))
                     .add(spacer(), flex()));
    };
    Layout side = split(sideSplit, framed(listPanel, column().add(listTabs, fixed(1)).add(list, flex())), settingsArea());
    // Narrow windows: no side bar; Settings (",", View) takes the main area's place.
    Layout narrow = stack().add(mainArea).add(settingsArea())
                        .page([this]() { return settingsShown ? 1 : 0; });
    Layout body = responsive()
                      .when(110, row().add(mainArea, flex()).add(spacer(), fixed(1)).add(side, fixed(40)))
                      .when(90, row().add(mainArea, flex()).add(spacer(), fixed(1)).add(side, fixed(34)))
                      .otherwise(narrow);
    // The emergency panel (D61): in the body's place while shown.  The
    // clock and REC light on top; the channels beside the big received text
    // (or the ICS-213 form) and the log; the keys at the bottom.
    Layout emgBigText = column();
    for (int i = 0; i < kEmergencyBigLines; ++i) emgBigText.add(emgBig[i], fixed(3));
    emgBigText.add(spacer(), flex());
    auto emgRxArea = [this, emgBigText]() {
        return framed(emgRxPanel, column()
                                      .add(stack().add(emgBigText).add(Layout(emgForm)).page([this]() { return emgFormOpen ? 1 : 0; }), flex())
                                      .add(emgRxStatus, fixed(1)));
    };
    // (only while it has something to say: the log keeps its rows)
    auto alertsArea = [this]() {
        return Layout(emgAlerts).showIf([this]() { return obsRunning || book.alertsTotal > 0; });
    };
    Layout emergencyPanel = framed(emgPanel, column()
                                                .add(row()
                                                         .add(emgClock, fit())
                                                         .add(spacer(), fixed(3))
                                                         .add(column()
                                                                  .add(spacer(), fixed(1))
                                                                  .add(emgInfo, fixed(1))
                                                                  .add(emgNet, fixed(1))
                                                                  .add(row().add(emgRegion, fit()).add(spacer(), fixed(1)).add(emgWatch, fit()).add(spacer(), flex()), fixed(1)),
                                                              flex())
                                                         .add(emgRec, fit())
                                                         .add(spacer(), fixed(1)),
                                                     fixed(6))
                                                .add(responsive()
                                                         .when(110, row()
                                                                        .add(framed(emgChannelsPanel, Layout(emgChannels)), percent(38).atLeast(46).atMost(60))
                                                                        .add(spacer(), fixed(1))
                                                                        .add(column()
                                                                                 .add(emgRxArea(), flex(3))
                                                                                 .add(responsive()
                                                                                          .when(kEmergencyAlertColumns, row().add(Layout(emgLog), flex()).add(alertsArea(), flex()))
                                                                                          .otherwise(column().add(Layout(emgLog), flex()).add(alertsArea(), flex())),
                                                                                      flex(2)),
                                                                             flex()))
                                                         .otherwise(column()
                                                                        .add(framed(emgChannelsPanel, Layout(emgChannels)), flex(2))
                                                                        .add(emgRxArea(), flex(3))
                                                                        .add(Layout(emgLog), flex(2))
                                                                        .add(alertsArea(), flex(2))),
                                                     flex())
                                                .add(emgKeys, fixed(1)));
    // The band strip over the panel (the sound in its right quarter), as over
    // every big view; a short window, or the ICS-213 being typed, keeps the panel whole.
    Layout emergencyArea = column()
                               .add(strip().showIf([this]() { return !emgFormOpen && app.screen().height >= kEmergencyStripMinRows; }), fixed(kStripRows))
                               .add(emergencyPanel, flex());
    rootLayout = column()
                     .add(top, fit())
                     .add(stack().add(body).add(emergencyArea).add(obsPanel.layout()).page([this]() { return emgShown ? 1 : obsShown ? 2 : 0; }), flex())
                     .add(Layout(rdsLabel).padding(0, 1, 0, 1), fixed(1))
                     .add(status, fixed(1));
    app.setLayout(rootLayout);
}

// ----------------------------------------------------------------- actions --

// Every command once, with its key(s), its label for menus and buttons, and
// its group for the help screen; the toolbar and its menus are built from
// the same table, so every key has something to click.
void Ui::Impl::registerActions() {
    using namespace terminal;
    Actions& a = app.actions();
    // ---- emergency (D61): first, so that its keys win while the panel is shown
    a.add("emergency", "EMERGENCY", [this]() { toggleEmergency(); })
        .key('E')
        .group("Emergency")
        .checked([this]() { return emgShown; })
        .help("the emergency panel: emergency channels on 1-9, big text, a UTC log, recording on");
    for (int k = 1; k <= kEmergencyKeys; ++k)
        a.add("emergency.ch" + std::to_string(k), "Emergency channel " + std::to_string(k), [this, k]() { emergencyTune(k - 1); })
            .key(static_cast<int>('0' + k))
            .group("Emergency")
            .enabled([this]() { return emgShown && !emgFormOpen; });
    a.add("emergency.ics213", "ICS-213 message", [this]() { openIcs213(); })
        .key('M')
        .group("Emergency")
        .enabled([this]() { return emgShown && !emgFormOpen; })
        .help("emergency panel: copy a message into an ICS-213 form (saved as a text file)");
    a.add("emergency.region", "Emergency region", [this]() { cycleEmergencyRegion(); })
        .group("Emergency")
        .help("the emergency channels' region: Auto (from the locator), Region 1, 2, 3, All");
    a.add("emergency.watch", "Crisis watch", [this]() { emgWatch.onPress(); })
        .group("Emergency")
        .checked([this]() { return obsRunning && observatory.crisis(); })
        .enabled([this]() { return emgShown && !emgFormOpen; })
        .help("emergency panel: the receiver goes round emergency services, pagers, aircraft, ships and the mobile networks");
    // ---- the Observatory (D76)
    a.add("observatory", "Observatory", [this]() { toggleObservatory(); })
        .key('u')
        .group("Tools")
        .checked([this]() { return obsShown; })
        .help("one screen for everything around: the receiver tours the bands (satellites, mobile cells, pagers, networks, Bluetooth ...)");
    // ---- tuning
    a.add("tune.up", "Up one step", [this]() {
         if (app.focused() == &list) {  // the side list: Left/Right change its tab
             listTabs.selected = (listTabs.selected + 1) % static_cast<int>(listTabs.tabs.size());
             listTabs.onChange(listTabs.selected);
             return;
         }
         stopScan();
         if (snap.decoderOn && snap.decoderKind == dec::Kind::Dab) {  // DAB: the next channel
             const std::vector<DabChannel>& c = dabChannels();
             size_t i = static_cast<size_t>(&dabNearest(radio.settings().frequency) - &c[0]);
             tune(c[std::min(c.size() - 1, i + 1)].hz, false);
             return;
         }
         if (tvChannels()) {  // TV: the next channel
             const std::vector<dec::TvChannel>& c = tvChannelList();
             for (size_t i = 0; i < c.size(); ++i)
                 if (c[i].hz > radio.settings().frequency + 1e3) {
                     tune(c[i].hz, false);
                     break;
                 }
             return;
         }
         tune(stepped(1), false);
     })
        .key(KeyRight)
        .group("Tuning")
        .label([this]() {
            if (tvChannels()) return std::string("Next TV channel");
            return snap.decoderOn && snap.decoderKind == dec::Kind::Dab ? std::string("Next DAB channel")
                                                                         : "Up one step (" + formatShort(step()) + ")";
        })
        .help("tune one step up (DAB: the next channel)");
    a.add("tune.down", "Down one step", [this]() {
         if (app.focused() == &list) {
             listTabs.selected = (listTabs.selected + static_cast<int>(listTabs.tabs.size()) - 1) % static_cast<int>(listTabs.tabs.size());
             listTabs.onChange(listTabs.selected);
             return;
         }
         stopScan();
         if (snap.decoderOn && snap.decoderKind == dec::Kind::Dab) {  // DAB: the previous channel
             const std::vector<DabChannel>& c = dabChannels();
             size_t i = static_cast<size_t>(&dabNearest(radio.settings().frequency) - &c[0]);
             tune(c[i > 0 ? i - 1 : 0].hz, false);
             return;
         }
         if (tvChannels()) {  // TV: the previous channel
             const std::vector<dec::TvChannel>& c = tvChannelList();
             for (size_t i = c.size(); i-- > 0;)
                 if (c[i].hz < radio.settings().frequency - 1e3) {
                     tune(c[i].hz, false);
                     break;
                 }
             return;
         }
         tune(stepped(-1), false);
     })
        .key(KeyLeft)
        .group("Tuning")
        .label([this]() {
            if (tvChannels()) return std::string("Previous TV channel");
            return snap.decoderOn && snap.decoderKind == dec::Kind::Dab ? std::string("Previous DAB channel") : std::string("Down one step");
        })
        .help("tune one step down (DAB: the previous channel)");
    a.add("tune.up10", "Up ten steps", [this]() {
         stopScan();
         tune(stepped(10), false);
     }).shiftKey(KeyRight).group("Tuning");
    a.add("tune.down10", "Down ten steps", [this]() {
         stopScan();
         tune(stepped(-10), false);
     }).shiftKey(KeyLeft).group("Tuning");
    a.add("tune.mhzUp", "Up 1 MHz", [this]() {
         stopScan();
         tune(radio.settings().frequency + 1e6, false);
     }).key(KeyPageUp).group("Tuning");
    a.add("tune.mhzDown", "Down 1 MHz", [this]() {
         stopScan();
         tune(radio.settings().frequency - 1e6, false);
     }).key(KeyPageDown).group("Tuning");
    a.add("tune.stepUp", "Larger step", [this]() { setStepIndex(stepIndex + 1); }).key(KeyUp).group("Tuning");
    a.add("tune.stepDown", "Smaller step", [this]() { setStepIndex(stepIndex - 1); }).key(KeyDown).group("Tuning");
    a.add("tune.type", "Type a frequency...", [this]() { askFrequency(); }).key(KeyEnter).key('f').keyText("Enter, f").group("Tuning");
    // (before Next mode: m is the FT8 / FT4 map while that decoder shows, the next mode otherwise)
    a.add("ftx.map", "FT8 / FT4 map, big", [this]() {
         ftxMapFull = !ftxMapFull;
         if (ftxMapFull) ftxDashFull = false;  // (one full view at a time)
         store.set("ftx_map", ftxMapFull ? "1" : "0");
         store.set("ftx_dash", ftxDashFull ? "1" : "0");
         ft8MapAt = -1e9;
         app.relayout();
     })
        .key('m')
        .group("Decoders")
        .checked([this]() { return ftxMapFull; })
        .enabled([this]() { return ft8MapOn(); })
        .help("FT8 / FT4: the stations' map big, the spectrum and waterfall a strip above (m again: the spectrum)");
    a.add("picture.big", "Fax / SSTV picture, big", [this]() {
         pictureBig = !pictureBig;
         store.set("picture_big", pictureBig ? "1" : "0");
         app.relayout();
     })
        .key('m')
        .group("Decoders")
        .checked([this]() { return pictureBig; })
        .enabled([this]() { return pictureOn(); })
        .help("Weather fax / SSTV: the picture big under a strip of the spectrum (m again: back in the decoder panel)");
    a.add("picture.style", "Fax / SSTV picture: pixel style", [this]() { cyclePictureStyle(); })
        .key('s')
        .group("Decoders")
        .enabled([this]() { return pictureOn(); })
        .help("Weather fax / SSTV: half blocks (best colour), quadrants, braille, ASCII, dots");
    a.add("mode.data", "DATA (digital modes)", [this]() { setData(!radio.settings().dataMode); })
        .key('0')
        .group("Modes")
        .checked([this]() { return radio.settings().dataMode; })
        .help("DATA, as a transceiver's USB-D: the clean-up filters and audio high-pass bypassed, SSB at least 3 kHz, an ICOM put in its data mode; every digital decoder turns it on when it starts");
    a.add("mode.next", "Next mode", [this]() { setMode(kModes[(modeIndex(radio.settings().mode) + 1) % kModeCount]); })
        .key('m')
        .group("Tuning");
    for (int i = 0; i < kModeCount; ++i) {
        dsp::Mode m = kModes[i];
        a.add(std::string("mode.") + dsp::modeName(m), dsp::modeName(m), [this, m]() { setMode(m); })
            .key('1' + i)
            .group("Modes")
            .checked([this, m]() { return radio.settings().mode == m; });
    }
    a.add("station.next", "Next station (DAB / DRM)", [this]() { stepService(1); })
        .key('j')
        .group("Tuning")
        .enabled([this]() { return decoderPage == PageServices && !services.empty(); });
    a.add("station.prev", "Previous station (DAB / DRM)", [this]() { stepService(-1); })
        .key('k')
        .group("Tuning")
        .enabled([this]() { return decoderPage == PageServices && !services.empty(); });
    a.add("tv.nextService", "Next TV programme", [this]() { nextTvService(); })
        .key(' ', "Space")
        .group("Tuning")
        .enabled([this]() { return tvScreen(); })
        .help("TV big panel: the next programme with a picture in this channel (D54); elsewhere Space mutes");
    // ---- the radio
    a.add("radio.mute", "Mute", [this]() { radio.setMuted(!radio.settings().muted); })
        .key(' ', "Space")
        .group("Radio")
        .checked([this]() { return radio.settings().muted; });
    a.add("radio.volUp", "Volume up", [this]() { volume.set(volume.value + 5); })
        .key('+')
        .key('=')
        .keyText("+")
        .group("Radio")
        .label([this]() { return fmt("Volume up (now %.0f%%)", volume.value); });
    a.add("radio.volDown", "Volume down", [this]() { volume.set(volume.value - 5); }).key('-').group("Radio");
    a.add("radio.sqlUp", "Squelch up", [this]() { squelch.set(squelch.value + 2); })
        .key('S')
        .group("Radio")
        .label([this]() { return "Squelch up (" + squelch.format(squelch.value) + ")"; });
    a.add("radio.sqlDown", "Squelch down", [this]() { squelch.set(squelch.value - 2); }).key('s').group("Radio");
    a.add("radio.wider", "Filter wider", [this]() { bandwidth.set(bandwidth.value + bandwidth.step); })
        .key('W')
        .group("Radio")
        .label([this]() { return "Filter wider (" + formatShort(bandwidth.value) + ")"; });
    a.add("radio.narrower", "Filter narrower", [this]() { bandwidth.set(bandwidth.value - bandwidth.step); }).key('w').group("Radio");
    a.add("radio.gainUp", "RF gain up", [this]() { gain.set(gain.value + 1); }).key('G').group("Radio");
    a.add("radio.gainDown", "RF gain down", [this]() { gain.set(gain.value - 1); }).key('g').group("Radio");
    a.add("radio.autoGain", "Automatic gain", [this]() {
         autoGain.checked = true;
         radio.setGain(kAutoGain);
     })
        .key('a')
        .group("Radio")
        .checked([this]() { return isAutoGain(radio.currentGainDb()); });
    a.add("radio.record", "Record", [this]() { toggleRecording(); })
        .key('R')
        .group("Radio")
        .checked([this]() { return radio.recording() || radio.basebandRecording(); })
        .help("record the sound to a WAV file");
    // ---- clean-up filters
    static const char* nr[] = {"off", "low", "medium", "high"};
    static const char* vc[] = {"off", "light", "medium", "strong", "full"};
    a.add("filter.blanker", "Noise blanker (clicks, ignition)", [this]() { setFilter(0); })
        .enabled([this]() { return !radio.settings().dataMode; })
        .group("Filters")
        .checked([this]() { return radio.settings().noiseBlanker; });
    a.add("filter.nr", "Noise reduction", [this]() { setFilter(1); })
        .enabled([this]() { return !radio.settings().dataMode; })
        .group("Filters")
        .label([this]() { return std::string("Noise reduction: ") + nr[std::max(0, std::min(3, radio.settings().noiseReduction))]; })
        .checked([this]() { return radio.settings().noiseReduction > 0; });
    a.add("filter.hum", "Hum filter", [this]() { setFilter(2); })
        .enabled([this]() { return !radio.settings().dataMode; })
        .group("Filters")
        .label([this]() {
            const int hz = radio.settings().humFilterHz;
            return hz ? fmt("Hum filter: %d Hz", hz) : std::string("Hum filter: off");
        })
        .checked([this]() { return radio.settings().humFilterHz > 0; });
    a.add("filter.notch", "Auto notch (whistles)", [this]() { setFilter(3); })
        .enabled([this]() { return !radio.settings().dataMode; })
        .group("Filters")
        .checked([this]() { return radio.settings().autoNotch; });
    a.add("filter.voice", "AI voice cleaner", [this]() { setFilter(4); })
        .enabled([this]() { return !radio.settings().dataMode; })
        .group("Filters")
        .label([this]() { return std::string("AI voice cleaner: ") + vc[std::max(0, std::min(4, radio.settings().voiceCleaner))]; })
        .checked([this]() { return radio.settings().voiceCleaner > 0; });
    a.add("filter.limiter", "Limiter", [this]() { setFilter(5); })
        .enabled([this]() { return !radio.settings().dataMode; }).group("Filters").checked([this]() { return radio.settings().limiter; });
    a.add("filter.off", "All off", [this]() { setFilter(6); }).group("Filters");
    a.add("filter.menu", "Filters", [this]() { toolbar.activate(kToolbarFilters); }).key('F').group("Filters").help("the clean-up filters menu");
    // ---- decoders
    std::vector<std::string> decoderIds;
    std::vector<dec::Kind> kinds = dec::allKinds();
    for (size_t i = 0; i < kinds.size(); ++i) {
        std::string name = dec::kindName(kinds[i]);
        switch (kinds[i]) {
            case dec::Kind::Cw: name = "CW (Morse)"; break;
            case dec::Kind::Psk: name = "PSK31 / 63 / 125"; break;
            case dec::Kind::Dsc: name = "DSC (ships' calls)"; break;
            case dec::Kind::Hell: name = "Hellschreiber"; break;
            case dec::Kind::Fax: name = "Weather fax"; break;
            case dec::Kind::Sstv: name = "SSTV (pictures)"; break;
            case dec::Kind::Time: name = "Time signal (CHU/WWV/RWM)"; break;
            case dec::Kind::Dab: name = "DAB / DAB+ (digital radio)"; break;
            case dec::Kind::Drm: name = "DRM (digital shortwave)"; break;
            case dec::Kind::Ax25: name = "AX.25 / APRS (AFSK packet)"; break;
            case dec::Kind::Lora: name = "LoRa (LoRaWAN, LoRa APRS)"; break;
            case dec::Kind::Meshtastic: name = "Meshtastic (LoRa mesh)"; break;
            case dec::Kind::Dstar: name = "D-STAR (header, messages, D-PRS)"; break;
            case dec::Kind::Isdbt: name = "ISDB-T TV (one-seg: Brazil, Japan, Latin America)"; break;
            case dec::Kind::Dvbt2: name = "DVB-T2 TV (Europe: Netherlands, Germany, UK ...)"; break;
            case dec::Kind::Datv: name = "DATV (amateur TV: DVB-S / DVB-S2, QO-100)"; break;
            case dec::Kind::Mtx: name = "MTX (multi-tone data modem)"; break;
            case dec::Kind::Js8: name = "JS8 (JS8Call messages)"; break;
            case dec::Kind::FreeDv: name = "FreeDV (digital voice: 1600, 700D, 700E)"; break;
            case dec::Kind::Gnss: name = "GNSS (GPS position, 1575.42 MHz)"; break;
            case dec::Kind::Lte: name = "LTE cells and Starlink direct to cell"; break;
            case dec::Kind::Nr: name = "5G NR cells"; break;
            case dec::Kind::Gsm: name = "GSM cells (what the network tells every phone)"; break;
            case dec::Kind::Ble: name = "Bluetooth LE advertising, drone Remote ID"; break;
            case dec::Kind::Sdars: name = "SiriusXM carriers (programmes are encrypted)"; break;
            case dec::Kind::Pager: name = "Pagers (POCSAG, FLEX: fire, ambulance, hospitals)"; break;
            case dec::Kind::Tetra: name = "TETRA (emergency services: network, activity)"; break;
            case dec::Kind::P25: name = "P25 (public safety: network, talkgroups, alarms)"; break;
            case dec::Kind::Dmr: name = "DMR (talkgroups, identities, alarms)"; break;
            default: break;
        }
        dec::Kind k = kinds[i];
        std::string id = std::string("decoder.") + dec::kindName(k);
        a.add(id, name, [this, k]() { startDecoder(k); })
            .group("Decoders")
            .checked([this, k]() { return snap.decoderOn && snap.decoderKind == k; });
        decoderIds.push_back(id);
    }
    a.add("adsb.view", "ADS-B flight map", [this]() {
         adsbFull = !adsbFull;
         store.set("adsb_map", adsbFull ? "1" : "0");
         app.relayout();
     })
        .key('p')
        .group("Decoders")
        .checked([this]() { return adsbFull; })
        .enabled([this]() { return snap.decoderOn && snap.decoderKind == dec::Kind::Adsb; })
        .help("ADS-B: the flight map, aircraft table and events, the spectrum and waterfall a strip above (p again: the radio's view)");
    a.add("map.globe", "World map as a globe", [this]() {
         if (WorldView* w = worldShown()) w->form.onPress();
     })
        .key('o')
        .group("Decoders")
        .checked([this]() {
            const WorldView* w = worldShown();
            return w && w->onGlobe();
        })
        .enabled([this]() { return worldShown() != 0; })
        .help("ADS-B, FT8 / FT4, GNSS: the world map flat or as the turning globe (also the button in its corner); each screen keeps its own");
    a.add("gnss.view", "GNSS sky and position", [this]() {
         gnssFull = !gnssFull;
         store.set("gnss_screen", gnssFull ? "1" : "0");
         app.relayout();
     })
        .key('p')
        .group("Decoders")
        .checked([this]() { return gnssFull; })
        .enabled([this]() { return snap.decoderOn && snap.decoderKind == dec::Kind::Gnss; })
        .help("GNSS: the sky plot, the signals, the position, the fixes and the map (p again: the radio's view)");
    a.add("gnss.position", "Use the GNSS fix as my position", [this]() {
         std::shared_ptr<const gnss::View> v = radio.gnssView();
         if (!v || !v->haveFix || !v->fix.valid) {
             say("GNSS: no fix yet");
             return;
         }
         const std::string grid = gnss::maidenhead(v->fix.geo.lat * 180.0 / gnss::kGpsPi, v->fix.geo.lon * 180.0 / gnss::kGpsPi);
         store.set("locator", grid);
         radio.setLocator(grid);
         say("your locator is now " + grid + " (from the GNSS fix)");
     })
        .group("Decoders")
        .enabled([this]() { return snap.decoderOn && snap.decoderKind == dec::Kind::Gnss; })
        .help("GNSS: the fix's Maidenhead locator becomes the station's (the map's centre, distances, FT8 reports)");
    a.add("js8.view", "JS8 messages", [this]() {
         js8Full = !js8Full;
         store.set("js8_screen", js8Full ? "1" : "0");
         js8At = -1e9;
         app.relayout();
     })
        .key('p')
        .group("Decoders")
        .checked([this]() { return js8Full; })
        .enabled([this]() { return snap.decoderOn && snap.decoderKind == dec::Kind::Js8; })
        .help("JS8: band activity, call activity and the messages, the spectrum and waterfall a strip above (p again: the radio's view)");
    a.add("tv.view", "TV picture", [this]() {
         tvFull = !tvFull;
         store.set("tv_screen", tvFull ? "1" : "0");
         app.relayout();
     })
        .key('p')
        .group("Decoders")
        .checked([this]() { return tvFull; })
        .enabled([this]() { return tvOn(); })
        .help("ISDB-T / DVB-T2: the TV picture, programme and signal, the spectrum and waterfall a strip above (p again: the radio's view)");
    a.add("tv.record", "Record TS", [this]() { toggleTsRecording(); })
        .group("Decoders")
        .checked([this]() { return radio.tsRecording(); })
        .enabled([this]() { return tvOn() || radio.tsRecording(); })
        .help("ISDB-T / DVB-T2: record the transport stream (the whole multiplex, as a .ts file in the Recorder's folder)");
    a.add("tv.pixels", "TV picture: pixel style", [this]() {
         tvPicture.mode = tvPicture.mode == PixelMode::HalfBlocks ? PixelMode::Quadrants
                          : tvPicture.mode == PixelMode::Quadrants ? PixelMode::Braille
                          : tvPicture.mode == PixelMode::Braille   ? PixelMode::Dots
                                                                   : PixelMode::HalfBlocks;
         const char* name = tvPicture.mode == PixelMode::Quadrants ? "quadrants"
                            : tvPicture.mode == PixelMode::Braille ? "braille"
                            : tvPicture.mode == PixelMode::Dots    ? "dots"
                                                                   : "half";
         store.set("tv_pixels", name);
         say(std::string("TV picture: ") + (tvPicture.mode == PixelMode::HalfBlocks ? "half blocks (best colour)" : name));
     })
        .group("Decoders")
        .enabled([this]() { return snap.decoderOn && snap.decoderKind == dec::Kind::Isdbt; })
        .label([this]() {
            return std::string("TV picture: ") + (tvPicture.mode == PixelMode::HalfBlocks ? "half blocks" : tvPicture.mode == PixelMode::Quadrants ? "quadrants" : tvPicture.mode == PixelMode::Braille ? "braille" : "dots") + " (change)";
        });
    a.add("ftx.dashboard", "FT8 / FT4 dashboard", [this]() {
         ftxDashFull = !ftxDashFull;
         if (ftxDashFull) ftxMapFull = false;  // (one full view at a time)
         store.set("ftx_dash", ftxDashFull ? "1" : "0");
         store.set("ftx_map", ftxMapFull ? "1" : "0");
         ftxDashAt = -1e9;
         app.relayout();
     })
        .key('p')
        .group("Decoders")
        .checked([this]() { return ftxDashFull; })
        .enabled([this]() { return ft8MapOn(); })
        .help("FT8 / FT4: the stations heard, most heard first, filtered by distance, mode, band and time, the spectrum and waterfall a strip above (p again: the spectrum)");
    decoderIds.push_back("-");
    decoderIds.push_back("decoder.off");
    a.add("decoder.off", "Off", [this]() { stopDecoder(); }).key('D').group("Decoders").help("decoder off");
    a.add("decoder.menu", "Decoder", [this]() { openDecoderMenu(); }).key('d').group("Decoders").help("the decoder menu");
    a.add("auto", "AUTO", [this]() { startAuto(); }).key('A').group("Decoders").help("AUTO: work out what the signal is and set everything for it");
    a.add("view.waterfall", "Waterfall", [this]() {
         showBandWaterfall = !showBandWaterfall;
         store.set("band_waterfall", showBandWaterfall ? "1" : "0");
         say(showBandWaterfall ? "band waterfall on" : "band waterfall off: the spectrum takes its rows");
     })
        .key('Y')
        .group("View")
        .checked([this]() { return showBandWaterfall; })
        .help("the band waterfall (under the spectrum): shown or hidden");
    a.add("view.tones", "Tones", [this]() {
         showTones = !showTones;
         store.set("tone_waterfall", showTones ? "1" : "0");
         say(showTones ? "tone waterfall on" : "tone waterfall off");
     })
        .key('y')
        .group("View")
        .checked([this]() { return showTones; })
        .help("the tone waterfall (the sound, 0 Hz to the audio panel's span; any decoder or none): shown or hidden");
    // ---- view
    a.add("view.peak", "Peak hold", [this]() {
         peakHold = !peakHold;
         extras.setPeakHold(peakHold);
         if (spectrum.series.size() > 1 && !peakHold) spectrum.series[1].y.clear();
     }).group("View").checked([this]() { return peakHold; });
    a.add("view.dc", "Hide the centre spike", [this]() {
         radio.setHideCentreSpike(!radio.hideCentreSpike());
         store.set("hide_centre_spike", radio.hideCentreSpike() ? "1" : "0");
     }).group("View").checked([this]() { return radio.hideCentreSpike(); })
        .help("the receiver's DC offset at the centre of the span (only the picture: the sound is never taken from there)");
    a.add("view.avg", "Averaging", [this]() {
         averaging = !averaging;
         extras.setAveraging(averaging);
     }).group("View").checked([this]() { return averaging; });
    a.add("view.alerts", "New-signal alerts", [this]() {
         alerts = !alerts;
         if (alerts) extras.restart();
         extras.setAlerts(alerts);
         say(alerts ? "alerts on: learning the band for 10 s, then new signals are announced" : "alerts off");
     }).group("View").checked([this]() { return alerts; });
    a.add("view.audio", "Audio panel (spectrum, waveform, levels)", [this]() { showAudio = !showAudio; })
        .key('v')
        .group("View")
        .checked([this]() { return showAudio; });
    a.add("view.zoomIn", "Zoom in", [this]() { zoom.set(zoom.value + 1); })
        .key('z')
        .group("View")
        .label([this]() { return fmt("Zoom in (now x%.0f)", std::pow(2.0, std::floor(zoom.value + 0.5))); });
    a.add("view.zoomOut", "Zoom out", [this]() { zoom.set(zoom.value - 1); }).key('Z').group("View");
    a.add("view.floorUp", "Waterfall floor up", [this]() {
         autoFloor = false;
         wfFloor.set(wfFloor.value + 2);
     }).key(']').group("View");
    a.add("view.floorDown", "Waterfall floor down", [this]() {
         autoFloor = false;
         wfFloor.set(wfFloor.value - 2);
     }).key('[').group("View");
    a.add("view.rangeUp", "Waterfall range wider", [this]() { wfRange.set(wfRange.value + 5); }).key('}').group("View");
    a.add("view.rangeDown", "Waterfall range narrower", [this]() { wfRange.set(wfRange.value - 5); }).key('{').group("View");
    a.add("view.colors", "Next waterfall colors", [this]() {
         mapIndex = mapIndex + 1 >= static_cast<int>(maps.size()) ? -1 : mapIndex + 1;
         waterfall.clear();
     }).key('c').group("View");
    a.add("view.theme", "Next theme", [this]() {
         themeIndex = (themeIndex + 1) % themes.size();
         app.setTheme(theme(themes[themeIndex]));
         waterfall.clear();
     }).key('t').group("View");
    a.add("view.lists", "The side list (bands, memories ...)", [this]() {
         if (!list.bounds.empty()) app.focus(list);
     }).key('b').group("View");
    a.add("app.help", "Keys and help", [this]() { showHelp(); }).key(KeyF1).key('h').key('?').keyText("F1, h, ?").group("View");
    // ---- memories, labels, log, scan
    a.add("mem.save", "Save a memory here", [this]() { saveMemory(); }).key('M').group("Memories");
    a.add("mem.delete", "Delete the selected memory / watched signal", [this]() { deleteSelected(); }).key(KeyDelete).group("Memories");
    a.add("mem.show", "Show the memories", [this]() {
         listTabs.selected = 1;
         fillList();
     }).group("Memories");
    a.add("mem.scan", "Scan the memories", [this]() {
         if (scanKind == ScanMemories) stopScan();
         else startScan(ScanMemories);
     })
        .key('N')
        .group("Memories")
        .label([this]() { return scanKind == ScanMemories ? std::string("Stop scanning the memories") : std::string("Scan the memories"); });
    a.add("scan.band", "Scan", [this]() {
         if (scanKind != ScanOff) stopScan();
         else startScan(tvChannels() ? ScanTv : ScanBand);
     }).key('n').group("Memories").help("scan this band (ISDB-T / DVB-T2 on: every TV channel; again: stop)");
    a.add("label", "Label", [this]() { labelHere(); }).key('l').group("Memories").help("label this frequency on the spectrum");
    a.add("log", "Log", [this]() { logHere(); }).key('L').group("Memories").help("log what you hear");
    // ---- signal monitor
    a.add("monitor.watch", "Watch this signal", [this]() { monitorHere(); }).key('O').group("Signal Monitor");
    a.add("monitor.list", "Show the list", [this]() {
         listTabs.selected = 4;
         fillList();
     }).group("Signal Monitor");
    a.add("monitor.follow", "Follow the selected signal on/off", [this]() {
         int sel = listTabs.selected == 4 && list.selected >= 0 ? list.selected / 2 : -1;
         if (sel < 0 || sel >= radio.monitorCount()) {
             say("choose a signal in the Monitor list first");
             return;
         }
         bool on = !radio.monitorFollowing(sel);
         radio.monitorFollow(sel, on);
         say(on ? "following its drift" : "fixed in place");
         fillList();
     }).group("Signal Monitor");
    a.add("monitor.csv", "Save the log (CSV)", [this]() { saveMonitorCsv(); }).group("Signal Monitor");
    // ---- tools
    a.add("calibrate", "Calibrate", [this]() { calibrate(); }).key('K').group("Tools").help("calibrate on a station of known frequency");
    a.add("clock.set", "Set clock", [this]() { setClock(); }).key('T').group("Tools").help("set the clock from a time signal");
    a.add("picture.save", "Save picture", [this]() {
         if (decoderPage == PagePicture && !decPicture.empty()) savePicture(decPicture.picture(), dec::kindName(snap.decoderKind));
         else if (tvScreen() && !tvPicture.image.empty()) savePicture(tvPicture.image, "TV");
         else if (decoderPage == PageServices && !decSlide.image.empty()) savePicture(decSlide.image, dec::kindName(snap.decoderKind));
         else say("no picture: start the FAX or SSTV decoder (d)");
     }).group("Tools");
    a.add("replay", "Replay", [this]() {
         if (radio.replaying()) {
             radio.stopReplay();
             say("live again");
             return;
         }
         std::string error;
         if (radio.startReplay(error)) say("replaying the last seconds (tune around; Replay again: live)");
         else say(error);
     }).group("Tools").checked([this]() { return radio.replaying(); });
    a.add("iq.save", "Save IQ", [this]() {
         std::time_t now = std::time(0);
         char name[96] = "00000000-000000";
         std::tm local;
         if (localtime_r(&now, &local)) std::strftime(name, sizeof(name), "%Y%m%d-%H%M%S", &local);
         std::string path = std::string("tuiradio-") + name + fmt("-%.0fHz", snap.centerHz) + fmt("-%.0fsps.cu8", snap.sampleRate);
         std::string error;
         if (radio.saveIq(path, error)) say("saved " + path + " (play: --file it --center " + fmt("%.0f", snap.centerHz) + ")");
         else say(error);
     }).group("Tools");
    a.add("snapshot", "Snapshot", [this]() { snapshotPicture(); }).group("Tools");
    a.add("setup", "Setup", [this]() { setup(); }).group("Tools");
    app.eventFilter = [this](const Event& e) {
        // A key right after a click in the Settings panel goes to the radio
        // (Space mutes, the arrows tune), unless a text field is being typed in.
        if (e.type == EventType::Key && lastInputMouse && app.focused() == &settings) {
            Widget* field = settings.focusedWidget();
            if (!field || !dynamic_cast<TextInput*>(field)) app.clearFocus();
        }
        lastInputMouse = e.type == EventType::Mouse;
        return false;  // (only watching)
    };
    a.add("view.settings", "Settings", [this]() {
         settingsShown = !settingsShown;
         if (settingsShown) settings.focusFirst();
     }).key(',').group("View").checked([this]() { return settingsShown; })
        .help("the Settings panel (Source, Radio, Display, Recorder); in narrow windows it takes the spectrum's place");
    a.add("survey", "Survey", [this]() { toggleSurvey(); }).group("Tools").checked([this]() { return surveyNext > 0; });
    a.add("app.quit", "Quit", [this]() { app.quit(); }).key('q').key('Q').keyText("q").group("Tools");
    // Focus keys (keyboard only: the mouse clicks what it wants).
    app.bindKey(KeyTab, [this]() { app.focusNext(false); });
    app.bindKey(KeyEscape, [this]() {
        if (emgFormOpen) {
            // A message copied by hand is not thrown away by one key.
            if (ics213Edited()) app.confirm("ICS-213", "Discard this message?", [this]() { closeIcs213(); }, "Discard", "Keep");
            else closeIcs213();
        } else if (emgShown) closeEmergency();
        else if (obsShown) toggleObservatory();
        else if (scanKind != ScanOff) stopScan();
        else app.clearFocus();
    });
    a.add("device.menu", "Device", [this]() { toolbar.activate(kToolbarDevice); }).key('I').group("Tools").help("the receiver: sticks, boards, servers");
    a.add("net.servers", "Network servers...", [this]() { openServers(); })
        .group("Tools")
        .help("the TUIRadio servers on the network (announced every 2 s): pick one to receive from it");
    a.add("net.share", "Share this receiver on the network", [this]() { toggleShare(); })
        .group("Tools")
        .checked([this]() { return share && share->running(); })
        .help("serve this receiver to the network (rtl_tcp, port 1234), announced every 2 s");
    // The toolbar: the menus and buttons, from the same actions.  Its item
    // order matters to toolbar.activate(): kToolbarDevice, kToolbarDecoder,
    // kToolbarFilters.  EMERGENCY first, always red (D61).
    toolbar.alert("emergency", "EMERGENCY")
        .menu("Device", [this](Menu& m) { fillDeviceMenu(m); })
        .menu("Decoder", decoderIds)
        .action("auto")
        .action("observatory")
        .action("view.waterfall")   // (lit while the band waterfall is on)
        .action("view.tones")       // (lit while the tone waterfall is on)
        .menu("Tune", {"tune.up", "tune.down", "tune.up10", "tune.down10", "tune.mhzUp", "tune.mhzDown", "-", "tune.stepUp", "tune.stepDown",
                       "-", "tune.type", "mode.next", "mode.data", "station.next", "station.prev"})
        .menu("Radio", {"radio.mute", "radio.volUp", "radio.volDown", "-", "radio.sqlUp", "radio.sqlDown", "radio.wider", "radio.narrower", "-",
                        "radio.gainUp", "radio.gainDown", "radio.autoGain"})
        .menu("Filters", {"filter.blanker", "filter.nr", "filter.hum", "filter.notch", "filter.voice", "filter.limiter", "-", "filter.off"})
        .menu("Monitor", {"monitor.watch", "monitor.list", "monitor.follow", "mem.delete", "monitor.csv"})
        .menu("View", {"view.peak", "view.avg", "view.dc", "view.alerts", "view.audio", "view.waterfall", "view.tones", "-", "view.zoomIn", "view.zoomOut", "view.floorUp",
                       "view.floorDown", "view.rangeUp", "view.rangeDown", "view.colors", "view.theme", "-", "view.lists", "app.help", "-",
                       // the decoders' own views (the Decoder menu is full: a menu does not scroll)
                       "adsb.view", "map.globe", "js8.view", "gnss.view", "gnss.position", "ftx.dashboard", "ftx.map", "picture.big", "picture.style",
                       "tv.view", "tv.nextService", "tv.pixels", "tv.record"})
        .menu("Memory", {"mem.save", "mem.delete", "mem.show", "mem.scan"})
        // Everything used now and then in one menu; the buttons are the
        // everyday ones.
        .menu("Tools", {"emergency", "emergency.ics213", "emergency.region", "emergency.watch", "observatory", "-", "view.settings", "setup", "view.theme", "-", "label", "log", "calibrate", "clock.set", "survey", "-", "replay", "iq.save",
                        "picture.save", "snapshot"})
        .action("scan.band", "Scan")
        .action("radio.record", "Record")
        .action("app.quit");  // (Help: F1, h, ?, View; its button made room for EMERGENCY, D61)
    // The frequency display: a click types a new one, the wheel tunes.
    app.onUnhandled = [this](const Event& e) {
        if (obsShown && obsPanel.globe.handle(e)) return;
        if (WorldView* w = worldShown())
            if (w->handle(e)) return;
        if (e.type == EventType::Mouse && freqText.bounds.contains(e.x, e.y)) {
            if (e.button == MouseButton::WheelUp) tune(stepped(1), false);
            else if (e.button == MouseButton::WheelDown) tune(stepped(-1), false);
            else if (e.button == MouseButton::Left && e.action == MouseAction::Press) this->askFrequency();
        }
    };
}

// ------------------------------------------------------------------ update --

// ---------------------------------------------------------------- settings --

namespace {

// "HH:MM" of a broadcast time (ISDB-T sends local time: shown as it is).
std::string hhmmLocal(long long t) {
    const std::time_t tt = static_cast<std::time_t>(t);
    std::tm tm;
    if (!gmtime_r(&tt, &tm)) return "--:--";
    char b[8];
    std::snprintf(b, sizeof b, "%02d:%02d", tm.tm_hour, tm.tm_min);
    return b;
}


// SDR++'s band plan colours (its default bandColors), by family.
Rgb bandColour(const std::string& kind) {
    if (kind == "amateur") return rgb(255, 0, 0);
    if (kind == "aviation") return rgb(0, 255, 0);
    if (kind == "broadcast") return rgb(0, 0, 255);
    if (kind == "marine") return rgb(0, 255, 255);
    if (kind == "military") return rgb(255, 255, 0);
    return rgb(128, 128, 128);
}
const double kBandBlend = 0.5;  // a band's colour halfway into the background

// A path the user typed: "~/" is their home.
std::string userPath(const std::string& typed) {
    const char* home = std::getenv("HOME");
    if (typed.compare(0, 2, "~/") == 0 && home && home[0] == '/') return std::string(home) + typed.substr(1);
    return typed;
}

// Display > Trace color's choices: "Theme" (follows the theme), then the fixed ones.
std::vector<std::string> traceColorNames() {
    std::vector<std::string> n(1, "Theme");
    for (int i = 0; i < kTraceColorCount; ++i) n.push_back(kTraceColors[i].name);
    return n;
}

// How the spectra are drawn (Graphicx Plot::Style).
std::vector<std::string> traceNames() {
    std::vector<std::string> n;
    n.push_back("Line");    // thin dots, as the scope
    n.push_back("Shaded");  // the line over a soft glow of its colour (the theme's)
    n.push_back("Filled");
    n.push_back("ASCII");   // plain characters ' - _ | over the same glow
    n.push_back("ASCII line");  // those characters alone, no background
    n.push_back("Dots");        // the line over a halftone of braille dots, denser higher up
    return n;
}


}  // namespace

void Ui::Impl::buildSettings() {
    settings.clear();
    fmListNames.clear();
    for (size_t i = 0; i < store.lists.size(); ++i) fmListNames.push_back(store.lists[i].name);
    std::vector<std::string> planNames;
    for (size_t i = 0; i < plans.size(); ++i) planNames.push_back(plans[i].name);
    if (planNames.empty()) planNames.push_back("(none)");
    std::string planNote;
    if (setPlan >= 0 && setPlan < static_cast<int>(plans.size())) {
        const BandPlan& bp = plans[static_cast<size_t>(setPlan)];
        planNote = "Country: " + (bp.country.empty() ? std::string("-") : bp.country) +
                   (bp.countryCode.empty() ? std::string() : " (" + bp.countryCode + ")") +
                   "\nAuthor: " + (bp.author.empty() ? std::string("-") : bp.author) +
                   (bp.source == "built in" ? std::string() : "\nFile: " + bp.source);
    }
    std::vector<std::string> themeChoices(themes.begin(), themes.end());
    std::vector<std::string> mapChoices(1, "Theme's own");
    for (size_t i = 0; i < maps.size(); ++i) mapChoices.push_back(colormapName(maps[i]));
    const char* fmDisp[] = {"Top", "Bottom", "Off"};
    const char* planPos[] = {"Top", "Bottom"};
    settingsDevices = shownDevices();
    std::vector<std::string> devices;
    for (size_t i = 0; i < settingsDevices.size(); ++i) devices.push_back(settingsDevices[i].label);
    const double rate = snap.sampleRate > 0 ? snap.sampleRate : options.sampleRate;
    rateChoices = sampleRateChoices(radio.sourceId(), rate, radio.sampleRateRanges());
    std::vector<std::string> rates;
    for (size_t i = 0; i < rateChoices.size(); ++i) rates.push_back(fmt("%.3f MS/s", rateChoices[i] / 1e6));
    if (rates.empty()) rates.push_back("(fixed by the source)");
    std::vector<std::string> modeNames, steps, offsets;
    for (int i = 0; i < kModeCount; ++i) modeNames.push_back(dsp::modeName(kModes[i]));
    for (int i = 0; i < kStepCount; ++i) steps.push_back(formatShort(kSteps[i]));
    for (size_t i = 0; i < sizeof kOffsetModes / sizeof kOffsetModes[0]; ++i) offsets.push_back(kOffsetModes[i]);
    const char* direct[] = {"Off", "I branch", "Q branch"};
    const char* deemph[] = {"None", "50 us", "75 us"};
    const char* nr[] = {"Off", "Low", "Medium", "High"};
    const char* rec[] = {"Audio (WAV)", "Baseband (IQ .cu8)"};
    // The baseband filter steps of a receiver that has them (a HackRF).
    filterChoices.assign(1, 0.0);
    const std::vector<double> filters = radio.basebandFilters();
    filterChoices.insert(filterChoices.end(), filters.begin(), filters.end());
    std::vector<std::string> filterNames(1, "Auto");
    for (size_t i = 1; i < filterChoices.size(); ++i) filterNames.push_back(fmt("%.2f MHz", filterChoices[i] / 1e6));
    const char* receivers[] = {"plain", "trellis", "loop"};
    varaToForm();
    syncSettings();
    // Source: only what this receiver has (D35).
    const std::string id = radio.sourceId();
    settingsSourceId = id;
    const bool stages = radio.hasGainStages(), rtl = id.compare(0, 4, "rtl:") == 0;
    settings.section("Source", true)
        .choice("Device", devices, &setDevice)
        .button("Refresh devices", [this]() { buildSettings(); });
    // A transceiver's sound rate is fixed; its scope's width is what can change.
    spanChoices = radio.scopeSpans();
    if (spanChoices.empty()) {
        settings.choice("Sample rate", rates, &setRate);
    } else {
        std::vector<std::string> spans;
        for (size_t i = 0; i < spanChoices.size(); ++i) spans.push_back(formatShort(spanChoices[i]));
        settings.choice("Scope span", spans, &setSpan);
    }
    if (stages) {
        const GainStageLimits lim = radio.gainStageLimits();
        vgaLabel = lim.vgaName.empty() ? std::string("VGA gain") : lim.vgaName;
        ampLabel = lim.ampName.empty() ? std::string("Amp (+14 dB)") : lim.ampName;
        settings.choice("Baseband filter", filterNames, &setBaseband)
            .number("PPM correction", &setPpm, -200, 200)
            .slider("LNA gain", 0, lim.maxLna, &setLna, lim.lnaStep)
            .slider(vgaLabel, 0, lim.maxVga, &setVga, lim.vgaStep)
            .check(ampLabel, &setAmp)
            .add("Auto gain", autoGain)
            .add("Bias T", biasTee);
    } else {
        if (rtl) settings.choice("Direct sampling", std::vector<std::string>(direct, direct + 3), &setDirect);
        settings.number("PPM correction", &setPpm, -200, 200)
            .add("Gain", gain)
            .add(rtl ? "Tuner AGC" : "Auto gain", autoGain)
            .add("Bias T", biasTee);
        if (rtl) settings.check("Offset tuning", &setOffsetTuning).check("RTL AGC", &setRtlAgc);
    }
    settings.check("IQ correction", &setIqCorr)
        .check("Invert IQ", &setInvert)
        .choice("Offset mode", offsets, &setOffsetMode)
        .number("Offset (MHz)", &setOffsetMhz, kOffsetLowestMhz, kOffsetHighestMhz, 0.1, 3)
        .section("Radio", true)
        .choice("Mode", modeNames, &setModeIdx)
        .add("Bandwidth", bandwidth)
        .choice("Snap interval", steps, &setStep)
        .choice("De-emphasis", std::vector<std::string>(deemph, deemph + 3), &setDeemph)
        .add("Squelch", squelch)
        .choice("Noise reduction", std::vector<std::string>(nr, nr + 4), &setNr)
        .check("High pass", &setHighPass)
        .check("Low pass", &setLowPass)
        .add("Stereo", stereo)
        .check("Decode RDS", &setRds)
        .add("Volume", volume)
        .section("Display", false)
        .choice("Theme", themeChoices, &setThemeIdx)
        .choice("Color map", mapChoices, &setMapIdx)
        .add("Zoom", zoom)
        .add("WF floor", wfFloor)
        .add("WF range", wfRange)
        .choice("Trace", traceNames(), &setTrace)
        .choice("Trace color", traceColorNames(), &setTraceColor)
        .check("Hide DC spike", &setHideSpike)
        .section("Frequency Manager", false)
        .choice("List", fmListNames, &setFmList)
        .button("New list", [this]() { fmNewList(); })
        .button("Rename list", [this]() { fmRenameList(); })
        .button("Delete list", [this]() { fmDeleteList(); })
        .check("On spectrum", &setFmShown)
        .add("", fmBox, 6)
        .button("Add here", [this]() { fmAdd(); })
        .button("Edit", [this]() { fmEdit(); })
        .button("Remove", [this]() { fmRemove(); })
        .button("Apply", [this]() { fmApply(); })
        .button("Import", [this]() { fmImport(); })
        .button("Export", [this]() { fmExport(); })
        .note("Apply tunes to the bookmark; Import / Export use SDR++'s bookmark files")
        .choice("Bookmark names", std::vector<std::string>(fmDisp, fmDisp + 3), &setFmDisplay)
        .section("Band Plan", false)
        .choice("Plan", planNames, &setPlan)
        .choice("Position", std::vector<std::string>(planPos, planPos + 2), &setPlanPos)
        .check("Show band plan", &setPlanOn)
        .note(planNote);
    buildIcomSection();  // (ICOM transceivers: their profiles; each also in Source > Device)
    // Decoder (D39): the running decoder's controls.
    settingsDecoderKey = snap.decoderOn ? std::string(dec::kindName(snap.decoderKind)) : std::string();
    if (snap.decoderOn && snap.decoderKind == dec::Kind::Rtty) {
        std::vector<std::string> shifts(1, "Auto"), bauds(1, "Auto");
        for (int i = 1; i < kRttyShiftCount; ++i) shifts.push_back(fmt("%.0f Hz", kRttyShifts[i]));
        for (int i = 1; i < kRttyBaudCount; ++i) bauds.push_back(fmt("%g baud", kRttyBauds[i]));
        const char* tones[] = {"Auto", "Manual", "Auto + lock"};
        const char* pol[] = {"Auto", "Normal", "Reverse"};
        settings.section("Decoder: RTTY", true)
            .choice("Tones", std::vector<std::string>(tones, tones + 3), &setRttyTones)
            .number("Mark (Hz)", &setRttyMark, static_cast<int>(kRttyMinHz), static_cast<int>(kRttyMaxHz), 5)
            .number("Space (Hz)", &setRttySpace, static_cast<int>(kRttyMinHz), static_cast<int>(kRttyMaxHz), 5)
            .choice("Shift", shifts, &setRttyShift)
            .choice("Speed", bauds, &setRttyBaud)
            .choice("Polarity", std::vector<std::string>(pol, pol + 3), &setRttyPolarity)
            .button("Grab signal", [this]() {
                double mk = 0, sp = 0;
                if (!rttyTones(mk, sp)) {
                    say("no RTTY pair found yet to grab");
                    return;
                }
                rtty.manual = true;
                rtty.mark = mk;
                rtty.space = sp;
                applyRtty();
                say(fmt("RTTY tones by hand: mark %.0f Hz", mk) + fmt(", space %.0f Hz", sp));
            })
            .button("Reset to Auto", [this]() {
                rtty = RttyTuning();
                applyRtty();
                say("RTTY: everything found automatically again");
            })
            .note("Drag S / M on the audio spectrum; between them moves both");
    }
    decControls.clear();
    decLabelKey.clear();
    if (snap.decoderOn && snap.decoderKind != dec::Kind::Rtty) {
        const dec::Kind kind = snap.decoderKind;
        decControls = decoderControls(kind);
        settings.section(std::string("Decoder: ") + dec::kindName(kind), true);
        bool autoNote = false;
        for (size_t i = 0; i < decControls.size(); ++i) {
            const DecoderControl& c = decControls[i];
            decLabelKey[c.label] = c.key;
            switch (c.type) {
                case DecoderControl::Choice: settings.choice(c.label, c.options, &decChoiceIdx[c.key]); break;
                case DecoderControl::Number:
                    settings.number(c.label, &decNumber[c.key], c.min, c.max, c.step);
                    autoNote = autoNote || c.zeroIsAuto;
                    break;
                case DecoderControl::Text: {
                    std::map<std::string, std::string>::const_iterator t = decValues.texts.find(c.key);
                    decTextValue[c.key] = t == decValues.texts.end() ? std::string() : t->second;
                    settings.text(c.label, &decTextValue[c.key]);
                    break;
                }
                case DecoderControl::Button: {
                    const std::string key = c.key;
                    settings.button(c.label, [this, kind, key]() {
                        const std::function<void(dec::Decoder&)> f = decoderButton(kind, key, decValues);
                        if (f) radio.decoderCommand(f);
                        else say("choose a mode first");
                    });
                    break;
                }
            }
        }
        if (kind == dec::Kind::Gnss) {  // R6q.20
            decTextValue["gnss_nmea"] = gnssNmeaTarget();  // (the command line's, if given)
            decTextValue["gnss_eph"] = gnssOrbitFile();
            setGnssBias = radio.settings().biasTee;
            double lat = 0, lon = 0;
            const std::string loc = gnssLocator();
            settings.button("Apply GNSS", [this]() { applyGnssTexts(); })
                .note("NMEA: pty, tcp:PORT or tcp:ADDRESS:PORT (empty: none); type, then Apply GNSS")
                .check(kAntennaPowerLabel, &setGnssBias)
                .note(std::string(kBiasTeeWarning) + kGnssBiasPutBack)
                .note(dsp::locatorToLatLon(loc, &lat, &lon) ? "Rough place: locator " + printable(loc, false, kLocatorShownMax) + " (Setup or --locator)"
                                                             : std::string("No rough place: set your locator (Setup) for coarse time"))
                .button("Use the fix", [this]() { app.actions().trigger("gnss.position"); });
        }
        if (decControls.empty()) {
            settings.note("Nothing to tune: this decoder finds everything by itself");
        } else {
            settings.button("Reset to Auto", [this]() {
                for (size_t i = 0; i < decControls.size(); ++i) {
                    decValues.numbers.erase(decControls[i].key);
                    decValues.texts.erase(decControls[i].key);
                }
                applyDecoderValues();
                radio.resetDecoder();  // (the decoder's own defaults back)
                applyGnssTexts(false);
                applyGnssOption("gnss_setloc");
                say("decoder: everything automatic again");
            });
            if (autoNote) settings.note("0 = Auto");
            if (!audioMarkers(kind, decValues, snap.decoder).empty())
                settings.note("Drag the markers on the audio spectrum to tune");
        }
    }
    settings.section("VARA", false)
        .text("Levels", &varaLevels)
        .text("Bandwidths", &varaBandwidths)
        .text("Seeds", &varaSeedsText)
        .button("Forget seeds", [this]() {
            varaSeedsText.clear();
            applyVara("Seeds");
        })
        .choice("OFDM receiver", std::vector<std::string>(receivers, receivers + 3), &varaReceiver)
        .check("Control frames", &varaControl)
        .number("Window (s)", &varaWindow, 6, 60, 1, 0)
        .number("Threads", &varaThreads, 0, 256)
        .check("Raw bytes", &varaRaw)
        .check("Brief", &varaBrief)
        .text("Phrase list", &varaPhrases)
        .text("Lessons", &varaLessons)
        .button("Learn phrases again", [this]() {
            std::remove((Store::directory() + "/vara-phrases.bin").c_str());
            applyVara("Lessons");
            say("the phrase list will be learned again from the lesson recording");
        })
        .text("Save to", &varaSave)
        .button("Decode a recording...", [this]() {
            ask("VARA HF", "WAV or FLAC file", "", [this](const std::string& path) {
                if (path.empty()) return;
                if (varaFileBusy) {
                    say("a recording is being decoded already");
                    return;
                }
                if (varaFileThread.joinable()) varaFileThread.join();
                varaFileBusy = true;
                const dec::vara::VaraOptions opt = options.vara;
                if (decoderPage != PageVara) startDecoder(dec::Kind::Vara);
                varaText.append("decoding " + path + "\n");
                varaFileThread = std::thread([this, path, opt]() {
                    std::string error;
                    const bool ok = dec::vara::decodeRecording(path, opt, [this](const std::string& line) {
                        std::lock_guard<std::mutex> lock(varaFileMutex);
                        varaFileLines += line + "\n";
                    }, error);
                    std::lock_guard<std::mutex> lock(varaFileMutex);
                    if (!ok) varaFileLines += "could not decode it: " + error + "\n";
                    varaFileBusy = false;
                });
            }, "every frame, control frame and message in it, as the live decoder reports them");
        })
        .section("Recorder", false)
        .choice("Record", std::vector<std::string>(rec, rec + 2), &setRecType)
        .text("Folder", &recFolder)
        .text("Name template", &recTemplate)
        .note("$t type  $f frequency  $h $m $s time  $d $M $y date")
        .button("Start / stop", [this]() { toggleRecording(); });
    settings.onFieldChange = [this](const std::string& label) { applySetting(label); };
    settings.labelWidth = 16;
    // Rebuilding (another receiver or decoder, a list renamed) keeps the
    // folds the user made; a section never folded opens as built.
    for (std::map<std::string, bool>::const_iterator i = sectionFolds.begin(); i != sectionFolds.end(); ++i)
        settings.setSectionOpen(i->first, i->second);
    settings.onSectionToggle = [this](const std::string& title, bool open) { sectionFolds[title] = open; };
    settingsBuilt = true;
    fillFmBox();
}

// [-] / [+]: every Settings section closed or open (kept across rebuilds, as
// a click on one title is).
void Ui::Impl::setAllSections(bool open) {
    const std::vector<std::string> titles = settings.sectionTitles();
    for (size_t i = 0; i < titles.size(); ++i) {
        settings.setSectionOpen(titles[i], open);
        sectionFolds[titles[i]] = open;
    }
    app.relayout();
}

// The bound variables from the radio (every frame: keys, menus and the
// control bar change the same settings).
void Ui::Impl::syncSettings() {
    const RadioSettings s = radio.settings();
    const std::string id = radio.sourceId();
    for (size_t i = 0; i < settingsDevices.size(); ++i)
        if (settingsDevices[i].id == id) setDevice = static_cast<int>(i);
    for (size_t i = 0; i < rateChoices.size(); ++i)
        if (std::fabs(rateChoices[i] - snap.sampleRate) < 1) setRate = static_cast<int>(i);
    for (size_t i = 0; i < spanChoices.size(); ++i)
        if (std::fabs(spanChoices[i] - radio.scopeSpan()) < 1) setSpan = static_cast<int>(i);
    setDirect = s.directSampling;
    setPpm = static_cast<int>(std::floor(s.ppm + 0.5));
    setOffsetTuning = s.offsetTuning;
    setRtlAgc = s.rtlAgc;
    if (radio.hasGainStages()) {
        const GainStages g = radio.gainStages();  // (where the gain control has moved it)
        setLna = g.lna;
        setVga = g.vga;
        setAmp = g.amp;
        setBaseband = 0;
        for (size_t i = 1; i < filterChoices.size(); ++i)
            if (std::fabs(filterChoices[i] - s.basebandFilterHz) < 1) setBaseband = static_cast<int>(i);
    }
    setIqCorr = s.iqCorrection;
    setInvert = s.invertIq;
    setModeIdx = modeIndex(s.mode);
    setStep = stepIndex;
    setDeemph = s.deemphasisUs < 1 ? 0 : s.deemphasisUs < 62.5 ? 1 : 2;
    setNr = std::max(0, std::min(3, s.noiseReduction));
    setHighPass = s.audioHighPass;
    setLowPass = s.audioLowPass;
    setRds = s.rds;
    setGnssBias = s.biasTee;
    setHideSpike = radio.hideCentreSpike();
    for (size_t i = 0; i < fmListNames.size(); ++i)
        if (fmListNames[i] == fmList) setFmList = static_cast<int>(i);
    if (MemoryList* l = store.findList(fmList)) setFmShown = l->shown;
    setThemeIdx = static_cast<int>(themeIndex);
    {
        double mk = 0, sp = 0;
        if (rttyTones(mk, sp)) {  // (the found tones while on Auto)
            setRttyMark = static_cast<int>(mk + 0.5);
            setRttySpace = static_cast<int>(sp + 0.5);
        } else {
            setRttyMark = static_cast<int>(rtty.mark + 0.5);
            setRttySpace = static_cast<int>(rtty.space + 0.5);
        }
        setRttyTones = rtty.manual ? 1 : rtty.lock ? 2 : 0;
        setRttyPolarity = rtty.polarity;
        setRttyShift = 0;
        for (int i = 1; i < kRttyShiftCount; ++i)
            if (kRttyShifts[i] == rtty.shift) setRttyShift = i;
        setRttyBaud = 0;
        for (int i = 1; i < kRttyBaudCount; ++i)
            if (kRttyBauds[i] == rtty.baud) setRttyBaud = i;
    }
    for (size_t i = 0; i < decControls.size(); ++i) {  // the other decoder's fields
        const DecoderControl& c = decControls[i];
        std::map<std::string, double>::const_iterator n = decValues.numbers.find(c.key);
        if (c.type == DecoderControl::Choice) {
            int idx = 0;
            for (size_t j = 1; n != decValues.numbers.end() && j < c.values.size(); ++j)
                if (c.values[j] == n->second) idx = static_cast<int>(j);
            decChoiceIdx[c.key] = idx;
        } else if (c.type == DecoderControl::Number) {
            decNumber[c.key] = n == decValues.numbers.end() ? 0 : static_cast<int>(std::floor(n->second + 0.5));
        }  // (a text field is filled when the panel is built: never overwritten while typed in)
    }
    setMapIdx = mapIndex + 1;
}

// The VARA section's fields from options.vara.
void Ui::Impl::varaToForm() {
    const dec::vara::VaraOptions& v = options.vara;
    varaLevels = dec::vara::formatLevels(v.levels);
    varaBandwidths = dec::vara::formatBandwidths(v.bandwidths);
    varaSeedsText = v.haveSeeds ? dec::vara::formatSeeds(v.tableSeed, v.whiteSeed) : std::string();
    varaReceiver = v.receiver == "plain" ? 0 : v.receiver == "trellis" ? 1 : 2;
    varaControl = v.control;
    varaWindow = v.window;
    varaThreads = v.threads;
    varaRaw = v.raw;
    varaBrief = v.brief;
    varaPhrases = v.phrases;
    varaLessons = v.lessons;
    varaSave = v.saveFolder;
}

// One VARA field changed: checked, kept in options.vara and the settings
// file, and given to the VARA decoder if it runs.  A field that does not
// parse is put back as it was (the reason said).
void Ui::Impl::applyVara(const std::string& label) {
    dec::vara::VaraOptions v = options.vara;
    std::string error;
    bool ok = true;
    if (label == "Levels") ok = dec::vara::parseLevels(varaLevels, v.levels, error);
    else if (label == "Bandwidths") ok = dec::vara::parseBandwidths(varaBandwidths, v.bandwidths, error);
    else if (label == "Seeds") {
        if (varaSeedsText.empty()) v.haveSeeds = false;
        else ok = v.haveSeeds = dec::vara::parseSeeds(varaSeedsText, v.tableSeed, v.whiteSeed, error);
        varaSeedsSaved = false;
    } else if (label == "OFDM receiver") v.receiver = varaReceiver == 0 ? "plain" : varaReceiver == 1 ? "trellis" : "loop";
    else if (label == "Control frames") v.control = varaControl;
    else if (label == "Window (s)") v.window = varaWindow;
    else if (label == "Threads") v.threads = varaThreads;
    else if (label == "Raw bytes") v.raw = varaRaw;
    else if (label == "Brief") v.brief = varaBrief;
    else if (label == "Phrase list") v.phrases = varaPhrases;
    else if (label == "Lessons") v.lessons = varaLessons;
    else if (label == "Save to") v.saveFolder = varaSave;
    if (ok) ok = dec::vara::checkOptions(v, error);
    if (!ok) {
        say(printable(error));
        varaToForm();  // back as it was
        return;
    }
    options.vara = v;
    store.set("vara_levels", dec::vara::formatLevels(v.levels));
    store.set("vara_bw", dec::vara::formatBandwidths(v.bandwidths));
    store.set("vara_seeds", v.haveSeeds ? dec::vara::formatSeeds(v.tableSeed, v.whiteSeed) : std::string());
    store.set("vara_receiver", v.receiver);
    store.set("vara_control", v.control ? "1" : "0");
    store.setNumber("vara_window", v.window);
    store.setNumber("vara_threads", v.threads);
    store.set("vara_raw", v.raw ? "1" : "0");
    store.set("vara_brief", v.brief ? "1" : "0");
    store.set("vara_phrases", v.phrases);
    store.set("vara_lessons", v.lessons);
    store.set("vara_save", v.saveFolder);
    if (snap.decoderOn && snap.decoderKind == dec::Kind::Vara) radio.decoderCommand(varaSetup(v, Store::directory()));
}

// --------------------------------------------------------- settings apply --

void Ui::Impl::applySetting(const std::string& label) {
    std::map<std::string, std::string>::const_iterator dk = decLabelKey.find(label);
    if (dk != decLabelKey.end()) {  // the running decoder's control (D39)
        for (size_t i = 0; i < decControls.size(); ++i) {
            const DecoderControl& c = decControls[i];
            if (c.key != dk->second) continue;
            if (c.type == DecoderControl::Choice) {
                const int idx = decChoiceIdx[c.key];
                if (idx > 0 && idx < static_cast<int>(c.values.size())) decValues.numbers[c.key] = c.values[static_cast<size_t>(idx)];
                else decValues.numbers.erase(c.key);
            } else if (c.type == DecoderControl::Number) {
                const int v = std::max(c.min, std::min(c.max, decNumber[c.key]));
                if (v == 0) decValues.numbers.erase(c.key);
                else decValues.numbers[c.key] = v;
            } else if (c.type == DecoderControl::Text) {
                const std::string t = cleanLead(decTextValue[c.key]);
                if (t.empty()) decValues.texts.erase(c.key);
                else decValues.texts[c.key] = t;
            }
        }
        if (dk->second == "gnss_nmea") options.gnssNmea.clear();       // (the field replaces the command line's, R6q.20)
        if (dk->second == "gnss_eph") options.gnssEphemeris.clear();
        applyDecoderValues();
        if (dk->second == "gnss_setloc") applyGnssOption(dk->second);  // (texts: on [ Apply GNSS ])
        return;
    }
    if (label == kAntennaPowerLabel) {
        askGnssBias();
        return;
    }
    if (label == "Radio profile") {
        icomToForm(icomSel);
        buildSettings();
        return;
    }
    if (label == "Connection") {
        icomCollect();
        buildSettings();  // (its own fields)
        return;
    }
    if (label == "Device") {
        if (setDevice >= 0 && setDevice < static_cast<int>(settingsDevices.size())) {
            const DeviceChoice c = settingsDevices[static_cast<size_t>(setDevice)];
            if (c.id != radio.sourceId()) {
                useSource(makeSource(c, snap.sampleRate > 0 ? snap.sampleRate : 2048000, radio.settings().frequency), c.label);
            }
        }
    } else if (label == "Scope span") {
        if (setSpan >= 0 && setSpan < static_cast<int>(spanChoices.size())) {
            const double hz = spanChoices[static_cast<size_t>(setSpan)];
            if (radio.setScopeSpan(hz)) {
                store.setNumber("scope_span", hz);  // (the next radio starts with it too)
                say("scope span " + formatShort(hz));
            } else {
                say("the radio refused that scope span");
            }
        }
    } else if (label == "Sample rate") {
        if (setRate >= 0 && setRate < static_cast<int>(rateChoices.size()) && !radio.setSampleRate(rateChoices[static_cast<size_t>(setRate)]))
            say("the receiver refused that sample rate");
    } else if (label == "Direct sampling") {
        radio.setDirectSampling(setDirect);
    } else if (label == "PPM correction") {
        radio.setPpm(setPpm);
    } else if (label == "Offset tuning") {
        radio.setOffsetTuning(setOffsetTuning);
    } else if (label == "RTL AGC") {
        radio.setRtlAgc(setRtlAgc);
    } else if (label == "LNA gain" || label == vgaLabel || label == ampLabel) {
        const GainStages g = {setLna, setVga, setAmp, 0};
        radio.setGainStages(g);
        autoGain.checked = false;
    } else if (label == "List") {
        if (setFmList >= 0 && setFmList < static_cast<int>(fmListNames.size())) fmList = fmListNames[static_cast<size_t>(setFmList)];
        fillFmBox();
    } else if (label == "On spectrum") {
        if (MemoryList* l = store.findList(fmList)) l->shown = setFmShown;
    } else if (label == "Plan") {
        buildSettings();  // (its country and author)
    } else if (label == "Theme") {
        if (setThemeIdx >= 0 && setThemeIdx < static_cast<int>(themes.size())) {
            themeIndex = static_cast<size_t>(setThemeIdx);
            app.setTheme(theme(themes[themeIndex]));
            waterfall.clear();
        }
    } else if (label == "Color map") {
        mapIndex = setMapIdx >= 1 && setMapIdx <= static_cast<int>(maps.size()) ? setMapIdx - 1 : -1;
        waterfall.clear();
    } else if (label == "Tones") {
        if (setRttyTones == 1 && !rtty.manual) {  // Manual from Auto: start on the tones in use
            double mk = 0, sp = 0;
            if (rttyTones(mk, sp)) {
                rtty.mark = mk;
                rtty.space = sp;
            }
        }
        rtty.manual = setRttyTones == 1;
        rtty.lock = setRttyTones == 2;
        rttyLockSince = -1;
        applyRtty();
    } else if (label == "Mark (Hz)" || label == "Space (Hz)") {
        const bool wasReversed = rtty.mark < rtty.space;
        rtty.manual = true;
        rtty.mark = setRttyMark;
        rtty.space = setRttySpace;
        if ((rtty.mark < rtty.space) != wasReversed || rtty.polarity != 0) rtty.polarity = rtty.mark < rtty.space ? 2 : 1;
        applyRtty();
    } else if (label == "Shift") {
        const double sh = setRttyShift > 0 && setRttyShift < kRttyShiftCount ? kRttyShifts[setRttyShift] : 0;
        if (rtty.manual && sh > 0) {  // both tones around their centre, that far apart
            const double c = (rtty.mark + rtty.space) / 2, dir = rtty.mark >= rtty.space ? 1 : -1;
            rtty.mark = c + dir * sh / 2;
            rtty.space = c - dir * sh / 2;
        }
        rtty.shift = sh;
        applyRtty();
    } else if (label == "Speed") {
        rtty.baud = setRttyBaud > 0 && setRttyBaud < kRttyBaudCount ? kRttyBauds[setRttyBaud] : 0;
        applyRtty();
    } else if (label == "Polarity") {
        rtty.polarity = setRttyPolarity >= 0 && setRttyPolarity <= 2 ? setRttyPolarity : 0;
        if (rtty.manual && rtty.polarity != 0) {  // the labels follow: mark high (normal) or low (reverse)
            const double lo = std::min(rtty.mark, rtty.space), hi = std::max(rtty.mark, rtty.space);
            rtty.mark = rtty.polarity == 2 ? lo : hi;
            rtty.space = rtty.polarity == 2 ? hi : lo;
        }
        applyRtty();
    } else if (label == "Trace color") {
        if (setTraceColor < 0 || setTraceColor > kTraceColorCount) setTraceColor = 0;
        applyTraceColor();
        store.set("trace_color", setTraceColor == 0 ? std::string("theme") : std::string(kTraceColors[setTraceColor - 1].name));
    } else if (label == "Trace") {
        setTrace = setTrace >= 0 && setTrace <= 5 ? setTrace : 1;
        applyTrace();
        const char* const names[] = {"line", "shaded", "filled", "ascii", "ascii_line", "dots"};
        store.set("trace", names[setTrace]);
    } else if (label == "Baseband filter") {
        if (setBaseband >= 0 && setBaseband < static_cast<int>(filterChoices.size()))
            radio.setBasebandFilter(filterChoices[static_cast<size_t>(setBaseband)]);
    } else if (label == "IQ correction") {
        radio.setIqCorrection(setIqCorr);
    } else if (label == "Invert IQ") {
        radio.setInvertIq(setInvert);
    } else if (label == "Offset mode") {
        const int i = std::max(0, std::min(kOffsetModeCount - 1, setOffsetMode));
        if (i != 1) setOffsetMhz = kOffsetMhz[i];
        radio.setUpconverter(setOffsetMhz * 1e6);
        store.setNumber("upconverter", setOffsetMhz * 1e6);
    } else if (label == "Offset (MHz)") {
        setOffsetMode = offsetModeFor(setOffsetMhz);
        radio.setUpconverter(setOffsetMhz * 1e6);
        store.setNumber("upconverter", setOffsetMhz * 1e6);
    } else if (label == "Mode") {
        setMode(kModes[std::max(0, std::min(kModeCount - 1, setModeIdx))]);
    } else if (label == "Snap interval") {
        setStepIndex(setStep);
    } else if (label == "De-emphasis") {
        radio.setDeemphasis(setDeemph == 0 ? 0 : setDeemph == 1 ? 50 : 75);
    } else if (label == "Noise reduction") {
        RadioSettings f = radio.settings();
        f.noiseReduction = std::max(0, std::min(3, setNr));
        radio.setFilters(f);
    } else if (label == "High pass") {
        radio.setAudioHighPass(setHighPass);
    } else if (label == "Low pass") {
        radio.setAudioLowPass(setLowPass);
    } else if (label == "Decode RDS") {
        radio.setRds(setRds);
    } else if (label == "Hide DC spike") {
        radio.setHideCentreSpike(setHideSpike);
        store.set("hide_centre_spike", setHideSpike ? "1" : "0");
    } else if (label == "Levels" || label == "Bandwidths" || label == "Seeds" || label == "OFDM receiver" ||
               label == "Control frames" || label == "Window (s)" || label == "Threads" || label == "Raw bytes" ||
               label == "Brief" || label == "Phrase list" || label == "Lessons" || label == "Save to") {
        applyVara(label);
    } else if (label == "Record" || label == "Folder" || label == "Name template") {
        store.set("rec_type", setRecType ? "1" : "0");
        store.set("rec_folder", recFolder);
        store.set("rec_template", recTemplate);
    }
}

// ------------------------------------------------------------- control bar --

void Ui::Impl::setupControlBar() {
    tuneSpin.label = "Freq";
    tuneSpin.tooltip = "click the arrows (or turn the wheel) to tune by one step";
    tuneSpin.setFormat([](double v) { return formatShort(v); });
    tuneSpin.onChange = [this](double v) {  // its arrows: one step on the grid
        const double f = radio.settings().frequency, d = v - f;
        if (std::fabs(d - step()) < 0.5) tune(stepped(1), false);
        else if (std::fabs(d + step()) < 0.5) tune(stepped(-1), false);
        else tune(v);
    };
    stepSpin.label = "Step";
    stepSpin.tooltip = "the tuning step";
    stepSpin.setRange(0, kStepCount - 1);
    stepSpin.setFormat([this](double v) {
        const int i = std::max(0, std::min(kStepCount - 1, static_cast<int>(v + 0.5)));
        return formatShort(i == stepIndex ? step() : kSteps[i]);
    });
    stepSpin.onChange = [this](double v) {
        const int i = static_cast<int>(v + 0.5);
        if (i != stepIndex) setStepIndex(i);  // (the same index: a [match]ed step stays)
    };
    matchButton.label = "[match]";
    matchButton.brackets = false;
    matchButton.padded = false;
    matchButton.solid = true;  // a button's own colour, side to side
    matchButton.tooltip = "make the step the bandwidth (the filter's width)";
    matchButton.onPress = [this]() { matchStep(); };
    filterSpin.label = "Filter";
    filterSpin.tooltip = "the receive filter's width";
    filterSpin.setFormat([](double v) { return formatShort(v); });
    filterSpin.onChange = [this](double v) { bandwidth.set(v); };
    volSpin.label = "Vol";
    volSpin.tooltip = "volume (+ / -)";
    volSpin.setRange(0, 100).setStep(5).setFormat([](double v) { return fmt("%.0f%%", v); });
    volSpin.onChange = [this](double v) { volume.set(v); };
    sqlSpin.label = "Squelch";
    sqlSpin.tooltip = "squelch (S / s): silences the sound below this level";
    sqlSpin.setRange(-120, 0).setStep(2).setFormat([](double v) { return v <= -120 ? std::string("off") : fmt("%.0f dB", v); });
    sqlSpin.onChange = [this](double v) { squelch.set(v); };
    gainSpin.label = "Gain";
    gainSpin.tooltip = "RF gain (G / g); below the lowest step: automatic";
    gainSpin.setFormat([this](double v) {
        const int i = static_cast<int>(std::floor(v + 0.5));
        if (i < 0 || gainSteps.empty()) return std::string("auto");
        return fmt("%.1f dB", gainSteps[std::min(static_cast<size_t>(i), gainSteps.size() - 1)]);
    });
    gainSpin.onChange = [this](double v) {
        if (v < -0.5) app.trigger("radio.autoGain");
        else gain.set(v);
    };
    muteToggle.label = "Mute";
    muteToggle.tooltip = "mute (Space)";
    muteToggle.onChange = [this](bool on) { radio.setMuted(on); };
    settingsCollapse.label = "[-]";
    settingsCollapse.brackets = false;
    settingsCollapse.padded = false;
    settingsCollapse.tooltip = "Settings: collapse every section";
    settingsCollapse.onPress = [this]() { setAllSections(false); };
    settingsExpand.label = "[+]";
    settingsExpand.brackets = false;
    settingsExpand.padded = false;
    settingsExpand.tooltip = "Settings: expand every section";
    settingsExpand.onPress = [this]() { setAllSections(true); };
    tuneButton.label = "\xE2\x9A\xA1 TUNE ATU";
    tuneButton.tooltip = "start the radio's antenna tuner (it transmits a low carrier while it tunes)";
    tuneButton.onPress = [this]() {
        if (radio.tunerState() == 1) return;
        if (radio.startTuner()) say("Tuning the antenna: the radio transmits a carrier for a few seconds");
    };
    syncControlBar();
}

// The bar shows what is true now, whoever changed it (keys, menus, sliders).
void Ui::Impl::syncControlBar() {
    // A click on the bar must not keep the keyboard: the arrow keys tune.
    // (A box being typed into keeps it until Enter or Esc.)  The same for
    // the Settings panel after a click, unless a text field there is being
    // typed into; entered from the keyboard (, or Tab) it keeps the keys.
    Widget* f = app.focused();
    if (f == &settings && lastInputMouse) {
        Widget* field = settings.focusedWidget();
        if (!field || !dynamic_cast<TextInput*>(field)) app.clearFocus();
    }
    SpinBox* spins[] = {&tuneSpin, &stepSpin, &filterSpin, &volSpin, &sqlSpin, &gainSpin};
    for (size_t i = 0; i < 6; ++i)
        if (f == spins[i] && !spins[i]->editing()) app.clearFocus();
    if (f == &muteToggle) app.clearFocus();
    const RadioSettings s = radio.settings();
    const double top = radio.maxFrequency();
    tuneSpin.setRange(kMinDialHz, top > 0 ? top : 1.766e9).setStep(step());
    if (!tuneSpin.editing()) tuneSpin.setValue(s.frequency);
    if (!stepSpin.editing()) stepSpin.setValue(stepIndex);
    filterSpin.setRange(bandwidth.min, bandwidth.max).setStep(bandwidth.step);
    if (!filterSpin.editing()) filterSpin.setValue(s.bandwidth > 0 ? s.bandwidth : dsp::defaultBandwidth(s.mode));
    if (!volSpin.editing()) volSpin.setValue(volume.value);
    if (!sqlSpin.editing()) sqlSpin.setValue(squelch.value);
    gainSpin.setRange(-1, gainSteps.empty() ? -1 : static_cast<double>(gainSteps.size() - 1));
    if (!gainSpin.editing()) gainSpin.setValue(isAutoGain(radio.currentGainDb()) ? -1 : gain.value);
    muteToggle.checked = s.muted;
}

// ------------------------------------------------------------ RTTY by hand --
// D39: the audio spectrum's S / M markers and the Decoder section.

std::function<void(dec::Decoder&)> Ui::Impl::rttySetup() const {
    const RttyTuning r = rtty;
    return [r](dec::Decoder& d) {
        dec::RttyDecoder* x = dynamic_cast<dec::RttyDecoder*>(&d);
        if (!x) return;
        x->setManualTones(r.manual ? std::min(r.mark, r.space) : 0, r.manual ? std::max(r.mark, r.space) : 0);
        x->setFixedShift(r.manual ? 0 : r.shift);
        x->setFixedBaud(r.baud);
        if (r.polarity == 0) {
            x->setAutoReverse(true);
        } else {
            x->setAutoReverse(false);
            x->setReverse(r.polarity == 2);
        }
    };
}

void Ui::Impl::applyRtty() {
    rtty.mark = std::max(kRttyMinHz, std::min(kRttyMaxHz, rtty.mark));
    rtty.space = std::max(kRttyMinHz, std::min(kRttyMaxHz, rtty.space));
    if (std::fabs(rtty.mark - rtty.space) < kRttyMinShift)  // (keep them apart, mark on its side)
        rtty.mark = rtty.space + (rtty.mark >= rtty.space ? kRttyMinShift : -kRttyMinShift);
    const std::function<void(dec::Decoder&)> f = rttySetup();
    if (snap.decoderOn && snap.decoderKind == dec::Kind::Rtty) {
        radio.decoderCommand(f);
        radio.setDecoderSetup(f);
    }
    store.set("rtty_tones", rtty.manual ? "manual" : rtty.lock ? "lock" : "auto");
    store.setNumber("rtty_mark", rtty.mark);
    store.setNumber("rtty_space", rtty.space);
    store.setNumber("rtty_shift", rtty.shift);
    store.setNumber("rtty_baud", rtty.baud);
    store.set("rtty_polarity", rtty.polarity == 1 ? "normal" : rtty.polarity == 2 ? "reverse" : "auto");
}

void Ui::Impl::loadRtty() {
    rtty.manual = store.get("rtty_tones", "auto") == "manual";
    rtty.lock = store.get("rtty_tones", "auto") == "lock";
    const double m = store.getNumber("rtty_mark", rtty.mark), sp = store.getNumber("rtty_space", rtty.space);
    if (m >= kRttyMinHz && m <= kRttyMaxHz && sp >= kRttyMinHz && sp <= kRttyMaxHz && std::fabs(m - sp) >= kRttyMinShift) {
        rtty.mark = m;
        rtty.space = sp;
    }
    const double sh = store.getNumber("rtty_shift", 0), b = store.getNumber("rtty_baud", 0);
    for (int i = 0; i < kRttyShiftCount; ++i)
        if (kRttyShifts[i] == sh) rtty.shift = sh;
    for (int i = 0; i < kRttyBaudCount; ++i)
        if (std::fabs(kRttyBauds[i] - b) < 0.005) rtty.baud = kRttyBauds[i];
    const std::string p = store.get("rtty_polarity", "auto");
    rtty.polarity = p == "normal" ? 1 : p == "reverse" ? 2 : 0;
}

void Ui::Impl::rttyLock() {
    // The decoder searches the audio (250-3000 Hz) for two peaks a standard shift apart and
    // reads them; with the lock the dial then follows them: the pair's centre held at
    // 1500 Hz in the audio (where RTTY's plan expects it, the dial on the signal), moved
    // when it has stayed more than 8 Hz off for 0.6 s, at most every 1.5 s.  The decoder
    // is not reset by these moves (Radio::nudge): it follows its tones.
    if (!rtty.lock || rtty.manual || !(snap.decoderOn && snap.decoderKind == dec::Kind::Rtty) || !snap.decoder.signal) {
        rttyLockSince = -1;
        return;
    }
    const double hi = snap.decoder.toneHz, lo = hi - snap.decoder.shiftHz;
    if (!(hi > 0 && lo > 0 && hi > lo)) {
        rttyLockSince = -1;
        return;
    }
    const double err = (hi + lo) / 2 - 1500;
    const double now = static_cast<double>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                               std::chrono::steady_clock::now().time_since_epoch()).count()) / 1000.0;
    if (std::fabs(err) <= 8) {
        rttyLockSince = -1;
        return;
    }
    if (rttyLockSince < 0 || std::fabs(err - rttyLockErr) > 15) {  // (a new reading: wait for it to hold)
        rttyLockSince = now;
        rttyLockErr = err;
        return;
    }
    if (now - rttyLockSince < 0.6 || (rttyLockLast >= 0 && now - rttyLockLast < 1.5)) return;
    const RadioSettings s = radio.settings();
    const double dir = s.mode == dsp::Mode::LSB ? -1 : 1;  // (USB: a tone higher in the audio is higher on air)
    radio.nudge(s.frequency + dir * std::floor(err + 0.5));
    rttyLockLast = now;
    rttyLockSince = -1;
}

bool Ui::Impl::rttyTones(double& mark, double& space) const {
    if (!(snap.decoderOn && snap.decoderKind == dec::Kind::Rtty)) return false;
    if (rtty.manual) {  // the two tones set; which is mark follows the polarity (Auto: the decoder's)
        const double lo = std::min(rtty.mark, rtty.space), hi = std::max(rtty.mark, rtty.space);
        const bool inv = rtty.polarity == 2 || (rtty.polarity == 0 && snap.decoder.inverted);
        mark = inv ? lo : hi;
        space = inv ? hi : lo;
        return true;
    }
    const double hi = snap.decoder.toneHz, lo = hi - snap.decoder.shiftHz;
    if (!(hi > 0 && lo > 0 && hi > lo)) return false;
    mark = snap.decoder.inverted ? lo : hi;  // (reversed: mark is the lower tone)
    space = snap.decoder.inverted ? hi : lo;
    return true;
}

// ------------------------------------------------------ decoder controls --
// D39: every other decoder's controls, from DecoderControls.h's tables.

std::function<void(dec::Decoder&)> Ui::Impl::controlsSetup(dec::Kind kind) const {
    const DecoderValues v = decValues;
    return [kind, v](dec::Decoder& d) { applyDecoderControls(kind, v, d); };
}

void Ui::Impl::applyDecoderValues() {
    if (snap.decoderOn && snap.decoderKind != dec::Kind::Rtty) {
        const std::function<void(dec::Decoder&)> f = controlsSetup(snap.decoderKind);
        radio.decoderCommand(f);
        radio.setDecoderSetup(f);
    }
    // Saved: every value set; those back on Auto removed.
    const std::vector<dec::Kind> kinds = dec::allKinds();
    for (size_t k = 0; k < kinds.size(); ++k) {
        const std::vector<DecoderControl> cs = decoderControls(kinds[k]);
        for (size_t i = 0; i < cs.size(); ++i) {
            const std::string key = "dec_" + cs[i].key;
            if (cs[i].type == DecoderControl::Text) {
                std::map<std::string, std::string>::const_iterator t = decValues.texts.find(cs[i].key);
                if (t != decValues.texts.end()) store.set(key, t->second);
                else store.values.erase(key);
            } else if (cs[i].type != DecoderControl::Button) {
                std::map<std::string, double>::const_iterator n = decValues.numbers.find(cs[i].key);
                if (n != decValues.numbers.end()) store.setNumber(key, n->second);
                else store.values.erase(key);
            }
        }
    }
}

void Ui::Impl::loadDecoderValues() {
    // Only values a control can hold (a hand-edited file is untrusted, D31).
    const std::vector<dec::Kind> kinds = dec::allKinds();
    for (size_t k = 0; k < kinds.size(); ++k) {
        const std::vector<DecoderControl> cs = decoderControls(kinds[k]);
        for (size_t i = 0; i < cs.size(); ++i) {
            const DecoderControl& c = cs[i];
            const std::string key = "dec_" + c.key;
            if (!store.has(key)) continue;
            if (c.type == DecoderControl::Text) {
                const std::string t = cleanLead(store.get(key));
                if (!t.empty()) decValues.texts[c.key] = t;
            } else if (c.type == DecoderControl::Choice) {
                const double v = store.getNumber(key, 0);
                for (size_t j = 1; j < c.values.size(); ++j)
                    if (c.values[j] == v) decValues.numbers[c.key] = v;
            } else if (c.type == DecoderControl::Number) {
                const double v = store.getNumber(key, 0);
                if (std::isfinite(v) && v >= c.min && v <= c.max && !(v == 0)) decValues.numbers[c.key] = v;
            }
        }
    }
}

// ------------------------------------------------------ frequency manager --
// The Settings panel's Frequency Manager (D36): one list at a time.

void Ui::Impl::fillFmBox() {
    const int keep = fmBox.selected;
    fmRows = store.memoriesIn(fmList);
    fmBox.items.clear();
    for (size_t i = 0; i < fmRows.size(); ++i) {
        const Memory& m = store.memories[fmRows[i]];
        ListBox::Item it = {printable(m.name, false, 40), formatShort(m.hz) + " " + dsp::modeName(m.mode), false, rgb(0, 0, 0)};
        fmBox.items.push_back(it);
    }
    if (fmRows.empty()) {
        ListBox::Item none = {"(Add here saves the frequency you are on)", std::string(), true, app.theme().dim};
        fmBox.items.push_back(none);
    }
    fmBox.selected = keep >= 0 && keep < static_cast<int>(fmRows.size()) ? keep : (fmRows.empty() ? -1 : 0);
    if (listTabs.selected == 1) fillList();
}

int Ui::Impl::fmSelected() const {
    if (fmBox.selected < 0 || fmBox.selected >= static_cast<int>(fmRows.size())) return -1;
    const size_t i = fmRows[static_cast<size_t>(fmBox.selected)];
    return i < store.memories.size() ? static_cast<int>(i) : -1;
}

void Ui::Impl::fmAdd() {
    const RadioSettings s = radio.settings();
    std::string name = snap.rds.ps;
    while (!name.empty() && name[name.size() - 1] == ' ') name.erase(name.size() - 1);
    if (name.empty()) name = formatShort(s.frequency) + " " + dsp::modeName(s.mode);
    ask("Add bookmark", "Name (list " + printable(fmList, false, 40) + "):", name, [this, s](const std::string& text) {
        Memory m = {text.empty() ? formatShort(s.frequency) : text, s.frequency, s.mode, s.bandwidth, fmList};
        store.addMemory(m);
        fillFmBox();
        say("bookmark saved in " + printable(fmList, false, 40));
    });
}

void Ui::Impl::fmEdit() {
    const int i = fmSelected();
    if (i < 0) {
        say("choose a bookmark in the list first");
        return;
    }
    const Memory old = store.memories[static_cast<size_t>(i)];
    ask("Edit bookmark", "Name:", old.name, [this, old](const std::string& name) {
        ask("Edit bookmark", "Frequency:", formatShort(old.hz), [this, old, name](const std::string& f) {
            double hz = 0;
            if (!parseFrequency(f, hz) || !(hz >= kMinDialHz && hz <= radio.maxFrequency())) {
                say("not a frequency: " + printable(f, false, 40));
                return;
            }
            const std::string n = cleanLead(name.empty() ? old.name : name);
            for (size_t k = 0; k < store.memories.size(); ++k) {
                Memory& m = store.memories[k];
                if (m.list == old.list && m.name == n && n != old.name) {
                    say("there is already a bookmark called " + printable(n, false, 40));
                    return;
                }
            }
            for (size_t k = 0; k < store.memories.size(); ++k) {
                Memory& m = store.memories[k];
                if (m.list == old.list && m.name == old.name) {
                    m.name = n;
                    m.hz = hz;
                    break;
                }
            }
            fillFmBox();
        });
    });
}

void Ui::Impl::fmRemove() {
    const int i = fmSelected();
    if (i < 0) {
        say("choose a bookmark in the list first");
        return;
    }
    const Memory m = store.memories[static_cast<size_t>(i)];
    app.confirm("Remove bookmark", "Remove " + printable(m.name, false, 60) + " (" + formatShort(m.hz) + ") from " + printable(m.list, false, 40) + "?",
                [this, m]() {
                    for (size_t k = 0; k < store.memories.size(); ++k)
                        if (store.memories[k].list == m.list && store.memories[k].name == m.name) {
                            store.memories.erase(store.memories.begin() + static_cast<std::ptrdiff_t>(k));
                            break;
                        }
                    fillFmBox();
                },
                "Remove", "Cancel");
}

void Ui::Impl::fmApply() {
    const int i = fmSelected();
    if (i < 0) return;
    const Memory& m = store.memories[static_cast<size_t>(i)];
    stopScan();
    radio.setMode(m.mode);
    if (m.bandwidth > 0) radio.setBandwidth(m.bandwidth);
    tune(m.hz, false);
    syncControls();
}

void Ui::Impl::fmImport() {
    ask("Import bookmarks", "SDR++ JSON file (a list export, or SDR++'s own file):", sdrppBookmarksPath(),
        [this](const std::string& typed) {
            std::string text, error;
            const std::string path = userPath(typed);
            if (!Store::readFile(path, text, error)) {
                showMessage("Import", printable(error, false, 300));
                return;
            }
            ImportResult r;
            if (!importBookmarks(text, fmList, store, r, error)) {
                showMessage("Import", printable(path, false, 200) + ": " + printable(error, false, 200));
                return;
            }
            buildSettings();  // (new lists)
            say("imported " + std::to_string(r.added) + " bookmarks in " + std::to_string(r.lists) + " list(s)" +
                (r.skipped ? ", " + std::to_string(r.skipped) + " skipped" : std::string()));
        });
}

void Ui::Impl::fmExport() {
    ask("Export bookmarks", "New file for the list " + printable(fmList, false, 40) + ":",
        "~/tuiradio-" + fileNamePart(fmList) + ".json", [this](const std::string& typed) {
            const std::string path = userPath(typed);
            std::FILE* f = createNewFile(path);
            if (!f) {
                showMessage("Export", "cannot create " + printable(path, false, 200) + ": " + std::strerror(errno) +
                                          " (an existing file is never overwritten)");
                return;
            }
            const std::string text = exportBookmarks(store, fmList);
            const bool ok = std::fwrite(text.data(), 1, text.size(), f) == text.size();
            if (std::fclose(f) != 0 || !ok) {
                showMessage("Export", "could not write all of " + printable(path, false, 200));
                return;
            }
            say("exported " + std::to_string(store.memoriesIn(fmList).size()) + " bookmarks to " + printable(path, false, 120));
        });
}

void Ui::Impl::fmNewList() {
    ask("New list", "Name:", std::string(), [this](const std::string& text) {
        const std::string n = cleanLead(text);
        if (n.empty() || store.findList(n) || store.lists.size() >= kMaxLists) {
            say(n.empty() ? std::string("a list needs a name") : store.findList(n) ? "that list exists already" : "too many lists");
            return;
        }
        store.ensureList(n);
        fmList = n;
        buildSettings();
    });
}

void Ui::Impl::fmRenameList() {
    const std::string from = fmList;
    ask("Rename list", "New name for " + printable(from, false, 40) + ":", from, [this, from](const std::string& text) {
        if (!store.renameList(from, text)) {
            say("that name is empty or taken");
            return;
        }
        fmList = cleanLead(text);
        buildSettings();
    });
}

// ------------------------------------------------------------ ICOM radios --

namespace {
const int kIcomRates[] = {8000, 16000, 24000, 48000};
const int kIcomBauds[] = {4800, 9600, 19200, 38400, 57600, 115200};
}  // namespace

// The fields from profile `index` (past the end: a new, empty one).
void Ui::Impl::icomToForm(int index) {
    const std::vector<icom::Profile>& all = icomProfiles.all();
    if (index >= 0 && index < static_cast<int>(all.size())) {
        icomForm = all[static_cast<size_t>(index)];
        icomEditing = icomForm.name;
    } else {
        icomForm = icom::Profile();
        icomEditing.clear();
    }
    icomLink = icomForm.network ? 0 : 1;
    icomRateIdx = 3;
    for (int i = 0; i < 4; ++i)
        if (kIcomRates[i] == icomForm.rate) icomRateIdx = i;
    icomBaudIdx = 5;
    for (int i = 0; i < 6; ++i)
        if (kIcomBauds[i] == icomForm.baud) icomBaudIdx = i;
    icomCivText = icomForm.civ ? fmt("%02X", icomForm.civ) : std::string();
    icomFresh = true;
}

// The choices (indices into the last build's lists) back into icomForm.
void Ui::Impl::icomCollect() {
    if (icomFresh) return;  // (the indices still belong to the profile shown before)
    icomForm.network = icomLink == 0;
    if (!icomBuiltUsb) {
        icomForm.rate = kIcomRates[std::max(0, std::min(3, icomRateIdx))];
    } else {  // (the USB fields were on screen)
        icomForm.baud = kIcomBauds[std::max(0, std::min(5, icomBaudIdx))];
        if (icomSerialIdx >= 0 && icomSerialIdx < static_cast<int>(icomSerials.size()))
            icomForm.serial = icomSerials[static_cast<size_t>(icomSerialIdx)].path;
        if (icomAudioIdx == 0) icomForm.audio.clear();
        else if (icomAudioIdx - 1 < static_cast<int>(icomAudios.size())) icomForm.audio = icomAudios[static_cast<size_t>(icomAudioIdx - 1)].id;
    }
    const std::vector<icom::Model>& models = icom::models();
    if (icomModelIdx == 0) icomForm.model.clear();
    else if (icomModelIdx - 1 < static_cast<int>(models.size())) icomForm.model = models[static_cast<size_t>(icomModelIdx - 1)].name;
}

bool Ui::Impl::icomFromForm(icom::Profile& p) {
    icomCollect();
    p = icomForm;
    std::string civ = icomCivText;
    while (!civ.empty() && civ[0] == ' ') civ.erase(0, 1);
    while (!civ.empty() && civ[civ.size() - 1] == ' ') civ.erase(civ.size() - 1);
    if (civ.size() > 2 && (civ[0] == '0') && (civ[1] == 'x' || civ[1] == 'X')) civ = civ.substr(2);
    p.civ = 0;
    if (!civ.empty() && civ != "auto" && civ != "AUTO" && civ != "Auto") {
        char* end = 0;
        const unsigned long v = std::strtoul(civ.c_str(), &end, 16);
        if (*end || v == 0 || v > 0xDF) {
            showMessage("ICOM radios", "The CI-V address is two hex digits (the radio's CI-V Address, e.g. 94 or A4), or AUTO (empty) to find it by asking the radio.");
            return false;
        }
        p.civ = static_cast<unsigned char>(v);
    }
    const std::string problem = p.problem();
    if (!problem.empty()) {
        showMessage("ICOM radios", "Not saved: " + problem + ".");
        return false;
    }
    return true;
}

void Ui::Impl::buildIcomSection() {
    if (!icomLoaded) {
        icomReload();
        // The radio in use, else the first (none: a new one).
        int pick = 0;
        const std::string id = radio.sourceId();
        if (id.compare(0, 5, "icom:") == 0 && icomProfiles.find(id.substr(5)) >= 0) pick = icomProfiles.find(id.substr(5));
        icomSel = pick;
        icomToForm(pick);
    } else if (icomBuilt) {
        icomCollect();  // (a rebuild keeps what was chosen)
    }
    icomBuilt = true;
    icomFresh = false;
    icomBuiltUsb = icomLink != 0;
    const std::vector<icom::Profile>& all = icomProfiles.all();
    std::vector<std::string> names;
    for (size_t i = 0; i < all.size(); ++i) names.push_back(printable(all[i].name, false, 32) + (all[i].network ? "  (network)" : "  (USB)"));
    names.push_back("New radio...");
    icomSel = std::max(0, std::min(static_cast<int>(names.size()) - 1, icomSel));
    const char* links[] = {"Network (LAN / Wi-Fi)", "USB cable"};
    std::vector<std::string> models(1, "AUTO (the radio says which)");
    const std::vector<icom::Model>& known = icom::models();
    icomModelIdx = 0;
    for (size_t i = 0; i < known.size(); ++i) {
        models.push_back(known[i].name);
        if (icomForm.model == known[i].name) icomModelIdx = static_cast<int>(i) + 1;
    }
    settings.section("ICOM radios", false)
        .choice("Radio profile", names, &icomSel)
        .text("Profile name", &icomForm.name, "IC-705 shack")
        .choice("Connection", std::vector<std::string>(links, links + 2), &icomLink)
        .choice("Model", models, &icomModelIdx);
    if (icomLink == 0) {
        std::vector<std::string> rates;
        for (int i = 0; i < 4; ++i) rates.push_back(fmt("%d kHz", kIcomRates[i] / 1000));
        settings.text("Radio address", &icomForm.host, "192.168.1.50")
            .number("Control port", &icomForm.port, 1, 65535)
            .text("User", &icomForm.user, "the radio's Network User")
            .password("Password", &icomForm.password)
            .choice("Audio rate", rates, &icomRateIdx);
    } else {
        icomSerials = icom::serialPorts();
        icomSerialIdx = -1;
        for (size_t i = 0; i < icomSerials.size(); ++i)
            if (icomSerials[i].path == icomForm.serial) icomSerialIdx = static_cast<int>(i);
        if (icomSerialIdx < 0 && !icomForm.serial.empty()) {  // saved, but not plugged in now
            icom::SerialPortInfo saved;
            saved.path = icomForm.serial;
            saved.label = icomForm.serial + " (not found now)";
            icomSerials.push_back(saved);
            icomSerialIdx = static_cast<int>(icomSerials.size()) - 1;
        }
        std::vector<std::string> ports;
        for (size_t i = 0; i < icomSerials.size(); ++i) ports.push_back(printable(icomSerials[i].label, false, 60));
        if (ports.empty()) ports.push_back("(no serial port found: plug the radio in, then Refresh devices)");
        icomSerialIdx = std::max(0, icomSerialIdx);
        icomAudios = icom::audioInputs();
        std::vector<std::string> inputs(1, "Automatic (the radio's USB sound)");
        icomAudioIdx = 0;
        for (size_t i = 0; i < icomAudios.size(); ++i) {
            inputs.push_back(printable(icomAudios[i].name, false, 60));
            if (icomAudios[i].id == icomForm.audio) icomAudioIdx = static_cast<int>(i) + 1;
        }
        std::vector<std::string> bauds;
        for (int i = 0; i < 6; ++i) bauds.push_back(std::to_string(kIcomBauds[i]));
        settings.choice("Serial port", ports, &icomSerialIdx)
            .choice("Baud", bauds, &icomBaudIdx)
            .choice("Sound input", inputs, &icomAudioIdx);
    }
    settings.text("CI-V address", &icomCivText, "AUTO")
        .button("Connect to it", [this]() { icomSave(true); })
        .button("Save profile", [this]() { icomSave(false); })
        .button("Delete profile", [this]() { icomDelete(); })
        .note(icomLink == 0 ? "The radio's network remote (Menu > Set > Network): its Network User name and password. Kept on "
                              "this computer only, readable by you alone; sent to the radio in ICOM's weak encoding, so use it on a "
                              "network you trust."
                            : "CI-V and sound over the radio's USB cable. Match the radio's CI-V USB Baud Rate; RTS and DTR are "
                              "held low (TUIRadio never transmits).");
}

void Ui::Impl::icomSave(bool connect) {
    icom::Profile p;
    if (!icomFromForm(p)) return;
    icom::ProfileStore radios(icomProfilesPath());
    std::string err;
    const bool existing = !icomEditing.empty() && icomProfiles.find(icomEditing) >= 0;
    if (!(existing ? radios.update(icomEditing, p, err) : radios.add(p, err))) {
        showMessage("ICOM radios", "Not saved: " + printable(err) + ".");
        return;
    }
    icomReload();
    icomSel = icomProfiles.find(p.name);
    icomToForm(icomSel);
    if (connect) icomConnect(p.name);
    else say("ICOM profile saved: " + printable(p.name, false, 32));
    buildSettings();
}

void Ui::Impl::icomDelete() {
    if (icomEditing.empty() || icomProfiles.find(icomEditing) < 0) {
        say("nothing to delete: this radio is not saved");
        return;
    }
    icomAskDelete(icomEditing, false);
}

// Reads icom.ini again (the store is the file: another TUIRadio or an edit
// by hand may have changed it).
void Ui::Impl::icomReload() {
    std::string err;
    if (!icomProfiles.load(icomProfilesPath(), err)) say(printable(err));
    icomLoaded = true;
}

void Ui::Impl::icomConnect(const std::string& name) {
    icom::Profile p;
    std::string err;
    if (!icom::ProfileStore(icomProfilesPath()).get(name, p, err)) {
        showMessage("ICOM radios", printable(err) + ".");
        return;
    }
    useSource(makeIcomSource(p), "ICOM " + printable(p.name, false, 32));
}

// Asks, then removes it from icom.ini; back to the ICOM radios list if
// that is where it was asked from.
void Ui::Impl::icomAskDelete(const std::string& name, bool backToList) {
    app.confirm("Delete ICOM profile", "Delete the ICOM radio " + printable(name, false, 32) + " (its address, user name and password)?",
                [this, name, backToList]() {
                    std::string err;
                    if (!icom::ProfileStore(icomProfilesPath()).remove(name, err)) {
                        showMessage("ICOM radios", "Not deleted: " + printable(err) + ".");
                        return;
                    }
                    icomReload();
                    icomSel = 0;
                    icomToForm(0);
                    buildSettings();
                    say("ICOM profile deleted: " + printable(name, false, 32));
                    if (backToList) openIcomRadios();
                },
                "Delete", "Cancel");
}

// Device > ICOM radios...: the saved radios (Enter: Connect / Edit /
// Delete) and New radio...; the fields themselves are Settings > ICOM radios.
void Ui::Impl::openIcomRadios() {
    icomReload();
    const std::vector<icom::Profile>& all = icomProfiles.all();
    icomListed.clear();
    icomMenu.title = "ICOM radios";
    icomMenu.items.clear();
    const std::string current = radio.sourceId();
    int sel = static_cast<int>(all.size());  // (New radio, after the separator)
    for (size_t i = 0; i < all.size(); ++i) {
        const icom::Profile& p = all[i];
        const std::string where = p.network ? "network " + printable(p.host, false, 40) + ":" + std::to_string(p.port)
                                            : "USB " + printable(p.serial, false, 40);
        const bool on = current == "icom:" + p.name;
        icomMenu.addItem(printable(p.name, false, 32) + "  \xC2\xB7  " + where + (p.model.empty() ? std::string() : "  \xC2\xB7  " + printable(p.model, false, 32)),
                         on ? "connected" : std::string(), on);
        icomListed.push_back(p.name);
        if (i == 0 || on) sel = static_cast<int>(i);
    }
    if (all.empty()) {
        icomMenu.addItem("No radio yet: add one below");
        icomMenu.items.back().disabled = true;
    }
    icomMenu.addSeparator();
    icomMenu.addItem("New radio...", "network or USB");
    const int newItem = static_cast<int>(icomMenu.items.size()) - 1;
    if (all.empty()) sel = newItem;
    icomMenu.onPick = [this, newItem](int pick) {
        if (pick < 0) return;
        if (pick == newItem) {
            icomEdit(std::string());
        } else if (pick < static_cast<int>(icomListed.size())) {
            icomActions(icomListed[static_cast<size_t>(pick)]);
        }
    };
    icomMenu.place(0, 0, app.screen());
    icomMenu.bounds.width = std::max(icomMenu.bounds.width, std::min(64, app.screen().width - 4));
    icomMenu.bounds.x = std::max(0, (app.screen().width - icomMenu.bounds.width) / 2);
    icomMenu.bounds.y = std::max(1, app.screen().height / 5);
    icomMenu.selected = sel;
    app.openPopup(icomMenu, true);
}

// One saved radio: Connect, Edit, Delete (or back to the list).
void Ui::Impl::icomActions(const std::string& name) {
    const int i = icomProfiles.find(name);
    if (i < 0) return;
    const icom::Profile& p = icomProfiles.all()[static_cast<size_t>(i)];
    std::string text = p.network ? "Network: " + printable(p.host, false, 64) + ", port " + std::to_string(p.port) + ", user " +
                                       printable(p.user, false, 16) + fmt(", %d kHz audio", p.rate / 1000)
                                 : "USB: " + printable(p.serial, false, 64) + ", " + std::to_string(p.baud) + " baud";
    text += "\nModel: " + (p.model.empty() ? std::string("AUTO") : printable(p.model, false, 32));
    text += p.civ ? fmt("\nCI-V address: %02X", p.civ) : std::string("\nCI-V address: AUTO");
    if (radio.sourceId() == "icom:" + p.name) text += "\n\nConnected now.";
    icomAsk.title = "ICOM: " + printable(p.name, false, 32);
    icomAsk.message = text;
    icomAsk.buttons.clear();
    icomAsk.buttons.push_back("Connect");
    icomAsk.buttons.push_back("Edit");
    icomAsk.buttons.push_back("Delete");
    icomAsk.buttons.push_back("Back");
    icomAsk.selected = 0;
    const std::string keep = p.name;
    icomAsk.onClose = [this, keep](int b) {
        if (b == 0) icomConnect(keep);
        else if (b == 1) icomEdit(keep);
        else if (b == 2) icomAskDelete(keep, true);
        else if (b == 3) openIcomRadios();
    };
    icomAsk.place(app.screen(), std::min(64, app.screen().width - 2));
    app.openPopup(icomAsk, true);
}

// The radio's fields in Settings > ICOM radios ("" = a new radio), opened
// and focused (narrow windows: the Settings panel in the spectrum's place).
void Ui::Impl::icomEdit(const std::string& name) {
    icomReload();
    const int i = name.empty() ? -1 : icomProfiles.find(name);
    icomSel = i >= 0 ? i : static_cast<int>(icomProfiles.all().size());
    icomToForm(icomSel);
    sectionFolds["ICOM radios"] = true;
    if (app.screen().width < 90) settingsShown = true;  // (narrow: no side bar, the panel in the spectrum's place)
    buildSettings();
    settings.setSectionOpen("ICOM radios", true);
    app.focus(settings);
    settings.focusField("Profile name");
    say(name.empty() ? std::string("new ICOM radio: fill in its fields, then Connect to it or Save profile")
                     : "editing " + printable(name, false, 32) + ": Save profile or Connect to it when done");
}

void Ui::Impl::fmDeleteList() {
    const std::string name = fmList;
    if (store.lists.size() <= 1) {
        say("the last list stays (remove its bookmarks instead)");
        return;
    }
    const size_t n = store.memoriesIn(name).size();
    app.confirm("Delete list", "Delete the list " + printable(name, false, 40) + " and its " + std::to_string(n) + " bookmark(s)?",
                [this, name]() {
                    store.removeList(name);
                    fmList = store.lists[0].name;
                    buildSettings();
                },
                "Delete", "Cancel");
}

// ------------------------------------------------------------- VARA panel --

// The VARA decoder's snapshot drawn: the timeline (the last two minutes),
// the selected frame (its constellation, or for a tone-shift frame its tone
// per symbol), and the last look's spectrogram, or while the seeds are being
// learned how the 65,536 candidates scored.
// The built-in world map (Natural Earth 1:50m) on the ADS-B map, once.
const std::vector<MapView::Line>& Ui::Impl::world() {
    if (worldLoaded) return worldLines;
    worldLoaded = true;
    std::vector<MapLine> lines;
    if (!loadWorldMap(lines, worldError)) {
        say("no world map (" + worldError + ")");
        return worldLines;
    }
    worldLines.resize(lines.size());
    for (size_t i = 0; i < lines.size(); ++i) {
        MapView::Line& out = worldLines[i];
        out.style = lines[i].style == MapLine::Border  ? MapView::LineStyle::Border
                    : lines[i].style == MapLine::Water ? MapView::LineStyle::Water
                                                       : MapView::LineStyle::Coast;
        out.points.reserve(lines[i].lat.size());
        for (size_t k = 0; k < lines[i].lat.size(); ++k) out.points.push_back(MapView::Point(lines[i].lat[k], lines[i].lon[k]));
    }
    return worldLines;
}

// A world map's form, flat or the globe, kept under `key`.
void Ui::Impl::setupWorld(WorldView& w, const char* key) {
    w.setGlobe(store.get(key, "0") == "1");
    w.onForm = [this, key](bool globe) {
        store.set(key, globe ? "1" : "0");
        ft8MapAt = -1e9;  // (its lines are cut at the date line for the flat map only)
        app.relayout();
    };
}

// The world map on the screen now; 0: none.
WorldView* Ui::Impl::worldShown() {
    if (obsShown || emgShown) return 0;
    if (adsbScreen()) return &adsbWorld;
    if (gnssScreen()) return &gnssPanel.world;
    if (ft8MapOn() && (ftxMapFull || app.screen().width >= kFtxMapColumns)) return &ft8World;
    return 0;
}

void Ui::Impl::loadAdsbMap() {
    if (adsbMapLoaded) return;
    adsbMapLoaded = true;
    adsbMap.setLines(world());
}

namespace {
// The great circle from (lat1, lon1) to (lat2, lon2) as `n` + 1 points, cut
// where it crosses the 180th meridian (the part on the station's side kept),
// so the line on a flat map does not run across the whole world.
std::vector<MapView::Point> greatCircle(double lat1, double lon1, double lat2, double lon2, int n, bool flat) {
    const double r = 3.14159265358979323846 / 180;
    const double a1 = lat1 * r, o1 = lon1 * r, a2 = lat2 * r, o2 = lon2 * r;
    const double x1 = std::cos(a1) * std::cos(o1), y1 = std::cos(a1) * std::sin(o1), z1 = std::sin(a1);
    const double x2 = std::cos(a2) * std::cos(o2), y2 = std::cos(a2) * std::sin(o2), z2 = std::sin(a2);
    const double d = std::acos(std::max(-1.0, std::min(1.0, x1 * x2 + y1 * y2 + z1 * z2)));
    std::vector<MapView::Point> pts;
    for (int i = 0; i <= n; ++i) {
        const double f = static_cast<double>(i) / n;
        double x, y, z;
        if (d < 1e-9) {
            x = x1, y = y1, z = z1;
        } else {
            const double A = std::sin((1 - f) * d) / std::sin(d), B = std::sin(f * d) / std::sin(d);
            x = A * x1 + B * x2, y = A * y1 + B * y2, z = A * z1 + B * z2;
        }
        const MapView::Point p(std::atan2(z, std::sqrt(x * x + y * y)) / r, std::atan2(y, x) / r);
        if (flat && !pts.empty() && std::fabs(p.lon - pts.back().lon) > 180) pts.clear();  // the wrap: start again after it
        pts.push_back(p);
    }
    return pts;
}
}  // namespace

// The FT8 / FT4 map: the stations heard in the last 30 minutes with a
// locator, coloured by signal (weak blue to strong red), the newest decode's
// line from the receiver drawn; remade once a second.
// A heard station's marker colour by its SNR (-24..+10 dB on Turbo).
static Rgb ft8SnrColor(double snr) {
    return colormap(Colormap::Turbo, 0.1 + 0.85 * std::max(0.0, std::min(1.0, (snr + 24) / 34.0)));
}

void Ui::Impl::updateFt8Map(const Theme& t, bool force) {
    const double pc = pcNow();
    if (!force && pc - ft8MapAt < 1) return;
    ft8MapAt = pc;
    if (ft8Map.lines().empty()) ft8Map.setLines(world());
    const std::string proto = snap.decoderKind == dec::Kind::Ft4 ? "FT4" : "FT8";
    const double now = pc - clock.offsetAt(pc);
    ft8Spots = radio.heardSpots(now, 1800, proto);
    double hl = 0, ho = 0;
    const bool home = radio.heardHome(hl, ho);
    if (home) ft8Map.setHome(hl, ho);
    else ft8Map.setHome(std::nan(""), std::nan(""));
    if (!ft8ViewSet) {  // the whole world first, around the receiver when it is known
        ft8World.show(home ? std::max(-50.0, std::min(50.0, hl)) : 25, home ? ho : 0, 18000);
        ft8ViewSet = true;
    }
    double newest = -1e300;
    for (size_t i = 0; i < ft8Spots.size(); ++i) newest = std::max(newest, ft8Spots[i].t);
    ft8Map.markers.clear();
    ft8Map.selected = -1;
    for (size_t i = 0; i < ft8Spots.size(); ++i) {
        const Radio::HeardSpot& s = ft8Spots[i];
        MapView::Marker m(s.lat, s.lon, s.call);
        m.detail = std::to_string(s.snr) + " dB " + s.band;
        m.useColor = true;
        const bool fresh = s.t >= newest - 1;  // heard in the latest slot
        m.color = ft8SnrColor(s.snr);
        if (!fresh) m.color = blend(m.color, t.background, 0.35);
        if (home && (fresh || s.call == ft8SelectedCall)) m.trail = greatCircle(hl, ho, s.lat, s.lon, 32, !ft8World.onGlobe());
        if (s.call == ft8SelectedCall) ft8Map.selected = static_cast<int>(i);
        ft8Map.markers.push_back(m);
    }
    // The key that switches it first, so a narrow title never cuts it.
    ft8Panel.title = proto + " map " + (ftxMapFull ? "[m - mini]" : "[m - full]") + " \xC2\xB7 " + std::to_string(ft8Spots.size()) +
                     (ft8Spots.size() == 1 ? " station" : " stations") + " \xC2\xB7 30 min" +
                     (home ? std::string() : std::string(" \xC2\xB7 locator unset"));
}

// The ADS-B screen from the decoder's table (copied twice a second): the
// aircraft on the map (arrow by track, colour by altitude, trail, red for
// an emergency), the table, the title.
// The TV screen: the newest picture due, the programme and the signal.
void Ui::Impl::updateTv(const Theme& t) {
    (void)t;
    std::shared_ptr<const dec::Decoder::VideoFrame> f = radio.videoFrame();
    if (f && f != tvShownFrame && f->width > 0 && f->height > 0 && f->rgb.size() >= static_cast<size_t>(f->width) * f->height * 3) {
        tvPicture.image = Image::fromRgb24(&f->rgb[0], f->width, f->height);
        tvMini.image = tvPicture.image;
        tvMini.mode = tvPicture.mode;
        tvShownFrame = f;
    }
    std::shared_ptr<const dec::TvInfo> info = radio.tvInfo();
    if (!decoderShown || decoderPage != PageServices) services = radio.decoderServices();  // (the badge's position, Space)
    const double hz = radio.settings().frequency;
    dec::TvChannel ch;
    std::string title = snap.decoderKind == dec::Kind::Dvbt2 ? "DVB-T2 TV" : snap.decoderKind == dec::Kind::Datv ? "DATV" : "TV";
    const double tvWithin = snap.decoderKind == dec::Kind::Dvbt2 ? 4e6 : 3e6;  // (in the channel: tuned by hand too)
    if (tvNear(hz, ch, tvWithin)) title += fmt(" %.0f", static_cast<double>(ch.number));
    title += " \xC2\xB7 " + formatShort(hz);
    if (info && !info->serviceName.empty())
        title += " \xC2\xB7 " + (info->lcn >= 0 ? fmt("%.0f ", static_cast<double>(info->lcn)) : std::string()) +
                 printable(info->serviceName, false, 60) + (info->encrypted ? " (encrypted)" : "");
    if (info && !info->network.empty()) title += " \xC2\xB7 " + printable(info->network, false, 60);
    tvPanel.title = title;
    // The channel badge (D54): its text, and 5 s more on a change or on
    // entering the big panel.
    {
        std::string number, name;
        if (info && info->serviceId) {
            int position = 0;
            for (size_t i = 0; i < services.size(); ++i)
                if (services[i].id == info->serviceId) position = static_cast<int>(i) + 1;
            number = tvBadgeNumber(info->lcn, position);
            name = info->serviceName.empty() ? "Service " + std::to_string(info->serviceId) : info->serviceName;
        }
        const std::string before = tvBadge.text();
        tvBadge.setChannel(number, name);
        // (the picture's place, from the last layout: the badge's shares are of it)
        const Rect area = tvPicture.bounds.width > 0 ? tvPicture.bounds : tvNoPicture.bounds;
        tvBadge.setArea(area.width, area.height);
        tvBadge.setColors(t.accent, t.text);
        const bool screen = tvScreen();
        if ((screen && !tvWasScreen) || tvBadge.text() != before) tvBadgeUntil = pcNow() + kTvBadgeSeconds;
        tvWasScreen = screen;
    }
    std::string now;
    if (!info || !snap.decoder.locked) {
        now = snap.decoder.info.empty() ? "Searching for " + tvStandard()
                                        : snap.decoder.info;
        if (tvPicture.image.empty() && !tvChannels()) {  // DATV
            now += "\nTune to the carrier's centre; the symbol rate and the standard are found (Settings > Decoder sets them).";
        } else if (tvPicture.image.empty()) {
            now += scanKind == ScanTv ? "\nScanning the TV channels (n stops)." : "\nn scans every channel; Left / Right change channel.";
            if (snap.decoder.info.compare(0, 3, "No ") == 0)
                now += "\nA UHF TV antenna is needed (an FM or VHF antenna hears little here).";
        }
    } else {
        now = printable(info->serviceName.empty() ? std::string("(no name yet)") : info->serviceName, false, 80);
        if (info->present.valid) {
            now += "\nNow  " + hhmmLocal(info->present.start) + "  " + printable(info->present.name, false, 80);
        }
        if (info->following.valid) now += "\nNext " + hhmmLocal(info->following.start) + "  " + printable(info->following.name, false, 80);
        if (info->clockValid) now += "\nStation clock " + hhmmLocal(info->stationTime + 60LL * info->localOffsetMinutes) + " local";
        if (!info->refusal.empty()) now += "\nCannot decode the " + printable(info->refusal, false, 80);
        if (info->encrypted) now += "\nEncrypted (CA): no picture or sound. Pick a free-to-air service (Services).";
    }
    tvNow.text = now;
    // No picture: why, in the picture's place (and the small panel's).
    std::string why;
    if (!info || !snap.decoder.locked) {
        why = snap.decoder.info.empty() ? std::string("Searching for the TV signal...") : printable(snap.decoder.info, false, 120);
    } else if (info->encrypted) {
        why = "This service is encrypted: no picture or sound.\nPick a free-to-air one (Services).";
    } else if (!info->videoRefusal.empty()) {
        why = "Picture: " + printable(info->videoFormat, false, 40) + "\nTUIRadio cannot show it (" +
              printable(info->videoRefusal, false, 80) + "): sound only.";
    } else if (info->videoFormat.empty() && !info->audioFormat.empty()) {
        why = "Sound only (no picture on this service).";
    } else {
        why = "Waiting for the first picture...";
    }
    tvNoPicture.text = why;
    tvMiniNote.text = why;
    {
        std::string mini = snap.decoderKind == dec::Kind::Isdbt ? "TV" : tvStandard();
        if (tvNear(hz, ch, tvWithin)) mini += fmt(" %.0f", static_cast<double>(ch.number));
        if (info && !info->serviceName.empty()) mini += " \xC2\xB7 " + printable(info->serviceName, false, 40);
        tvMiniPanel.title = mini + " \xC2\xB7 p: big";
    }
    std::vector<std::vector<std::string> > rows;
    if (info) {
        const dtv::isdbt::RxStatus& r = info->rx;
        for (size_t i = 0; i < info->signal.size(); ++i)
            rows.push_back({printable(info->signal[i].first, false, 20), printable(info->signal[i].second, false, 60)});
        if (r.mode) rows.push_back({"Mode", fmt("%.0f, guard 1/", static_cast<double>(r.mode)) + fmt("%.0f", static_cast<double>(r.guard))});
        if (r.tmccLocked) {
            const dtv::isdbt::Layer& a = r.tmcc.layer[0];
            rows.push_back({"Layer A", std::string(dtv::isdbt::modulationName(a.mod)) + " " + dtv::codeRateName(a.rate) +
                                           fmt(", I=%.0f", static_cast<double>(dtv::isdbt::interleaveLength(r.mode, a.interleave)))});
        }
        if (r.stage == dtv::isdbt::RxStatus::Tracking) {
            rows.push_back({"MER", fmt("%.1f dB", r.merDb)});
            rows.push_back({"Offset", fmt("%+.1f kHz", r.frequencyHz / 1000)});
            rows.push_back({"BER", fmt("%.2e before Viterbi", r.berBeforeViterbi)});
        }
        if (r.tsLocked || r.packetsOk) {
            rows.push_back({"Packets", fmt("%.0f ok, ", static_cast<double>(r.packetsOk)) + fmt("%.0f bad", static_cast<double>(r.packetsBad))});
            rows.push_back({"RS fixed", fmt("%.0f bytes", static_cast<double>(r.rsBytesCorrected))});
        }
        if (!info->videoFormat.empty())
            rows.push_back({"Picture", info->videoFormat + fmt(", %.0f", static_cast<double>(info->pictures))});
        if (info->concealedMbs) rows.push_back({"Concealed", fmt("%.0f blocks", static_cast<double>(info->concealedMbs))});
        if (!info->audioFormat.empty())
            rows.push_back({"Sound", info->audioFormat + (info->audioErrors ? fmt(", %.0f errors", static_cast<double>(info->audioErrors)) : std::string())});
        tvIq.points.clear();
        for (size_t i = 0; i < info->constellation.size() && i < 2000; ++i) {
            Scatter::Point pt = {info->constellation[i].real(), info->constellation[i].imag()};
            tvIq.points.push_back(pt);
        }
    }
    if (rows.empty()) rows.push_back({"", "searching"});
    tvSignal.rows = rows;
}

// GNSS (D63): the dial on L1, the bias-tee left as it is (on only when
// asked; its state from before GNSS put back at the stop), what was learnt
// last time (gnss.ini) handed to the decoder, and the screen's callbacks.
void Ui::Impl::startGnss(DecoderPlan& plan) {
    gnssFull = store.get("gnss_screen", "1") == "1";
    if (std::fabs(radio.settings().frequency - gnss::kL1Hz) >= 1) tune(gnss::kL1Hz, false);
    if (gnssBiasBefore < 0) gnssBiasBefore = radio.settings().biasTee ? 1 : 0;
    if (!radio.settings().biasTee) say("GNSS: antenna power off; an active GPS antenna needs it (the Bias-tee toggle, or --bias-tee)");
    syncControls();
    std::string ephNote;
    plan.setup = gnssSetup(radio.sourceId(), gnssOrbitFile(), gnssLocator(), plan.setup, ephNote);
    if (!ephNote.empty()) say("GNSS: " + ephNote);
    Options run = options;
    run.gnssNmea = gnssNmeaTarget();
    run.gnssSetLocator = gnssSetsLocator();
    const std::string note = gnssLink.start(run, radio);
    gnssAppliedNmea = run.gnssNmea;
    gnssAppliedEph = gnssOrbitFile();
    if (!note.empty()) say("GNSS: " + note);
    gnssPanel.onSelect = [this](int prn) {
        radio.decoderCommand([prn](dec::Decoder& d) {
            if (dec::GnssDecoder* g = dynamic_cast<dec::GnssDecoder*>(&d)) g->select(prn);
        });
    };
    gnssPanel.onUsePosition = [this]() { app.actions().trigger("gnss.position"); };
    gnssPanel.onDeepSearch = [this](bool on) {
        radio.decoderCommand([on](dec::Decoder& d) {
            if (dec::GnssDecoder* g = dynamic_cast<dec::GnssDecoder*>(&d)) g->setDeepSearch(on);
        });
    };
    gnssPanel.onBiasTee = [this](bool on) {
        if (!on) {
            radio.setBiasTee(false);
            syncControls();
            return;
        }
        gnssPanel.biasTee.checked = false;  // (stays off unless confirmed, D71)
        askBiasTee();
    };
    if (gnssPanel.world.map.lines().empty()) gnssPanel.setMapLines(world());
}

// R6q.20: a value given on the command line is the run's until its field is
// edited (applySetting clears it then); stored text is untrusted (D31) and
// checked where it is used (NmeaOut::open, readOrbitFile).
std::string Ui::Impl::gnssNmeaTarget() const {
    if (!options.gnssNmea.empty()) return options.gnssNmea;
    std::map<std::string, std::string>::const_iterator t = decValues.texts.find("gnss_nmea");
    return t == decValues.texts.end() ? std::string() : t->second;
}

std::string Ui::Impl::gnssOrbitFile() const {
    if (!options.gnssEphemeris.empty()) return options.gnssEphemeris;
    std::map<std::string, std::string>::const_iterator t = decValues.texts.find("gnss_eph");
    return t == decValues.texts.end() ? std::string() : t->second;
}

bool Ui::Impl::gnssSetsLocator() const {
    std::map<std::string, double>::const_iterator n = decValues.numbers.find("gnss_setloc");
    if (n == decValues.numbers.end()) return options.gnssSetLocator;  // (Auto: the command line's flag)
    return n->second == kChoiceOn;
}

std::string Ui::Impl::gnssLocator() const { return options.locator.empty() ? store.get("locator") : options.locator; }

void Ui::Impl::applyGnssOption(const std::string& key) {
    if (!(snap.decoderOn && snap.decoderKind == dec::Kind::Gnss)) return;  // (used at the next start)
    if (key == "gnss_nmea") {
        gnssAppliedNmea = gnssNmeaTarget();
        say("GNSS: " + gnssLink.setNmea(gnssAppliedNmea));
    } else if (key == "gnss_setloc") {
        gnssLink.setLocatorFromFix(gnssSetsLocator());
    } else if (key == "gnss_eph") {
        const std::string path = gnssOrbitFile();
        gnssAppliedEph = path;
        if (path.empty()) {
            say("GNSS: no orbit file (the orbits loaded stay until GNSS starts again)");
            return;
        }
        std::vector<gnss::Ephemeris> near;
        std::string note;
        const bool ok = readOrbitFile(path, near, note);
        say("GNSS: " + printable(note, false, kGnssNoteMax));
        if (ok && !near.empty())
            radio.decoderCommand([near](dec::Decoder& d) {
                if (dec::GnssDecoder* g = dynamic_cast<dec::GnssDecoder*>(&d)) g->addOrbits(near);
            });
    }
}

// Text fields report every keystroke: typing only saves (a partial port or
// path is never opened); the button applies what changed.
void Ui::Impl::applyGnssTexts(bool tell) {
    const bool nmea = gnssNmeaTarget() != gnssAppliedNmea, eph = gnssOrbitFile() != gnssAppliedEph;
    if (nmea) applyGnssOption("gnss_nmea");
    if (eph) applyGnssOption("gnss_eph");
    if (!nmea && !eph && tell) say("GNSS: the NMEA output and orbit file are as they were");
}

// D63 / R6q.20: on only after a confirmation that says what it does; off at once.
void Ui::Impl::askGnssBias() {
    const bool on = radio.settings().biasTee;
    if (setGnssBias == on) return;
    if (!setGnssBias) {
        radio.setBiasTee(false);
        say("GNSS: antenna power off");
        syncControls();
        return;
    }
    setGnssBias = false;  // (stays off unless confirmed)
    askBiasTee();
}

// D71: the Settings field, the GNSS header and the Source's Bias T all come here.
void Ui::Impl::askBiasTee() {
    const bool gnss = gnssBiasBefore >= 0;
    const std::string warning = std::string(kBiasTeeWarning) + (gnss ? kGnssBiasPutBack : "");
    app.confirm("Antenna power", warning + " Turn it on?", [this, gnss]() {
        if (gnss && gnssBiasBefore < 0) {  // (GNSS stopped while asking: its power is not left on, D63)
            say("GNSS stopped: antenna power left off");
            syncControls();
            return;
        }
        const std::string who = gnss ? "GNSS: " : "";
        if (!radio.setBiasTee(true)) say(who + "this receiver has no bias-tee: an active antenna needs its own power");
        else say(who + "antenna power on");
        syncControls();
    }, "Power on", "Keep off");
}

void Ui::Impl::stopGnss() {
    gnssLink.stop(radio);
    if (gnssBiasBefore >= 0 && radio.settings().biasTee != (gnssBiasBefore == 1)) radio.setBiasTee(gnssBiasBefore == 1);
    gnssBiasBefore = -1;
    syncControls();
}

void Ui::Impl::updateGnss(const Theme& t) {
    std::string grid;
    gnssLink.update(radio, grid);
    if (!grid.empty()) {
        store.set("locator", grid);
        radio.setLocator(grid);
        say("your locator is now " + grid + " (the first GNSS fix)");
    }
    gnssPanel.biasTee.checked = radio.settings().biasTee;
    std::shared_ptr<const gnss::View> v = radio.gnssView();
    gnssPanel.world.update(pcNow(), t);
    gnssPanel.update(v ? *v : gnss::View(), t);  // (no view yet: an empty one, not the last run's)
}

void Ui::Impl::updateAdsb(const Theme& t) {
    std::shared_ptr<const std::vector<dec::AdsbAircraft> > v = radio.adsbAircraft();
    double hl = 0, ho = 0;
    const bool home = radio.adsbHome(hl, ho);
    if (home) adsbMap.setHome(hl, ho);
    else adsbMap.setHome(std::nan(""), std::nan(""));
    size_t placed = 0;
    if (v)
        for (size_t i = 0; i < v->size(); ++i) placed += dec::adsbHas((*v)[i].lat) ? 1 : 0;
    adsbWorld.update(pcNow(), t);
    if (!adsbViewSet) {  // the first view: the receiver, else the first aircraft placed, else the world
        if (home) {
            adsbWorld.show(hl, ho, 400);
            adsbViewSet = true;
        } else if (placed) {
            for (size_t i = 0; i < v->size(); ++i)
                if (dec::adsbHas((*v)[i].lat)) {
                    adsbWorld.show((*v)[i].lat, (*v)[i].lon, 400);
                    break;
                }
            adsbViewSet = true;
        } else if (!adsbWorldSet) {  // (once: the user may look around meanwhile)
            adsbWorld.show(30, 0, 20000);
            adsbWorldSet = true;
        }
    }
    adsbPanel.title = std::string("ADS-B 1090 MHz \xC2\xB7 ") + (v ? std::to_string(v->size()) : std::string("0")) + " aircraft \xC2\xB7 " +
                      std::to_string(placed) + " on the map \xC2\xB7 " + snap.decoder.info.substr(snap.decoder.info.rfind(", ") == std::string::npos ? 0 : snap.decoder.info.rfind(", ") + 2) +
                      (home ? " \xC2\xB7 receiver " + fmt("%.3f", hl) + " " + fmt("%.3f", ho) : std::string(" \xC2\xB7 receiver unknown (Settings)")) +
                      "  [p: radio view]";
    if (!v || v == adsbShownTable) return;
    adsbShownTable = v;
    const double now = pcNow();
    adsbMap.markers.clear();
    adsbMarkerIcao.clear();
    adsbMap.selected = -1;
    std::vector<std::vector<std::string> > rows;
    int selectedRow = -1;
    // Who is in an emergency first: never below the table's last visible row.
    std::vector<size_t> order;
    for (size_t i = 0; i < v->size(); ++i)
        if ((*v)[i].emergency > 0) order.push_back(i);
    for (size_t i = 0; i < v->size(); ++i)
        if (!((*v)[i].emergency > 0)) order.push_back(i);
    for (size_t i = 0; i < order.size(); ++i) {
        const dec::AdsbAircraft& a = (*v)[order[i]];
        const std::string name = printable(a.name(), false, 16);
        std::string alt = a.onGround ? "ground" : dec::adsbHas(a.altitudeFt) ? fmt("%.0f", a.altitudeFt) : std::string();
        std::vector<std::string> row;
        row.push_back(a.callsign.empty() ? std::string() : printable(a.callsign, false, 8));
        row.push_back(dec::adsbIcaoText(a.icao));
        row.push_back(a.squawk >= 0 ? fmt("%04.0f", a.squawk) : std::string());
        row.push_back(alt);
        row.push_back(dec::adsbHas(a.groundSpeedKt) ? fmt("%.0f", a.groundSpeedKt) : dec::adsbHas(a.airspeedKt) ? fmt("%.0f", a.airspeedKt) : std::string());
        row.push_back(dec::adsbHas(a.direction()) ? fmt("%.0f", a.direction()) : std::string());
        row.push_back(dec::adsbHas(a.verticalRateFpm) ? fmt("%+.0f", a.verticalRateFpm) : std::string());
        row.push_back(dec::adsbHas(a.distanceKm) ? fmt("%.0f", a.distanceKm) : std::string());
        row.push_back(fmt("%.0f", std::max(0.0, now - a.lastSeen)));
        row.push_back(fmt("%.0f", a.messages));
        if (a.icao == adsbSelected) selectedRow = static_cast<int>(rows.size());
        rows.push_back(row);
        if (!dec::adsbHas(a.lat) || !dec::adsbHas(a.lon)) continue;
        MapView::Marker m(a.lat, a.lon, name);
        m.heading = a.direction();
        m.detail = a.onGround ? std::string("ground")
                   : dec::adsbHas(a.altitudeFt) ? (a.altitudeFt >= 18000 ? fmt("FL%03.0f", a.altitudeFt / 100) : fmt("%.0f ft", a.altitudeFt))
                                                : std::string();
        if (dec::adsbHas(a.groundSpeedKt)) m.detail += fmt(" %.0f kt", a.groundSpeedKt);
        // colour by altitude: ground dim, then low (blue) to high (red) up to 45 000 ft
        m.useColor = true;
        m.color = a.onGround ? t.dim : dec::adsbHas(a.altitudeFt) ? colormap(Colormap::Turbo, 0.15 + 0.85 * std::max(0.0, std::min(1.0, a.altitudeFt / 45000))) : t.accent;
        m.highlight = a.emergency > 0;
        for (size_t k = 0; k < a.trail.size(); ++k) m.trail.push_back(MapView::Point(a.trail[k].lat, a.trail[k].lon));
        if (a.icao == adsbSelected) adsbMap.selected = static_cast<int>(adsbMap.markers.size());
        adsbMap.markers.push_back(m);
        adsbMarkerIcao.push_back(a.icao);
    }
    adsbTable.rows = rows;
    adsbTable.selected = selectedRow;
    updateAdsbDashboard(*v, now);
}

// One aircraft picked (the table, the map, coming up): marked everywhere,
// its card shown; centre: the map moves to it.
void Ui::Impl::selectAdsb(std::uint32_t icao, bool centre) {
    adsbSelected = icao;
    for (size_t i = 0; i < adsbMarkerIcao.size() && i < adsbMap.markers.size(); ++i)
        if (adsbMarkerIcao[i] == icao) {
            adsbMap.selected = static_cast<int>(i);
            if (centre) adsbWorld.centre(adsbMap.markers[i].lat, adsbMap.markers[i].lon);
        }
    const std::string text = dec::adsbIcaoText(icao);
    for (size_t r = 0; r < adsbTable.rows.size(); ++r)
        if (adsbTable.rows[r].size() > 1 && adsbTable.rows[r][1] == text) adsbTable.selected = static_cast<int>(r);
    adsbShownTable.reset();  // (the card follows at the next update)
}

namespace {
// 12345 -> "12,345".
std::string thousands(double v) {
    const long long n = static_cast<long long>(std::floor(std::fabs(v) + 0.5));
    std::string d = std::to_string(n), o;
    for (size_t i = 0; i < d.size(); ++i) {
        if (i && (d.size() - i) % 3 == 0) o += ',';
        o += d[i];
    }
    return (v < 0 && n ? "-" : "") + o;
}
// 0-360 degrees -> "N", "NE" ...
const char* compass(double deg) {
    static const char* const k[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    const int i = static_cast<int>(std::floor(std::fmod(deg + 360 + 22.5, 360) / 45)) % 8;
    return k[i];
}
}  // namespace

void Ui::Impl::updateAdsbDashboard(const std::vector<dec::AdsbAircraft>& v, double now) {
    // ---- the airspace in numbers
    int placed = 0, air = 0, ground = 0, climb = 0, descend = 0, level = 0, military = 0, emergency = 0, heli = 0;
    const dec::AdsbAircraft* nearest = 0;
    const dec::AdsbAircraft* picked = 0;
    for (size_t i = 0; i < v.size(); ++i) {
        const dec::AdsbAircraft& a = v[i];
        if (dec::adsbHas(a.lat)) ++placed;
        const dec::AdsbPhase ph = dec::adsbPhase(a);
        if (ph == dec::AdsbPhase::Ground) ++ground;
        else if (ph != dec::AdsbPhase::Unknown) ++air;
        climb += ph == dec::AdsbPhase::Climbing;
        descend += ph == dec::AdsbPhase::Descending;
        level += ph == dec::AdsbPhase::Level;
        military += dec::adsbMilitary(a.icao, a.callsign);
        emergency += dec::adsbEmergency(a);
        heli += dec::adsbHelicopter(a);
        if (a.icao == adsbSelected) picked = &a;
        if (dec::adsbHas(a.distanceKm) && (!nearest || a.distanceKm < nearest->distanceKm)) nearest = &a;
    }
    adsbCounts.clear();
    adsbCounts.add("Aircraft", std::to_string(v.size()))
        .add("  on the map", std::to_string(placed))
        .add("  airborne", std::to_string(air))
        .add("  on the ground", std::to_string(ground))
        .add("Climbing", std::to_string(climb))
        .add("Descending", std::to_string(descend))
        .add("Level", std::to_string(level))
        .add("Military", std::to_string(military), military ? Tone::Warn : Tone::Normal)
        .add("Emergency", std::to_string(emergency), emergency ? Tone::Bad : Tone::Normal)
        .add("Helicopters", std::to_string(heli))
        .add("Messages / s", fmt("%.0f", radio.adsbMessageRate()));

    // ---- one aircraft: the one picked, else the nearest, else the latest
    const dec::AdsbAircraft* a = picked ? picked : nearest ? nearest : v.empty() ? 0 : &v[0];
    adsbCardPanel.title = picked ? "selected" : nearest ? "nearest to you" : "latest heard";
    adsbCard.clear();
    if (!a) {
        adsbCallsign.setText("----");
        adsbCard.add("", "no aircraft yet");
    } else {
        adsbCallsign.setText(printable(a->name(), false, 8));
        const std::string desig = dec::adsbDesignator(a->callsign);
        const std::string airline = dec::adsbAirline(a->callsign);
        const bool mil = dec::adsbMilitary(a->icao, a->callsign);
        adsbCard.add("Operator", !airline.empty() ? airline + " (" + desig + ")" : mil ? std::string("military") : desig.empty() ? std::string("-") : desig,
                     mil ? Tone::Warn : Tone::Normal);
        const std::string country = dec::icaoCountry(a->icao);
        adsbCard.add("Registered", (country.empty() ? std::string("-") : country) + " \xC2\xB7 " + dec::adsbIcaoText(a->icao));
        const std::string cat = dec::adsbCategoryName(a->category);
        adsbCard.add("Category", cat.empty() ? std::string("-") : cat);
        if (a->squawk >= 0) {
            const std::string m = dec::adsbSquawkMeaning(static_cast<int>(a->squawk));
            adsbCard.add("Squawk", fmt("%04.0f", a->squawk) + (m.empty() ? std::string() : " " + m), dec::adsbEmergency(*a) ? Tone::Bad : Tone::Normal);
        }
        if (a->emergency > 0) adsbCard.add("EMERGENCY", dec::adsbEmergencyName(a->emergency), Tone::Bad);
        if (a->onGround) adsbCard.add("Altitude", "on the ground");
        else if (dec::adsbHas(a->altitudeFt))
            adsbCard.add("Altitude", thousands(a->altitudeFt) + " ft \xC2\xB7 " + thousands(a->altitudeFt * 0.3048) + " m");
        const double kt = dec::adsbHas(a->groundSpeedKt) ? a->groundSpeedKt : a->airspeedKt;
        if (dec::adsbHas(kt)) adsbCard.add("Speed", fmt("%.0f kt", kt) + " \xC2\xB7 " + fmt("%.0f km/h", kt * 1.852));
        if (dec::adsbHas(a->verticalRateFpm))
            adsbCard.add("Vertical", fmt("%+.0f ft/min", a->verticalRateFpm) + " \xC2\xB7 " + fmt("%+.1f m/s", a->verticalRateFpm * 0.00508));
        if (dec::adsbHas(a->direction())) adsbCard.add("Track", fmt("%.0f\xC2\xB0 ", a->direction()) + compass(a->direction()));
        const std::string phase = dec::adsbPhaseName(dec::adsbPhase(*a));
        if (!phase.empty()) adsbCard.add("Phase", phase);
        if (dec::adsbHas(a->distanceKm) && dec::adsbHas(a->bearingDeg))
            adsbCard.add("From you", fmt("%.1f km ", a->distanceKm) + compass(a->bearingDeg) + fmt(" (%.0f\xC2\xB0)", a->bearingDeg));
        double minutes = 0, closest = 0;
        if (dec::adsbClosestApproach(*a, minutes, closest))
            adsbCard.add("Passes", fmt("%.1f km away", closest) + fmt(" in %.0f min", std::max(0.0, minutes)), closest < 5 ? Tone::Good : Tone::Normal);
        adsbCard.add("Heard", fmt("%.0f dB \xC2\xB7 ", a->signalDb) + std::to_string(a->messages) + " msgs \xC2\xB7 " +
                                  fmt("%.0f s ago", std::max(0.0, now - a->lastSeen)));
    }

    // ---- coming up: what passes within 25 km of the receiver, soonest first
    struct Pass {
        double minutes, closest;
        const dec::AdsbAircraft* a;
        bool operator<(const Pass& o) const { return minutes < o.minutes; }
    };
    std::vector<Pass> passes;
    for (size_t i = 0; i < v.size(); ++i) {
        Pass p;
        p.a = &v[i];
        if (dec::adsbClosestApproach(v[i], p.minutes, p.closest) && p.closest < 25 && p.minutes < 60) passes.push_back(p);
    }
    std::sort(passes.begin(), passes.end());
    if (passes.size() > 30) passes.resize(30);
    adsbComing.rows.clear();
    adsbComingIcao.clear();
    adsbComing.selected = -1;
    for (size_t i = 0; i < passes.size(); ++i) {
        const dec::AdsbAircraft& c = *passes[i].a;
        std::vector<std::string> row;
        row.push_back(printable(c.name(), false, 8));
        row.push_back(dec::adsbHas(c.altitudeFt) ? thousands(c.altitudeFt) : std::string());
        row.push_back(fmt("%.0f", c.distanceKm));
        row.push_back(fmt("%.1f", passes[i].closest));
        row.push_back(passes[i].minutes < 1 ? std::string("now") : fmt("%.0f", passes[i].minutes));
        if (c.icao == adsbSelected) adsbComing.selected = static_cast<int>(adsbComing.rows.size());
        adsbComing.rows.push_back(row);
        adsbComingIcao.push_back(c.icao);
    }
    adsbComingPanel.title = passes.empty() ? std::string("coming up \xC2\xB7 nothing heading your way")
                                           : "coming up \xC2\xB7 " + std::to_string(passes.size()) + " passing within 25 km";
}

// The dashboard's filters (saved) and table.
void Ui::Impl::setupFtxDash() {
    ftxDashPanel.onTitleClick = [this]() { openDecoderMenu(); };
    struct Pick {
        static void set(Dropdown& d, const std::string& label, const std::vector<std::string>& options, int selected) {
            d.setLabel(label).setOptions(options);
            d.setSelected(selected >= 0 && selected < static_cast<int>(options.size()) ? selected : 0);
        }
    };
    Pick::set(ftxDistance, "Distance",
              {"Any", "Under 500 km", "500 - 2000 km", "2000 - 5000 km", "5000 - 10000 km", "Over 10000 km", "Over 3000 km (DX)"},
              static_cast<int>(store.getNumber("ftx_dist", 0)));
    Pick::set(ftxSort, "Sort", {"Most heard", "Farthest", "Nearest", "Best signal", "Latest"}, static_cast<int>(store.getNumber("ftx_sort", 0)));
    Pick::set(ftxTop, "Show", {"All", "Top 10", "Top 25", "Top 50", "Top 100"}, static_cast<int>(store.getNumber("ftx_top", 0)));
    Pick::set(ftxMode, "Mode", {"FT8 + FT4", "FT8", "FT4"}, static_cast<int>(store.getNumber("ftx_mode", 0)));
    Pick::set(ftxWindow, "Last", {"15 min", "1 hour", "3 hours", "6 hours"}, static_cast<int>(store.getNumber("ftx_window", 1)));
    ftxBandName = store.get("ftx_band", "");
    ftxBand.setLabel("Band").setOptions({"All bands"});
    ftxBand.setSelected(0);
    Dropdown* saved[] = {&ftxDistance, &ftxSort, &ftxTop, &ftxMode, &ftxWindow};
    const char* keys[] = {"ftx_dist", "ftx_sort", "ftx_top", "ftx_mode", "ftx_window"};
    for (int i = 0; i < 5; ++i) {
        Dropdown* d = saved[i];
        const std::string key = keys[i];
        d->onChange = [this, key, d](int k) {
            store.setNumber(key, k);
            if (d == &ftxSort) ftxTable.sortColumn = -1;  // the order chosen here, not a header's
            ftxDashAt = -1e9;
        };
    }
    ftxBand.onChange = [this](int k) {
        ftxBandName = k <= 0 ? std::string() : ftxBand.value();
        store.set("ftx_band", ftxBandName);
        ftxDashAt = -1e9;
    };
    ftxTable.title = "stations";
    ftxTable.addColumn("#", 3, Align::Right);
    ftxTable.addColumn("Call", 9);
    ftxTable.addColumn("Country", 12);
    ftxTable.addColumn("Grid", 4);
    ftxTable.addColumn("km", 5, Align::Right);
    ftxTable.addColumn("Brg", 3, Align::Right);
    ftxTable.addColumn("Heard", 5, Align::Right);
    ftxTable.addColumn("Best", 4, Align::Right);
    ftxTable.addColumn("Last", 4, Align::Right);
    ftxTable.addColumn("UTC", 5);
    ftxTable.addColumn("Mode", -1);
    ftxTable.addColumn("Bands", 0);
    // a station picked: its line on the decoder panel's map, what is known of it
    ftxTable.onSelect = [this](int row) {
        if (row < 0 || row >= static_cast<int>(ftxTable.rows.size()) || ftxTable.rows[static_cast<size_t>(row)].size() < 2) return;
        ft8SelectedCall = ftxTable.rows[static_cast<size_t>(row)][1];
        ft8MapAt = -1e9;
    };
    ftxTable.onActivate = [this](int row) {
        if (row < 0 || row >= static_cast<int>(ftxTable.rows.size())) return;
        const std::vector<std::string>& r = ftxTable.rows[static_cast<size_t>(row)];
        if (r.size() < 12) return;
        say(r[1] + " \xC2\xB7 " + r[2] + " " + r[3] + (r[4].empty() ? std::string() : " \xC2\xB7 " + r[4] + " km at " + r[5] + "\xC2\xB0") +
            " \xC2\xB7 heard " + r[6] + " times, best " + r[7] + " dB, last " + r[8] + " dB at " + r[9] + " UTC \xC2\xB7 " + r[10] + " \xC2\xB7 " + r[11]);
    };
    ftxSummary.wrap = true;
    ftxLegend.showNotices = false;
    ftxLegend.showTooltips = false;
    ftxLegend.left.push_back(StatusBar::Segment{"SNR dB", Rgb(), Rgb(), false});
    const int legendSnr[] = {-24, -15, -5, 5, 10};
    for (int snr : legendSnr) {
        const Rgb bg = ft8SnrColor(snr);
        const bool light = 0.299 * bg.r + 0.587 * bg.g + 0.114 * bg.b > 140;
        ftxLegend.left.push_back(StatusBar::Segment{(snr > 0 ? "+" : "") + std::to_string(snr), light ? rgb(0, 0, 0) : rgb(255, 255, 255), bg, true});
    }
    ftxLegend.left.push_back(StatusBar::Segment{"dim = older slot", Rgb(), Rgb(), false});
    for (size_t i = 0; i < ftxLegend.left.size(); ++i) ftxLegendWidth += static_cast<int>(ftxLegend.left[i].text.size()) + 2;
    ftxLegend.tooltip = "map colours: the station's SNR; dimmed ones were heard before the last slot";
    ftxDistPanel.title = "stations by distance (km)";
    ftxDirPanel.title = "stations by direction";
    ftxDistChart.barWidth = 5;
    ftxDistChart.gap = 1;
    ftxDirChart.barWidth = 3;
    ftxDirChart.gap = 1;
}

namespace {
bool inDistance(int filter, const dec::HeardActivity& a) {
    if (filter <= 0) return true;
    if (!a.hasDistance) return false;
    switch (filter) {
        case 1: return a.km < 500;
        case 2: return a.km >= 500 && a.km < 2000;
        case 3: return a.km >= 2000 && a.km < 5000;
        case 4: return a.km >= 5000 && a.km < 10000;
        case 5: return a.km >= 10000;
        default: return a.km >= 3000;
    }
}
std::string utcTime(double t) {
    const long s = static_cast<long>(std::floor(t)) % 86400;
    char b[8];
    std::snprintf(b, sizeof b, "%02ld:%02ld", s / 3600, (s / 60) % 60);
    return b;
}
}  // namespace

// The dashboard remade once a second (or at once after a filter changed).
namespace {
std::string js8Age(double s) {
    if (!(s >= 0)) s = 0;
    if (s < 60) return fmt("%.0fs", s);
    if (s < 3600) return fmt("%.0fm", std::floor(s / 60));
    return fmt("%.0fh", std::floor(s / 3600));
}
}  // namespace

void Ui::Impl::updateJs8() {
    const double pc = pcNow();
    if (pc - js8At < 1) return;
    js8At = pc;
    std::shared_ptr<const dec::Js8View> v = radio.js8View();
    const double now = v && v->now > 0 ? v->now : pc - clock.offsetAt(pc);
    const char* const speeds[] = {"Normal", "Fast", "Turbo", "Slow"};
    std::string modes;
    const dec::Status& st = snap.decoder;
    {
        // the next decode: the soonest period end of the speeds listened to
        double next = 1e9;
        const double periods[] = {15, 10, 6, 30};
        for (int i = 0; i < 4; ++i)
            if (st.info.find(speeds[i]) != std::string::npos) {
                const double left = periods[i] - std::fmod(now - 0.4, periods[i]);
                next = std::min(next, left);
                if (!modes.empty()) modes += "+";
                modes += speeds[i];
            }
        js8Panel.title = std::string("JS8 \xC2\xB7 ") + fmt("%.3f MHz", radio.settings().frequency / 1e6) + " \xC2\xB7 " +
                         (modes.empty() ? std::string("no speed chosen") : modes) +
                         (next < 1e8 ? fmt(" \xC2\xB7 next decode in %.0f s", std::ceil(next)) : std::string()) +
                         (v ? fmt(" \xC2\xB7 %.0f stations", static_cast<double>(v->stations.size())) : std::string());
    }
    // band activity: the newest at each offset, by offset
    js8Activity.rows.clear();
    if (v)
        for (size_t i = 0; i < v->activity.size(); ++i) {
            const dec::Js8Activity& a = v->activity[i];
            std::vector<std::string> r;
            r.push_back(fmt("%.0f", a.offset));
            r.push_back(std::string(1, dec::js8::submodeInfo(a.submode).letter));
            r.push_back(js8Age(now - a.lastHeard));
            r.push_back(fmt("%+d", a.snr));
            r.push_back(a.text);
            js8Activity.rows.push_back(r);
        }
    // call activity: the newest first
    js8Calls.rows.clear();
    js8Calls.selected = -1;
    if (v)
        for (size_t i = 0; i < v->stations.size(); ++i) {
            const dec::Js8Station& s = v->stations[i];
            std::vector<std::string> r;
            r.push_back(s.call);
            r.push_back(js8Age(now - s.lastHeard));
            r.push_back(fmt("%+d", s.snr));
            r.push_back(s.grid);
            r.push_back(s.distanceKm >= 0 ? thousands(s.distanceKm) : std::string());
            r.push_back(fmt("%.0f", s.offset));
            if (s.call == js8Call) js8Calls.selected = static_cast<int>(js8Calls.rows.size());
            js8Calls.rows.push_back(r);
        }
    // the messages (only when there are new ones, or the station picked changed: the view keeps its scroll)
    const unsigned total = v ? v->messagesTotal : 0;
    if (total == js8ShownTotal && js8Call == js8ShownCall) return;
    js8ShownTotal = total;
    js8ShownCall = js8Call;
    js8Messages.title = js8Call.empty() ? std::string("messages") : "messages \xC2\xB7 " + js8Call + " (Enter: all)";
    std::string text;
    if (v)
        for (size_t i = 0; i < v->messages.size(); ++i) {
            const dec::Js8Message& m = v->messages[i];
            if (!js8Call.empty() && m.from != js8Call && m.to != js8Call) continue;
            const std::time_t tt = static_cast<std::time_t>(m.time);
            std::tm g;
            gmtime_r(&tt, &g);
            char head[48];
            std::snprintf(head, sizeof head, "[dim]%02d:%02d:%02d %c %+d[/] ", g.tm_hour, g.tm_min, g.tm_sec, dec::js8::submodeInfo(m.submode).letter, m.snr);
            text += head;
            text += "[b]" + escapeRich(m.from.empty() ? std::string("?") : m.from) + "[/b]";
            if (!m.to.empty()) text += " \xE2\x86\x92 " + std::string(m.toMe ? "[warn][b]" : "[accent]") + escapeRich(m.to) + (m.toMe ? "[/b][/warn]" : "[/accent]");
            text += ": " + escapeRich(m.text);
            if (!m.complete) text += " [dim]\xE2\x80\xA6[/]";
            text += "\n";
        }
    js8Messages.setText(text);
    js8Messages.follow();
}

void Ui::Impl::updateFtxDash() {
    const double pc = pcNow();
    if (pc - ftxDashAt < 1) return;
    ftxDashAt = pc;
    const double now = pc - clock.offsetAt(pc);
    const double windows[] = {900, 3600, 10800, 21600};
    const char* windowNames[] = {"15 min", "1 h", "3 h", "6 h"};
    const int wi = std::max(0, std::min(3, ftxWindow.selected));
    const std::string proto = ftxMode.selected == 1 ? "FT8" : ftxMode.selected == 2 ? "FT4" : std::string();
    // the bands heard in the last 6 hours (FT8 / FT4), for the Band list
    {
        const std::vector<dec::HeardActivity> all = radio.heardActivity(now, 21600, proto, std::string());
        std::vector<std::string> bands;
        for (size_t i = 0; i < all.size(); ++i) {
            if (all[i].protos.find("FT") == std::string::npos) continue;
            std::string b = all[i].bands;
            for (size_t at = 0; at <= b.size();) {
                size_t e = b.find(", ", at);
                if (e == std::string::npos) e = b.size();
                const std::string one = b.substr(at, e - at);
                if (!one.empty() && std::find(bands.begin(), bands.end(), one) == bands.end()) bands.push_back(one);
                at = e + 2;
            }
        }
        if (!ftxBandName.empty() && std::find(bands.begin(), bands.end(), ftxBandName) == bands.end()) bands.push_back(ftxBandName);
        std::sort(bands.begin(), bands.end(), [](const std::string& x, const std::string& y) {
            const int ox = dec::hamBandOrder(x), oy = dec::hamBandOrder(y);
            return ox != oy ? ox < oy : x < y;
        });
        std::vector<std::string> options(1, "All bands");
        int sel = 0;
        for (size_t i = 0; i < bands.size(); ++i) {
            if (bands[i] == ftxBandName) sel = static_cast<int>(options.size());
            options.push_back(bands[i]);
        }
        if (!ftxBand.isOpen() && options != ftxBand.options) ftxBand.setOptions(options);
        if (!ftxBand.isOpen()) ftxBand.setSelected(sel);
    }
    std::vector<dec::HeardActivity> heard = radio.heardActivity(now, windows[wi], proto, ftxBandName);
    {
        std::vector<dec::HeardActivity> ft;  // FT8 / FT4 only (the Heard list also has WSPR)
        for (size_t i = 0; i < heard.size(); ++i)
            if (heard[i].protos.find("FT") != std::string::npos) ft.push_back(heard[i]);
        heard.swap(ft);
    }
    // the charts: every station in the window (the distance chart is the filter's guide)
    const int edges[] = {0, 500, 1000, 2000, 5000, 10000};
    const char* edgeNames[] = {"<500", "500+", "1k+", "2k+", "5k+", "10k+"};
    std::vector<double> byDistance(6, 0.0);
    int withDistance = 0, decodes = 0;
    std::vector<std::string> countries;
    for (size_t i = 0; i < heard.size(); ++i) {
        decodes += heard[i].decodes;
        if (heard[i].country != "?" && std::find(countries.begin(), countries.end(), heard[i].country) == countries.end())
            countries.push_back(heard[i].country);
        if (!heard[i].hasDistance) continue;
        ++withDistance;
        int b = 0;
        for (int k = 0; k < 6; ++k)
            if (heard[i].km >= edges[k]) b = k;
        byDistance[static_cast<size_t>(b)] += 1;
    }
    ftxDistChart.bars.clear();
    for (int k = 0; k < 6; ++k) {
        BarChart::Bar bar = {edgeNames[k], byDistance[static_cast<size_t>(k)]};
        ftxDistChart.bars.push_back(bar);
    }
    // the filters
    std::vector<dec::HeardActivity> shown;
    for (size_t i = 0; i < heard.size(); ++i)
        if (inDistance(ftxDistance.selected, heard[i])) shown.push_back(heard[i]);
    switch (ftxSort.selected) {
        case 1:  // farthest (unknown distances last)
            std::stable_sort(shown.begin(), shown.end(), [](const dec::HeardActivity& x, const dec::HeardActivity& y) {
                return x.hasDistance != y.hasDistance ? x.hasDistance : x.km > y.km;
            });
            break;
        case 2:  // nearest
            std::stable_sort(shown.begin(), shown.end(), [](const dec::HeardActivity& x, const dec::HeardActivity& y) {
                return x.hasDistance != y.hasDistance ? x.hasDistance : x.km < y.km;
            });
            break;
        case 3:
            std::stable_sort(shown.begin(), shown.end(),
                             [](const dec::HeardActivity& x, const dec::HeardActivity& y) { return x.bestSnr > y.bestSnr; });
            break;
        case 4:
            std::stable_sort(shown.begin(), shown.end(), [](const dec::HeardActivity& x, const dec::HeardActivity& y) { return x.last > y.last; });
            break;
        default: break;  // most heard (as given)
    }
    const size_t tops[] = {0, 10, 25, 50, 100};
    const size_t top = tops[std::max(0, std::min(4, ftxTop.selected))];
    const size_t matching = shown.size();
    if (top && shown.size() > top) shown.resize(top);
    std::vector<double> sectors(8, 0.0);
    std::vector<std::vector<std::string> > rows;
    int selectedRow = -1;
    for (size_t i = 0; i < shown.size(); ++i) {
        const dec::HeardActivity& a = shown[i];
        if (a.hasDistance) sectors[static_cast<size_t>(((a.bearing + 22) % 360) / 45)] += 1;
        std::vector<std::string> r;
        r.push_back(std::to_string(i + 1));
        r.push_back(a.call);
        r.push_back(a.country == "?" ? std::string() : a.country);
        r.push_back(a.grid);
        r.push_back(a.hasDistance ? std::to_string(a.km) : std::string());
        r.push_back(a.hasDistance ? std::to_string(a.bearing) : std::string());
        r.push_back(std::to_string(a.decodes));
        r.push_back(std::to_string(a.bestSnr));
        r.push_back(std::to_string(a.lastSnr));
        r.push_back(utcTime(a.last));
        r.push_back(a.protos);
        r.push_back(a.bands);
        if (a.call == ft8SelectedCall) selectedRow = static_cast<int>(rows.size());
        rows.push_back(r);
    }
    ftxTable.rows = rows;
    if (ftxTable.sortColumn < 0) ftxTable.selected = selectedRow;
    const char* dirs[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    ftxDirChart.bars.clear();
    for (int k = 0; k < 8; ++k) {
        BarChart::Bar bar = {dirs[k], sectors[static_cast<size_t>(k)]};
        ftxDirChart.bars.push_back(bar);
    }
    // the summary
    double hl = 0, ho = 0;
    const bool home = radio.heardHome(hl, ho);
    std::string sum = std::to_string(heard.size()) + (heard.size() == 1 ? " station, " : " stations, ") + std::to_string(countries.size()) +
                      (countries.size() == 1 ? " country, " : " countries, ") + std::to_string(decodes) + " decodes";
    if (!heard.empty()) sum += "\nMost heard: " + heard[0].call + " (" + std::to_string(heard[0].decodes) + ")";
    const dec::HeardActivity* far = 0;
    for (size_t i = 0; i < heard.size(); ++i)
        if (heard[i].hasDistance && (!far || heard[i].km > far->km)) far = &heard[i];
    if (far) sum += "\nFarthest: " + far->call + " " + std::to_string(far->km) + " km";
    if (!home) sum += "\nSet your locator (Settings) for distances";
    else if (withDistance < static_cast<int>(heard.size()))
        sum += "\n" + std::to_string(heard.size() - static_cast<size_t>(withDistance)) + " without a locator yet";
    ftxSummary.text = sum;
    ftxDirPanel.title = std::string("stations shown by direction") + (home ? "" : " (locator unset)");
    ftxTable.title = std::to_string(rows.size()) + (matching > rows.size() ? " of " + std::to_string(matching) : std::string()) + " stations \xC2\xB7 " +
                     ftxSort.value().substr(0, 1) + (ftxSort.value().size() > 1 ? ftxSort.value().substr(1) : std::string()) + " first";
    ftxDashPanel.title = std::string(snap.decoderKind == dec::Kind::Ft4 ? "FT4" : "FT8") + " dashboard \xC2\xB7 " +
                         (ftxBandName.empty() ? std::string("all bands") : ftxBandName) + " \xC2\xB7 last " + windowNames[wi] +
                         "  [p: spectrum]";
}

void Ui::Impl::updateVara(const Theme& t) {
    std::shared_ptr<const dec::vara::VaraView> v = radio.varaView();
    if (!v) return;
    // Seeds learned from the air are kept (the next start skips learning).
    if (v->seedsKnown && !options.vara.haveSeeds && !varaSeedsSaved) {
        varaSeedsSaved = true;
        store.set("vara_seeds", dec::vara::formatSeeds(v->tableSeed, v->whiteSeed));
    }
    decVaraPanel.title = std::string("VARA HF \xC2\xB7 ") + v->state +
                         (v->seedsKnown ? " \xC2\xB7 seeds " + dec::vara::formatSeeds(v->tableSeed, v->whiteSeed) : std::string()) +
                         " \xC2\xB7 " + std::to_string(v->events.size()) + " heard" + (v->behind ? "  (falling behind)" : "");
    if (v->looks == varaShownLooks && !v->events.empty() && varaSelected >= 0) return;  // nothing new
    varaShownLooks = v->looks;
    // Timeline.
    varaTimeline.spans.clear();
    varaSpanEvent.clear();
    const double now = v->heardSeconds;
    varaTimeline.setRange(std::max(0.0, now - 120), std::max(now, 120.0 > now ? 120.0 : now)).setCursor(now);
    int latestFrame = -1;
    for (size_t i = 0; i < v->events.size(); ++i) {
        const dec::vara::Event& e = v->events[i];
        int lane = 3;
        std::string label;
        Rgb color = t.accent;
        if (e.kind == "data") {
            lane = 0;
            label = "L" + std::to_string(e.level);
            color = e.frame.points.empty() ? t.accent : t.good;
            latestFrame = static_cast<int>(i);
        } else if (e.kind == "callsign") {
            lane = 1;
            label = "CQ";
            color = t.warn;
            latestFrame = static_cast<int>(i);
        } else if (e.kind == "control") {
            lane = 2;
            label = e.named && e.code >= 0 ? std::to_string(e.code) : std::string("ctl");
            color = e.named ? t.good : t.dim;
        } else {
            label = e.kind == "morse" ? "ID" : "tune";
        }
        Timeline::Span sp(e.when, e.when + std::max(0.3, e.span), lane, label);
        sp.color = color;
        sp.useColor = true;
        varaTimeline.spans.push_back(sp);
        varaSpanEvent.push_back(static_cast<int>(i));
    }
    // The selected frame (the latest one until something is clicked).
    const int sel = varaSelected >= 0 && varaSelected < static_cast<int>(v->events.size()) ? varaSelected : latestFrame;
    varaTimeline.selected = -1;
    for (size_t k = 0; k < varaSpanEvent.size(); ++k)
        if (varaSpanEvent[k] == sel) varaTimeline.selected = static_cast<int>(k);
    varaIq.points.clear();
    varaTrace.series.clear();
    varaInfo.text.clear();
    if (sel >= 0) {
        const dec::vara::Event& e = v->events[static_cast<size_t>(sel)];
        const std::string first = e.text.substr(0, e.text.find('\n'));
        // "81.2 s · 500 Hz L2 · -11.7 Hz" then what it carried (after the checksum).
        std::string head = fmt("%.1f s", e.when);
        if (e.kind == "data" || e.kind == "callsign")
            head += " \xC2\xB7 " + std::to_string(e.bandwidth) + " Hz L" + std::to_string(e.level) + " \xC2\xB7 " + fmt("%+.1f Hz", e.frame.offsetHz);
        else
            head += " \xC2\xB7 " + e.kind;
        const size_t cut = first.rfind("; ");
        varaInfo.text = head + "\n" + (cut == std::string::npos ? first : first.substr(cut + 2));
        for (size_t i = 0; i < e.frame.points.size(); ++i) {
            Scatter::Point p = {e.frame.points[i].real(), e.frame.points[i].imag()};
            varaIq.points.push_back(p);
        }
        varaIq.title = std::to_string(e.bandwidth) + " Hz level " + std::to_string(e.level);
        if (!e.frame.tones.empty()) {
            // The tone bin heard per symbol: the hops VARA's tone-shift levels make.
            std::vector<double> y;
            int lo = 1 << 30, hi = -1;
            for (size_t i = 0; i < e.frame.tones.size(); ++i) {
                const int b = e.frame.tones[i];
                y.push_back(b < 0 ? std::nan("") : b);
                if (b >= 0) {
                    lo = std::min(lo, b);
                    hi = std::max(hi, b);
                }
            }
            varaTrace.series.push_back(Plot::Series(y, t.accent, false, true));
            varaTrace.setXRange(0, static_cast<double>(y.size()));
            if (hi >= 0) varaTrace.setYRange(lo - 0.5, hi + 0.5 + (hi == lo ? 1 : 0));
        }
    }
    // Spectrogram (0-3 kHz, newest at the bottom), or the seed search.
    if (v->spectrumColumns > 0 && !v->spectrum.empty()) {
        const int cols = v->spectrumColumns, rows = static_cast<int>(v->spectrum.size()) / cols;
        std::vector<double> values(v->spectrum.begin(), v->spectrum.begin() + static_cast<long>(rows) * cols);
        varaSpectrum.setData(cols, rows, values);
        // From the noise floor (the median) to the strongest: the signal stands out.
        if (!values.empty()) {
            std::vector<double> sorted(values);
            std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(sorted.size() / 2), sorted.end());
            const double floor = sorted[sorted.size() / 2], top = *std::max_element(values.begin(), values.end());
            varaSpectrum.setRange(floor, std::max(top, floor + 10));
        }
    }
    varaSeeds.bars.clear();
    if (!v->seedHits.empty()) {
        // How many of the 65,536 candidates matched each number of pilots (log scale).
        std::vector<int> count(25, 0);
        for (size_t i = 0; i < v->seedHits.size(); ++i) ++count[static_cast<size_t>(std::max(0, std::min(24, v->seedHits[i])))];
        for (int k = 0; k <= 24; ++k) {
            BarChart::Bar b = {k % 4 == 0 ? std::to_string(k) : std::string(), count[static_cast<size_t>(k)] ? std::log10(count[static_cast<size_t>(k)] + 1.0) : 0.0};
            varaSeeds.bars.push_back(b);
        }
    }
}

void Ui::Impl::update() {
    radio.snapshot(snap);
    if (snap.decoderRefusals != refusalsSeen) {  // a decoder this receiver cannot feed (D49)
        refusalsSeen = snap.decoderRefusals;
        if (obsRunning && observatory.mode() != obs::Mode::Pause) observatory.refused(pcNow());  // (the tour's: no question asked)
        else if (!snap.decoderRefused.empty()) decoderRefused(snap.decoderKind, snap.decoderRefused);
    }
    syncChannelsTab();
    if (serversShown) {  // the Network servers list: fresh while open
        if (!app.popupOpen()) {
            serversShown = false;
            discovery.stop();
        } else if (serverClock() - serversRefreshed > 0.5) {
            serversRefreshed = serverClock();
            refreshServers();
        }
    }
    rttyLock();
    RadioSettings s = radio.settings();
    // Another receiver (the Device menu, a reconnection) or decoder: its own rows.
    if (radio.sourceId() != settingsSourceId && rememberDevice(radio.sourceId()))
        store.set(kDeviceKey, radio.sourceId());  // the receiver to open at the next start (D42)
    if (radio.sourceId() != settingsSourceId && !radio.scopeSpans().empty())
        radio.setScopeSpan(store.getNumber("scope_span", 1e6));  // a transceiver: the scope width chosen last
    // A rate the list lacks (a decoder's input set it, e.g. DVB-T2's 9.142857 MS/s on
    // a network receiver): rebuilt, so the Sample rate row shows it.
    bool rateListed = !(snap.sampleRate > 0);
    for (size_t i = 0; i < rateChoices.size() && !rateListed; ++i) rateListed = std::fabs(rateChoices[i] - snap.sampleRate) < 1;
    if (radio.sourceId() != settingsSourceId || !rateListed ||
        (snap.decoderOn ? std::string(dec::kindName(snap.decoderKind)) : std::string()) != settingsDecoderKey) {
        gainSteps = radio.gains();
        gain.max = gainSteps.empty() ? 1 : static_cast<double>(gainSteps.size() - 1);
        buildSettings();
    }
    syncControlBar();
    syncSettings();
    const Theme& t = app.theme();
    ++framesSinceStart;
    if (showMessageLater && framesSinceStart == 3) {
        showMessageLater = false;
        showMessage("Welcome to tuiradio",
                    "Setup (toolbar) tells tuiradio where you are, for distances and bearings. K calibrates the stick on "
                    "a station of known frequency, T sets the clock from a time signal (FT8, FT4 and WSPR need it right). "
                    "F1 lists every key; the mouse works everywhere.");
    }

    tvTick();
    // Scan: judge the channel once the dwell time is over.
    if (scanKind == ScanTv) {
        // A signal (the guard interval found) earns up to 5 s more for the
        // lock; a lock 1.5 s more for the names.
        if (scanDwell > 0) {
            --scanDwell;
        } else {
            const bool sig = snap.decoder.signal, lock = snap.decoder.locked;
            if (!scanStopped && (sig || lock)) {
                scanStopped = true;
                scanSawLock = lock;
                scanHold = lock ? 45 : 150;
            } else if (scanStopped && lock && !scanSawLock) {
                scanSawLock = true;
                scanHold = 45;
            } else if (scanStopped && --scanHold > 0) {
                // keep listening
            } else {
                if (scanStopped) noteTvChannel();
                scanStopped = scanSawLock = false;
                scanStep_();
            }
        }
    } else if (scanKind != ScanOff) {
        if (scanDwell > 0) {
            --scanDwell;
        } else {
            double threshold = s.squelchDb > -200 ? s.squelchDb : snap.noiseDbfs + 12;
            bool signal = snap.channelDbfs >= threshold;
            if (signal) {
                scanStopped = true;
                scanHold = 60;  // 2 s after the signal goes
            } else if (scanStopped && --scanHold > 0) {
                // keep listening
            } else {
                scanStopped = false;
                scanStep_();
            }
        }
    }

    // The ATU button: lit while the radio tunes.
    if (radio.hasTuner()) {
        const int t = radio.tunerState();
        tuneButton.active = t == 1;
        tuneButton.label = t == 1 ? "\xE2\x9A\xA1 TUNING\xE2\x80\xA6" : t < 0 ? "\xE2\x9A\xA1 TUNE (refused)" : "\xE2\x9A\xA1 TUNE ATU";
        if (t != lastTuner_ && lastTuner_ == 1)
            say(t < 0 ? "The radio refused to tune (no ATU, or the ATU cannot tune on this band)" : "Antenna tuned");
        lastTuner_ = t;
    }

    // Header.
    std::string ft = formatFrequency(s.frequency);
    // (four MHz digits always: the display keeps its width, and the unlit
    // leading digits show as an LCD's ghosts)
    {
        const int width = app.screen().width;
        const std::size_t dot = ft.find('.');
        // Big digits (5 rows) when the window has the room, else 3 rows.
        const bool big = width >= 130 && app.screen().height >= 40;
        freqText.digitHeight = big ? 5 : 3;
        freqText.digitWidth = big ? (width >= 170 ? 6 : 5) : 3;
        freqText.text = (width >= 130 && dot != std::string::npos && dot < 4 ? std::string(4 - dot, ' ') : std::string()) + ft;
    }
    const Band* band = bandAt(s.frequency);
    // The Bands list follows the dial: the band the frequency is in is
    // selected and scrolled into view when it changes (or the tab opens),
    // never on every frame, so scrolling the list by hand is not undone;
    // outside every band the selection stays.  (Selecting never tunes.)
    {
        const int idx = band ? static_cast<int>(band - &bands()[0]) : -1;
        if (listTabs.selected == 0 && idx >= 0 && (idx != followedBand || followedTab != 0) &&
            idx < static_cast<int>(list.items.size())) {
            list.selected = idx;
            list.ensureVisible();
        }
        followedBand = idx;
        followedTab = listTabs.selected;
    }
    const DabChannel* dabCh = dabChannelAt(s.frequency);
    char info[200];
    std::snprintf(info, sizeof(info), "%s   step %s   filter %s   %s%s", dabCh && snap.decoderOn ? (std::string("DAB ") + dabCh->name).c_str() : (band ? band->name.c_str() : "-"), stepName(step()).c_str(),
                  formatShort(s.bandwidth > 0 ? s.bandwidth : dsp::defaultBandwidth(s.mode)).c_str(),
                  s.ppm != 0 ? (fmt("%+.2f ppm   ", s.ppm)).c_str() : "", app.focused() ? "[Esc: keys back to tuning]" : "");
    infoLabel.text = info;
    infoLabel.useColor = true;
    infoLabel.color = t.dim;
    modes.selected = modeIndex(s.mode);
    dataButton.active = s.dataMode;
    // DATA bypasses these: grayed out in Settings until it is off
    {
        static const char* const kBypassed[] = {"Noise reduction", "High pass"};
        for (size_t i = 0; i < 2; ++i)
            if (Widget* w = settings.widget(kBypassed[i])) w->enabled = !s.dataMode;
    }
    ledStereo.on = s.mode == dsp::Mode::WFM && snap.stereoPilot;
    ledRds.on = s.mode == dsp::Mode::WFM && snap.rds.groups > 0;
    ledSquelch.on = s.squelchDb > -200 && !snap.squelchOpen;
    ledSquelch.useColor = true;
    ledSquelch.color = t.warn;
    ledOverload.on = snap.overload;
    ledOverload.useColor = true;
    ledOverload.color = t.bad;
    ledRecord.on = radio.recording() || radio.basebandRecording();
    ledRecord.useColor = true;
    ledRecord.color = t.bad;
    ledMute.on = s.muted;
    ledMute.useColor = true;
    ledMute.color = t.warn;
    ledScan.on = scanKind != ScanOff;
    ledScan.useColor = true;
    ledScan.color = scanStopped ? t.good : t.warn;
    ledDecoder.on = snap.decoderOn && snap.decoder.locked;
    ledDecoder.label = snap.decoderOn ? dec::kindName(snap.decoderKind) : "DEC";
    meter.update(snap.channelDbfs, 0.4);
    meter.valueText = fmt("%5.1f dB", snap.channelDbfs) + fmt("  SNR %4.1f", snap.channelDbfs - snap.noiseDbfs);
    if (framesSinceStart % 3 == 0) levelHistory.push(snap.channelDbfs, 512);
    if (listTabs.selected == 3 && framesSinceStart % 90 == 0) fillList();
    if (listTabs.selected == 5 && snap.decoderOn && radio.settings().frequency != channelsTabHz) fillList();  // (the dial moved: the channel follows)
    if (listTabs.selected == 4 && framesSinceStart % 10 == 0) fillList();
    surveyStep();
    autoStep();
    {
        std::string proto;
        std::vector<double> dts;
        if (radio.takeFtxTimings(proto, dts) && clock.applyFtxTimings(dts, proto, pcNow()))
            say("clock corrected from " + proto + " stations");
    }
    // The clock: corrected by time signals when set (marked with a dot);
    // slot-based decoders (FT8, FT4, WSPR) follow the corrected time.
    radio.setClockOffset(clock.offsetAt(pcNow()));
    double corrected = clock.now(pcNow());
    std::time_t now = static_cast<std::time_t>(corrected);
    char clockText[24];
    std::strftime(clockText, sizeof(clockText), "%H:%M:%S UTC", std::gmtime(&now));
    clockLabel.text = std::string(clock.baseAt() > 0 ? "\xE2\x80\xA2" : "") + clockText;
    clockLabel.tooltip = printable(clock.sourceText(pcNow()));
    clockLabel.align = Align::Right;

    // Spectrum window.
    if (!snap.spectrum.empty() && snap.sampleRate > 0) {
        int n = static_cast<int>(snap.spectrum.size());
        const bool bandScope = snap.spectrumSpanHz > 0;  // (a transceiver's own scope)
        double span = bandScope ? snap.spectrumSpanHz : snap.sampleRate;
        double z = std::pow(2.0, std::floor(zoom.value + 0.5));
        double win = span / z;
        double lowEdge = (bandScope ? snap.spectrumCenterHz : snap.centerHz) - span / 2;
        double c = lowEdge + span / 2;
        if (z > 1) {
            double q = win / 4;
            c = std::floor(s.frequency / q + 0.5) * q;
            c = std::max(lowEdge + win / 2, std::min(lowEdge + span - win / 2, c));
        }
        double newLow = c - win / 2, newHigh = c + win / 2;
        if (std::fabs(newLow - winLow) > 1 || std::fabs(newHigh - winHigh) > 1) waterfall.clear();
        winLow = newLow;
        winHigh = newHigh;
        int i0 = std::max(0, static_cast<int>((winLow - lowEdge) / span * n));
        int i1 = std::min(n, static_cast<int>((winHigh - lowEdge) / span * n + 0.5));
        if (snap.spectrumSerial != lastSerial && i1 > i0) {
            lastSerial = snap.spectrumSerial;
            std::vector<float> view(snap.spectrum.begin() + i0, snap.spectrum.begin() + i1);
            int dc = n / 2 - i0;  // hide the DC spike
            if (!bandScope && dc >= 1 && dc + 1 < static_cast<int>(view.size()))
                view[static_cast<size_t>(dc)] = 0.5f * (view[static_cast<size_t>(dc - 1)] + view[static_cast<size_t>(dc + 1)]);
            spectrum.series[0].y.assign(view.begin(), view.end());
            if (peakHold || averaging || alerts) {
                double plo, phi;
                passband(plo, phi);
                extras.frame(&view[0], static_cast<int>(view.size()), winLow, winHigh, pcNow(), plo, phi);
                if (averaging && extras.average().size() == view.size())
                    spectrum.series[0].y.assign(extras.average().begin(), extras.average().end());
                if (peakHold && extras.peak().size() == view.size())
                    spectrum.series[1].y.assign(extras.peak().begin(), extras.peak().end());
                const std::vector<dsp::SpectrumAlert>& fresh = extras.lastAlerts();
                if (alerts && !fresh.empty()) say("new signal at " + formatShort(fresh.back().hz) + fmt(" (%.0f dB)", fresh.back().level));
            }
            if ((autoFloor && framesSinceStart > 10) || toneOn()) {
                std::vector<float> sorted(view);
                std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(sorted.size() / 5), sorted.end());
                double p20 = sorted[sorted.size() / 5];
                if (autoFloor && framesSinceStart > 10) wfFloor.value = wfFloor.value + 0.05 * ((p20 - 3) - wfFloor.value);
                // (the band's noise, for the tone waterfall's floor: the slider moved from it moves both)
                bandNoise = haveBandNoise ? bandNoise + kNoiseFollow * (p20 - bandNoise) : p20;
                haveBandNoise = true;
            }
            waterfall.low = wfFloor.value;
            waterfall.high = wfFloor.value + wfRange.value;
            waterfall.useThemeMap = mapIndex < 0;
            if (mapIndex >= 0) waterfall.map = maps[static_cast<size_t>(mapIndex)];
            if (wfHold.size() != view.size()) wfHold.assign(view.begin(), view.end());
            else
                for (size_t k = 0; k < view.size(); ++k) wfHold[k] = std::max(wfHold[k], view[k]);
            if (++wfPhase % 2 == 0) {
                waterfall.addRow(wfHold);
                wfHold.clear();
            }
        }
        spectrum.xMin = winLow;
        spectrum.xMax = winHigh;
        spectrum.yMin = wfFloor.value - 10;
        spectrum.yMax = wfFloor.value + wfRange.value + 20;
        double lo, hi;
        passband(lo, hi);
        spectrum.bands.clear();
        Plot::BandArea pb = {lo, hi, lerp(t.background, t.accent, 0.22)};
        spectrum.bands.push_back(pb);
        spectrum.markers.clear();
        waterfall.markers.clear();
        // Personal labels in view (dim), then the decoder's tone, then the dial.
        for (size_t i = 0; i < store.labels.size(); ++i) {
            const app::Label& l = store.labels[i];
            if (l.hz < winLow || l.hz > winHigh) continue;
            Plot::Marker m = {l.hz, lerp(t.background, t.text, 0.55), l.text};
            spectrum.markers.push_back(m);
        }
        // Bookmarks of the lists shown (Frequency Manager, D36).
        spectrum.markerLabelsAtBottom = setFmDisplay == 1;
        if (setFmDisplay != 2) {
            for (size_t i = 0; i < store.memories.size(); ++i) {
                const Memory& m = store.memories[i];
                if (m.hz < winLow || m.hz > winHigh) continue;
                const MemoryList* l = store.findList(m.list);
                if (!l || !l->shown) continue;
                Plot::Marker bm = {m.hz, lerp(t.background, t.good, 0.75), m.name};
                spectrum.markers.push_back(bm);
            }
        }
        // The band plan's strip (D37), colours by type as SDR++.
        spectrum.spans.clear();
        spectrum.spansAtBottom = setPlanPos == 1;
        if (setPlanOn && setPlan >= 0 && setPlan < static_cast<int>(plans.size())) {
            const BandPlan& bp = plans[static_cast<size_t>(setPlan)];
            // The strip's own background, the theme's dim panel tone (not the
            // plot's black) where the plan has no band, even with none in view.
            spectrum.spans.push_back(Plot::Span(winLow, winHigh, lerp(t.panel, t.dim, 0.25), std::string()));
            for (size_t i = 0; i < bp.bands.size(); ++i) {
                const PlanBand& b = bp.bands[i];
                if (b.end < winLow || b.start > winHigh) continue;
                Plot::Span sp(b.start, b.end, lerp(t.background, bandColour(bandKind(b.type)), kBandBlend), b.name);
                spectrum.spans.push_back(sp);
            }
        }
        if (snap.decoderOn && s.mode == dsp::Mode::USB && s.decoderShift > 0) {
            if (!probe || probe->kind() != snap.decoderKind) probe = dec::makeDecoder(snap.decoderKind);
            double toneHz = snap.decoder.toneHz > 0 ? snap.decoder.toneHz : (probe ? probe->audioCenterHz() : s.decoderShift);
            Plot::Marker m = {s.frequency - (radio.transceiver() ? 0 : s.decoderShift) + toneHz, t.good, std::string()};
            spectrum.markers.push_back(m);
        }
        spectrum.series[1].color = lerp(t.background, t.warn, 0.7);
        // Watched signals (Signal Monitor) and recent new-signal alerts.
        for (int i = 0; i < radio.monitorCount(); ++i) {
            double mc = radio.monitorCentre(i), mw = radio.monitorWidth(i);
            if (mc + mw / 2 < winLow || mc - mw / 2 > winHigh) continue;
            Plot::BandArea ba = {mc - mw / 2, mc + mw / 2, lerp(t.background, t.good, 0.18)};
            spectrum.bands.push_back(ba);
        }
        if (alerts) {
            const std::vector<dsp::SpectrumAlert>& seen = extras.recentAlerts();
            for (size_t i = 0; i < seen.size(); ++i) {
                if (pcNow() - seen[i].t > 60 || seen[i].hz < winLow || seen[i].hz > winHigh) continue;
                Plot::Marker m = {seen[i].hz, t.warn, "new"};
                spectrum.markers.push_back(m);
            }
        }
        Plot::Marker dial = {s.frequency, t.accent, std::string()};
        spectrum.markers.push_back(dial);
        Plot::Marker wm = {(s.frequency - winLow) / (winHigh - winLow), t.accent, std::string()};
        waterfall.markers.push_back(wm);
    }

    updateAudio();
    updateToneRows(t);
    toolbar.gap = app.surface().width() < kFullToolbarCols ? 0 : 1;
    updateObservatory(t);
    if (emgSession) updateEmergency(t);

    // The emergency session hears the decoder even with the decoder panel
    // hidden (the text then also waits in the panel, as it would have).
    if (emgSession && !decoderShown && snap.decoderOn) {
        std::string text, raw;
        radio.takeDecoderText(text, &raw);
        emergencyFeed(text, raw);
        if (!text.empty()) decText.append(text);
    }
    // Decoder panel.
    if (decoderShown) {
        std::string text, raw;
        radio.takeDecoderText(text, emgSession ? &raw : 0);
        emergencyFeed(text, raw);
        if (decoderPage == PageServices) {
            if (!text.empty()) decServiceText.append(text);
            services = radio.decoderServices();
            decServices.items.clear();
            int selected = -1;
            for (size_t i = 0; i < services.size(); ++i) {
                const dec::Service& sv = services[i];
                ListBox::Item it = {(sv.selected ? "\xE2\x96\xB6 " : "  ") + sv.label, std::string(), !sv.audio, t.dim};
                decServices.items.push_back(it);
                if (sv.selected) {
                    selected = static_cast<int>(i);
                    decServiceText.title = sv.detail;  // a heading over the text
                }
            }
            if (services.empty()) {
                ListBox::Item it = {"looking for stations...", std::string(), true, t.dim};
                decServices.items.push_back(it);
            }
            decServices.selected = selected;
            std::vector<dec::Decoder::EncodedImage> images;
            radio.takeDecoderImages(images);
            // Pictures: the chosen station's SlideShow, and the ensemble's logos (DAB SPI:
            // every station's, named "logo <SId> ..."), kept per station so only the one
            // heard is shown.  Another station chosen (a click, the arrows, the decoder's
            // own pick): the last one's slide goes, its own logo (if known) comes.
            const unsigned nowService = selected >= 0 ? services[static_cast<size_t>(selected)].id : 0;
            if (nowService != 0 && nowService != slideService) {
                if (slideService != 0)  // slides queued before the change were the last station's
                    images.erase(std::remove_if(images.begin(), images.end(),
                                                [](const dec::Decoder::EncodedImage& im) { return im.name.compare(0, 5, "logo ") != 0; }),
                                 images.end());
                slideService = nowService;
                std::map<unsigned, Image>::const_iterator lg = stationLogos.find(nowService);
                decSlide.image = lg != stationLogos.end() ? lg->second : Image();
                slideIsLogo = true;
            }
            for (size_t i = 0; i < images.size(); ++i) {
                try {
                    // From the air: JPEG / PNG only, at most 4096 x 4096 (Graphicx's limits
                    // for untrusted pictures: no decompression bombs).
                    if (images[i].bytes.empty()) continue;
                    Image im = loadImageFromMemory(&images[i].bytes[0], images[i].bytes.size(), rgb(0, 0, 0), untrustedImageLimits());
                    if (images[i].name.compare(0, 5, "logo ") == 0) {
                        const unsigned sid = static_cast<unsigned>(std::strtoul(images[i].name.substr(5, 8).c_str(), 0, 16));
                        if (stationLogos.size() < 64 || stationLogos.count(sid)) stationLogos[sid] = im;
                        if (sid == slideService && slideIsLogo) decSlide.image = im;  // (a slide, once one came, stays)
                    } else {
                        decSlide.image = im;
                        slideIsLogo = false;
                    }
                } catch (const std::exception&) {
                    // a broken picture: keep the previous one
                }
            }
            decSlide.visible = !decSlide.image.empty();
        } else if (colourLines()) {
            // FT8, FT4, JS8 (D58): the same lines, each in the colour of what
            // it says (a colour, not markup: the text is shown as it came),
            // and the caller on the tone waterfall.
            std::vector<ToneDecode> decodes;
            radio.takeToneDecodes(decodes);
            for (size_t i = 0; i < decodes.size(); ++i) {
                const Rgb c = decodeColour(decodes[i].cls, t);
                decText.appendLine(decodes[i].line, c);
                if (toneOn()) labelTone(decodes[i], c);
            }
        } else if (decoderPage == PageSignals) {
            std::vector<dec::BlePacket> packets;
            radio.takeBlePackets(packets);
            if (!text.empty()) decSignals.addText(text, t);
            decSignals.update(radio.signalViews(), packets, pcNow(), t);
        } else if (!text.empty()) {
            (decoderPage == PageVara ? varaText : decText).append(text);
            if (snap.decoderOn && snap.decoderKind == dec::Kind::Adsb) adsbLog.append(text);
        }
        if (snap.decoderOn && snap.decoderKind == dec::Kind::Adsb) updateAdsb(t);
        if (snap.decoderOn && snap.decoderKind == dec::Kind::Gnss) updateGnss(t);
        if (tvScreen() || tvMiniOn()) updateTv(t);
        else tvWasScreen = false;  // (the badge shows again when the big panel comes back)
        if (ft8MapOn()) {
            updateFt8Map(t);
            ft8World.update(pcNow(), t);
        }
        if (ftxDashScreen()) updateFtxDash();
        if (js8Screen()) updateJs8();
        if (decoderPage == PageVara) updateVara(t);
        {
            std::lock_guard<std::mutex> lock(varaFileMutex);
            if (!varaFileLines.empty()) {
                varaText.append(printable(varaFileLines, true));
                varaFileLines.clear();
            }
        }
        if (decoderPage == PagePicture) {
            std::vector<dec::PictureLine> lines;
            radio.takeDecoderLines(lines);
            for (size_t i = 0; i < lines.size(); ++i) {
                const dec::PictureLine& l = lines[i];
                if (l.picture != pictureId) {  // a new picture: keep the last one as a PNG
                    savePictureIfAny();
                    pictureId = l.picture;
                    const int w = static_cast<int>(l.rgb.size() / 3);
                    // SSTV's height is known (320 wide: 256 rows; 640: 496), so it keeps its shape.
                    const int h = snap.decoderKind == dec::Kind::Sstv ? (w >= 640 ? 496 : 256) : 0;
                    decPicture.beginPicture(w, h);
                }
                if (l.row >= 0) decPicture.setRow(l.row, l.rgb);
            }
        }
        if (decoderPage == PageStrip) {
            std::vector<std::vector<float> > cols;
            radio.takeDecoderColumns(cols);
            decStrip.pushColumns(cols);
        }
        const dec::Status& d = snap.decoder;
        std::string title = d.mode.empty() ? std::string(dec::kindName(snap.decoderKind)) : d.mode;
        title += d.locked ? "  locked" : (d.signal ? "  signal" : "  searching");
        std::string info = d.info;
        if (!d.mode.empty() && info.compare(0, d.mode.size(), d.mode) == 0) info = info.substr(d.mode.size());  // no "PSK31 ... PSK31"
        while (!info.empty() && info[0] == ' ') info.erase(0, 1);
        if (!info.empty()) title += "  " + info;
        if (pictureOn())  // (the hints first: a long title is cut at its end)
            title = std::string(pictureBig ? "[m - small]" : "[m - big]") + " [s - " + kPictureModeNames[pictureModeIndex(decPicture.mode)] + "]  " + title;
        title += "   (d: other decoder, D: off)";
        setDecoderTitle(title);
    }

    // RDS line.
    if (s.mode == dsp::Mode::WFM && snap.rds.groups > 0) {
        std::string line = "RDS  " + (snap.rds.ps.empty() ? std::string("        ") : snap.rds.ps);
        if (snap.rds.pi) {
            char pi[16];
            std::snprintf(pi, sizeof(pi), "   PI %04X", static_cast<unsigned>(snap.rds.pi));
            line += pi;
        }
        if (!snap.rds.ptyName.empty()) line += "   " + snap.rds.ptyName;
        if (!snap.rds.radioText.empty()) line += "   \xE2\x80\x9C" + snap.rds.radioText + "\xE2\x80\x9D";
        if (!snap.rds.clock.empty()) line += "   " + snap.rds.clock;
        rdsLabel.text = line;
        rdsLabel.useColor = true;
        rdsLabel.color = t.accent;
        rdsLabel.attrs = Bold;
    } else {
        rdsLabel.text = s.mode == dsp::Mode::WFM ? "RDS  (waiting for data)" : std::string();
        rdsLabel.useColor = true;
        rdsLabel.color = t.dim;
        rdsLabel.attrs = Plain;
    }

    // Status bar.
    status.clear();
    // The receiver link (Radio::watchLoop reopens it every few seconds).
    if (snap.sourceDown != sawSourceDown) {
        sawSourceDown = snap.sourceDown;
        if (snap.sourceDown) say("receiver lost: " + snap.sourceStatus + fmt(" (trying again every %d s)", Radio::kRetrySeconds));
    }
    if (snap.reconnects != sawReconnects) {
        sawReconnects = snap.reconnects;
        say("receiver back: " + radio.sourceName());
        adviceShown = false;
    }
    sayAdvice();
    if (snap.rateShort != sawRateShort) {
        sawRateShort = snap.rateShort;
        if (snap.rateShort)
            say(fmt("the receiver delivers %.2f", snap.sampleRateMeasured / 1e6) +
                fmt(" of the %.2f MS/s asked: choose a lower rate", snap.sampleRate / 1e6));
    }
    if (snap.sourceDown)
        status.addLeft(fmt("RECEIVER LOST - retry in %.0f s", std::ceil(snap.retryIn)), t.accentText, t.bad);
    status.addLeft(radio.sourceName(), t.accentText, t.accent);
    if (!adviceHeadline.empty()) status.addLeft(adviceHeadline, t.accentText, t.warn);
    if (share && share->running())
        status.addLeft("SHARED :" + std::to_string(share->port()) + " " + clientsText(share->clients()), t.accentText, t.good);
    if (snap.rateShort)
        status.addLeft(fmt("RATE %.2f", snap.sampleRateMeasured / 1e6) + fmt("/%.2f MS/s", snap.sampleRate / 1e6), t.accentText, t.warn);
    else
        status.addLeft(fmt("%.3f MS/s", snap.sampleRate / 1e6));
    status.addLeft(fmt("DSP %3.0f%%", snap.dspLoad * 100));
    status.addLeft("audio " + radio.audioName() + fmt(" %3.0f ms", snap.audioQueued * 1000) +
                   (snap.audioUnderruns ? fmt(" gaps %.0f", static_cast<double>(snap.audioUnderruns)) : std::string()));
    if (snap.decoderBlocksDropped)
        status.addLeft(fmt("decoder behind %.0f", static_cast<double>(snap.decoderBlocksDropped)), t.accentText, t.warn);
    if (snap.samplesDropped) status.addLeft(fmt("dropped %.0f", static_cast<double>(snap.samplesDropped)), t.accentText, t.warn);
    if (radio.recording()) status.addLeft(fmt("REC %.0f s", radio.recordedSeconds()), t.accentText, t.bad);
    if (radio.basebandRecording()) status.addLeft(fmt("REC IQ %.0f s", radio.basebandSeconds()), t.accentText, t.bad);
    if (radio.tsRecording()) status.addLeft(fmt("REC TS %.1f MB", radio.tsRecordedMegabytes()), t.accentText, t.bad);
    if (surveyNext > 0) status.addLeft("SURVEY " + formatShort(surveyDials[surveyIndex]), t.accentText, t.warn);
    if (radio.replaying()) status.addLeft(fmt("REPLAY %.1f s", radio.replayPosition()), t.accentText, t.warn);
    if (scanKind != ScanOff)
        status.addLeft(scanKind == ScanBand ? "scanning band (n stops)"
                       : scanKind == ScanTv ? fmt("scanning TV channels, %.0f found (n stops)", static_cast<double>(tvFound.size()))
                                            : "scanning memories (N stops)",
                       t.accentText, t.warn);
    status.addRight("F1 help  Enter freq  d decoder  M memory  b lists  q quit");
    syncToneBars();
}

// --------------------------------------------------------------------- Ui --

Ui::Ui(Radio& radio, const Options& options, Store& store) : impl_(new Impl(radio, options, store)) { impl_->build(); }
Ui::~Ui() {
    if (impl_ && impl_->varaFileThread.joinable()) impl_->varaFileThread.join();
}

gfx::ui::App& Ui::app() { return impl_->app; }
void Ui::tick() { impl_->update(); }

int Ui::run() {
    {
        std::string text, ignored;
        if (Store::readConfigFile("clock.txt", text, ignored)) impl_->clock.load(text);
    }
    if (impl_->store.get("share") == "1") impl_->toggleShare();  // (shared when last closed: shared again)
    terminal::Session session;
    if (impl_->options.mouse) session.enableMouse(true);
    impl_->app.run(session, 30, [this]() { impl_->update(); });
    if (impl_->gnssBiasBefore >= 0) impl_->stopGnss();  // (quit while GNSS runs: the same as stopping it)
    if (impl_->share) impl_->share->stop();
    impl_->savePictureIfAny();  // a picture still on screen
    impl_->saveState();
    {
        std::string ignored;  // (nothing useful to do with an error at exit)
        Store::writeConfigFile("clock.txt", impl_->clock.save(), ignored);
    }
    return 0;
}

}  // namespace app
