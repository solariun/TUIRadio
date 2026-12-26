# TUIRadio - a terminal software-defined radio receiver in C++11.
# SPDX-License-Identifier: GPL-3.0-or-later
#
# The program is built from reusable static libraries (each usable on its
# own; see the README.md in each src/ directory):
#
#   build/lib/libtuiradio-usb.a       src/usb               USB without libusb (usbfs / IOKit)
#   build/lib/libtuiradio-rtlsdr.a    src/rtlsdr            RTL-SDR driver (needs -usb)
#   build/lib/libtuiradio-hackrf.a    src/hackrf            HackRF driver (needs -usb)
#   build/lib/libtuiradio-msisdr.a    src/msisdr            MSi2500/MSi001 driver (needs -usb)
#   build/lib/libtuiradio-dsp.a       src/dsp               demodulators, RDS, spectrum, demo band
#   build/lib/libtuiradio-decoders.a  src/decoders          CW, RTTY, PSK, NAVTEX, DSC, Hell (+ encoders)
#   build/lib/libtuiradio-gnss.a      src/gnss              GPS L1 C/A receiver: acquisition, tracking, LNAV, PVT, sky simulator
#   build/lib/libtuiradio-audio.a     src/audio             sound out (AudioQueue / ALSA / pipe)
#   build/lib/libtuiradio-icom.a      src/icom              ICOM transceivers: CI-V, network remote, USB serial + sound in
#   build/lib/libspeedx.a             external/SpeedX       SpeedX's PHY, link formats, streaming receiver (MIT)
#   build/lib/libmtx.a                external/MTX          MTX's multi-tone modem, streaming receiver, link framing (MIT)
#
#   make                 bin/tuiradio (static on Linux; OS libraries only on macOS)
#   make libs            only the libraries
#   make examples        bin/example-* (small programs using one or two libraries)
#   make tools           bin/rtl-probe, bin/hackrf-probe, bin/msi-probe, bin/mapgen (the world map's maker),
#                        bin/dvbt2-testfile (a DVB-T2 multiplex as an IQ file, to try the decoder)
#   make screenshots     docs/img/*.png, the README's pictures (demo band, offscreen)
#   make test            build and run every test
#   make install         libraries + headers into $(PREFIX) (default /usr/local), VARA data in share/tuiradio
#   make check-static    show what bin/tuiradio links against
#   make delivery        release binaries in delivery/ (-O3, stripped, static; spec D60; ./env.sh first)
#   make clean
#
# Variables: GRAPHICX=path (default external/Graphicx), SPEEDX=path (default
# external/SpeedX), MTX=path (default external/MTX), STATIC=0 (Linux:
# dynamic), PREFIX=..., CXX=..., OPT=-O2, B=build (objects), BIN=bin (tuiradio),
# TARGET_OS=Darwin|Linux, HOSTCXX=c++ (generators), DELIVERY_TARGETS=..., UPDATE=0 (do not fetch / update the git
# submodules first, which every make does by default)

# Submodules: `make` fetches / updates them (recursively) first; `make UPDATE=0` leaves them alone.
UPDATE ?= 1
ifeq ($(UPDATE),1)
ifneq ($(wildcard .git),)
$(info submodules: git submodule sync / update --init --recursive (make UPDATE=0 skips))
SUBMODULES_UPDATED := $(shell git submodule sync --recursive >/dev/null 2>&1; git submodule update --init --recursive >/dev/null 2>&1 || echo "warning: git submodule update failed (offline?); building with the submodules as they are; UPDATE=0 skips this" >&2)
endif
endif

CXX      ?= c++
HOSTCXX  ?= c++
AR       ?= ar
B        ?= build
BIN      ?= bin
GRAPHICX ?= external/Graphicx
SPEEDX   ?= external/SpeedX
MTX      ?= external/MTX
STATIC   ?= 1
PREFIX   ?= /usr/local
OPT      ?= -O2
CXXFLAGS ?=
CXXFLAGS += $(OPT) -std=c++11 -Wall -Wextra -Wpedantic -MMD -MP -Isrc -I$(GRAPHICX)/include -isystem $(GRAPHICX)/third_party -I$(SPEEDX)/src -I$(MTX)/src -pthread

UNAME := $(shell uname -s)
TARGET_OS ?= $(UNAME)
ifeq ($(TARGET_OS),Darwin)
  SYSLIBS := -framework IOKit -framework CoreFoundation -framework AudioToolbox -framework CoreAudio
else
  ifeq ($(STATIC),1)
    LDFLAGS += -static
  endif
  SYSLIBS := -pthread
endif

ifeq ($(wildcard $(SPEEDX)/src/speedx/Ofdm.h),)
  $(error SpeedX not found at $(SPEEDX): run "git submodule update --init" (or set SPEEDX=path))
endif
ifeq ($(wildcard $(MTX)/src/mtx/modem.hpp),)
  $(error MTX not found at $(MTX): run "git submodule update --init" (or set MTX=path))
endif
ifeq ($(wildcard $(GRAPHICX)/include/graphicx/widgets.h),)
  $(error Graphicx not found at $(GRAPHICX): run "git submodule update --init" (or set GRAPHICX=path))
endif

obj = $(patsubst %.cpp,$(B)/%.o,$(subst $(GRAPHICX)/,gfx/,$(1)))

USB_SRCS      := $(wildcard src/usb/*.cpp)
RTLSDR_SRCS   := $(wildcard src/rtlsdr/*.cpp)
HACKRF_SRCS   := $(wildcard src/hackrf/*.cpp)
MSISDR_SRCS   := $(wildcard src/msisdr/*.cpp)
DSP_SRCS      := $(wildcard src/dsp/*.cpp)
DECODERS_SRCS := $(wildcard src/decoders/*.cpp) $(wildcard src/decoders/ax25/*.cpp) $(wildcard src/decoders/vara/*.cpp) $(wildcard src/modem/*.cpp)
AUDIO_SRCS    := $(wildcard src/audio/*.cpp)
SDRC_SRCS     := $(wildcard src/sdrconnect/*.cpp)
CODECS_SRCS   := $(wildcard src/codecs/*.cpp)
ICOM_SRCS     := $(wildcard src/icom/*.cpp)
DTV_SRCS      := $(wildcard src/dtv/*.cpp)
GNSS_SRCS     := $(wildcard src/gnss/*.cpp)
APP_SRCS      := $(wildcard src/app/*.cpp)
GFX_SRCS      := $(wildcard $(GRAPHICX)/src/*.cpp)
# SpeedX (MIT, the submodule external/SpeedX): its physical layer, the link's
# message formats and the streaming receiver, for the SpeedX decoder.
SPEEDX_SRCS   := $(wildcard $(SPEEDX)/src/speedx/*.cpp) $(SPEEDX)/src/link/Engine.cpp $(SPEEDX)/src/link/Ladder.cpp $(SPEEDX)/src/link/Auth.cpp \
                 $(SPEEDX)/src/link/Phy.cpp $(SPEEDX)/src/live/StreamReceiver.cpp
# MTX (MIT, the submodule external/MTX): the modem, its streaming receiver and
# link framing (src/mtx: no I/O, no threads), for the MTX decoder.
MTX_SRCS      := $(wildcard $(MTX)/src/mtx/*.cpp)

# The band plans (D37), built into the program by tools/embed.cpp.
BANDPLAN_JSON := $(sort $(wildcard bandplans/*.json))
GEN_BANDPLANS := $(B)/gen/BandPlanData.cpp
# The world map (Natural Earth 1:50m, public domain; tools/mapgen.cpp made it),
# built into the program the same way.
WORLDMAP      := data/maps/world-50m.bin
GEN_WORLDMAP  := $(B)/gen/WorldMapData.cpp
# JS8Call's JSC dictionary (data/js8; tools/js8-jsc-extract.py made it from
# JS8Call's sources), built into libtuiradio-decoders for Js8Message.cpp.
JS8_JSC       := data/js8/jsc_words.txt data/js8/jsc_index.txt
GEN_JS8_JSC   := $(B)/gen/Js8JscData.cpp
APP_OBJS      := $(call obj,$(APP_SRCS)) $(B)/gen/BandPlanData.o $(B)/gen/WorldMapData.o
APP_LIB_OBJS  := $(filter-out $(B)/src/app/main.o,$(APP_OBJS))

LIB_USB      := $(B)/lib/libtuiradio-usb.a
LIB_RTLSDR   := $(B)/lib/libtuiradio-rtlsdr.a
LIB_HACKRF   := $(B)/lib/libtuiradio-hackrf.a
LIB_MSISDR   := $(B)/lib/libtuiradio-msisdr.a
LIB_DSP      := $(B)/lib/libtuiradio-dsp.a
LIB_DECODERS := $(B)/lib/libtuiradio-decoders.a
LIB_AUDIO    := $(B)/lib/libtuiradio-audio.a
LIB_SDRC     := $(B)/lib/libtuiradio-sdrconnect.a
LIB_CODECS   := $(B)/lib/libtuiradio-codecs.a
LIB_ICOM     := $(B)/lib/libtuiradio-icom.a
LIB_DTV      := $(B)/lib/libtuiradio-dtv.a
LIB_GNSS     := $(B)/lib/libtuiradio-gnss.a
LIB_GFX      := $(B)/lib/libgraphicx.a
LIB_SPEEDX   := $(B)/lib/libspeedx.a
LIB_MTX      := $(B)/lib/libmtx.a
LIBS         := $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_DSP) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_AUDIO) $(LIB_SDRC) $(LIB_ICOM)

TESTS    := $(patsubst tests/%.cpp,bin/%,$(wildcard tests/test_*.cpp))
EXAMPLES := $(patsubst examples/%.cpp,bin/example-%,$(wildcard examples/*.cpp))

.PHONY: all libs examples tools test install clean check-static check-no-render screenshots delivery

all: $(BIN)/tuiradio

libs: $(LIBS)

$(LIB_USB): $(call obj,$(USB_SRCS))
$(LIB_RTLSDR): $(call obj,$(RTLSDR_SRCS))
$(LIB_HACKRF): $(call obj,$(HACKRF_SRCS))
$(LIB_MSISDR): $(call obj,$(MSISDR_SRCS))
$(LIB_DSP): $(call obj,$(DSP_SRCS))
$(LIB_DECODERS): $(call obj,$(DECODERS_SRCS)) $(B)/gen/Js8JscData.o
$(LIB_AUDIO): $(call obj,$(AUDIO_SRCS))
$(LIB_SDRC): $(call obj,$(SDRC_SRCS))
$(LIB_CODECS): $(call obj,$(CODECS_SRCS))
$(LIB_ICOM): $(call obj,$(ICOM_SRCS))
$(LIB_DTV): $(call obj,$(DTV_SRCS))
$(LIB_GNSS): $(call obj,$(GNSS_SRCS))
$(LIB_GFX): $(call obj,$(GFX_SRCS))
$(LIB_SPEEDX): $(call obj,$(SPEEDX_SRCS))
$(LIB_MTX): $(call obj,$(MTX_SRCS))
$(B)/lib/%.a:
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $^

# Link order: users before what they use (decoders need dsp's FFT and the
# codecs: DAB+ and DRM AAC, DAB MP2).
$(BIN)/tuiradio: $(APP_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p $(BIN)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

examples: $(EXAMPLES)

bin/example-%: $(B)/examples/%.o $(LIBS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $< $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_AUDIO) $(LIB_ICOM) $(SYSLIBS) -o $@

tools: bin/rtl-probe bin/hackrf-probe bin/msi-probe bin/mapgen bin/dvbt2-testfile bin/gnss-probe

bin/rtl-probe: $(B)/tools/rtl-probe.o $(LIB_RTLSDR) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The interface test runs the whole program's screen offscreen (Graphicx
# TestScreen): it links the app (without main.o) and every library.
bin/test_ui_layout: $(B)/tests/test_ui_layout.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The security test feeds hostile files, peers and text to the app's own
# code (Store, Source, SafeText, Options): it links the app too.
bin/test_security_app: $(B)/tests/test_security_app.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The files the app needs inside it (band plans), as a generated source.
bin/embed: tools/embed.cpp
	@mkdir -p bin
	$(HOSTCXX) -std=c++11 -O2 -Wall -Wextra $< -o $@

$(GEN_BANDPLANS): bin/embed $(BANDPLAN_JSON)
	@mkdir -p $(B)/gen
	bin/embed app/BandPlan.h kBandPlanFiles $(BANDPLAN_JSON) > $@.tmp && mv $@.tmp $@

$(B)/gen/BandPlanData.o: $(GEN_BANDPLANS)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(GEN_WORLDMAP): bin/embed $(WORLDMAP)
	@mkdir -p $(B)/gen
	bin/embed app/WorldMap.h kWorldMapFiles $(WORLDMAP) > $@.tmp && mv $@.tmp $@

$(B)/gen/WorldMapData.o: $(GEN_WORLDMAP)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# The JSC dictionary's tables (src/decoders/Js8JscData.h; data/js8/README.md).
bin/js8-jscgen: tools/js8-jscgen.cpp
	@mkdir -p bin
	$(HOSTCXX) -std=c++11 -O2 -Wall -Wextra $< -o $@

$(GEN_JS8_JSC): bin/js8-jscgen $(JS8_JSC)
	@mkdir -p $(B)/gen
	bin/js8-jscgen $(JS8_JSC) > $@.tmp && mv $@.tmp $@

$(B)/gen/Js8JscData.o: $(GEN_JS8_JSC)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# The world map's maker (run by hand on Natural Earth's GeoJSON; data/maps/README.md).
bin/mapgen: tools/mapgen.cpp
	@mkdir -p bin
	$(HOSTCXX) -std=c++11 -O2 -Wall -Wextra $< -o $@

# Codec 2's codebook generator (run by hand on codec2's src/codebook;
# data/codec2/README.md).
bin/codec2-cbgen: tools/codec2-cbgen.cpp
	@mkdir -p bin
	$(HOSTCXX) -std=c++11 -O2 -Wall -Wextra $< -o $@

# The file readers (JSON, band plans, bookmarks): app code, no screen.
bin/test_files: $(B)/tests/test_files.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The satellites' orbits and the globe (D77): app code, no radio.
bin/test_orbits: $(B)/tests/test_orbits.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# WorldView alone and the three screens with a world map (app without main.o).
bin/test_worldview: $(B)/tests/test_worldview.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The Observatory (D76): its tour, what it keeps, its screen offscreen.
bin/test_observatory: $(B)/tests/test_observatory.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The signal decoders' panel (D78): grids and bytes, offscreen.
bin/test_signal_panel: $(B)/tests/test_signal_panel.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The network server (rtl_tcp, discovery) against TUIRadio's own rtl_tcp client.
bin/test_icom: $(B)/tests/test_icom.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The decoders at 2.048 and 20 MS/s through the whole Radio: links the app.
bin/test_rates: $(B)/tests/test_rates.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_decoder_input: $(B)/tests/test_decoder_input.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# GNSS in the application (the screen, NMEA out): links the app like the above.
bin/test_gnss_app: $(B)/tests/test_gnss_app.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_server: $(B)/tests/test_server.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_tvbadge: $(B)/tests/test_tvbadge.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The emergency panel (D61): its logic and the interface.
bin/test_emergency: $(B)/tests/test_emergency.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The tone waterfall (D58): its rows, the decodes' colours, the interface.
bin/test_tone_waterfall: $(B)/tests/test_tone_waterfall.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_datvtv: $(B)/tests/test_datvtv.o $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_AUDIO)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# A DVB-T2 multiplex with sound as a raw IQ file (no antenna needed; docs/DVB-T2.md).
bin/dvbt2-testfile: $(B)/tools/dvbt2-testfile.o $(LIB_DTV) $(LIB_DSP)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/hackrf-probe: $(B)/tools/hackrf-probe.o $(LIB_HACKRF) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# GPS at the antenna (spec §6q.7, phase 0): record from a HackRF, search every PRN with long integration.
bin/gnss-probe: $(B)/tools/gnss-probe.o $(LIB_GNSS) $(LIB_DSP) $(LIB_HACKRF) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/msi-probe: $(B)/tools/msi-probe.o $(LIB_MSISDR) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The README's pictures: the real interface offscreen on the demo band.
bin/screenshots: $(B)/tools/screenshots.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

screenshots: bin/screenshots bin/test_observatory bin/test_signal_panel
	@mkdir -p docs/img
	bin/screenshots docs/img
	bin/test_observatory docs/img/observatory.png | grep picture
	bin/test_signal_panel docs/img | grep docs/img

# The receiver-link test runs the Radio against a simulated stick: it links
# the app too.
bin/test_reconnect: $(B)/tests/test_reconnect.o $(APP_LIB_OBJS) $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_RTLSDR) $(LIB_HACKRF) $(LIB_MSISDR) $(LIB_USB) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

# The driver tests drive the RTL-SDR and HackRF drivers against simulated
# hardware.
bin/test_rtlsdr: $(B)/tests/test_rtlsdr.o $(LIB_RTLSDR) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_hackrf: $(B)/tests/test_hackrf.o $(LIB_HACKRF) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_msisdr: $(B)/tests/test_msisdr.o $(LIB_MSISDR) $(LIB_USB)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

bin/test_%: $(B)/tests/test_%.o $(LIB_DECODERS) $(LIB_GNSS) $(LIB_DTV) $(LIB_SPEEDX) $(LIB_MTX) $(LIB_CODECS) $(LIB_DSP) $(LIB_SDRC) $(LIB_AUDIO) $(LIB_ICOM)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(SYSLIBS) -o $@

test: $(TESTS) check-no-render
	@set -e; for t in $(TESTS); do echo "== $$t"; ./$$t | tail -3; done

# TUIRadio draws nothing itself: every pixel and cell comes from Graphicx
# widgets.  This fails if src/app paints (Painter, Canvas, Surface,
# DotCanvas), defines its own widget, or places things by hand.
check-no-render:
	@if grep -nE '\b(Painter|Canvas|Surface|DotCanvas)\b|: *public +(gfx::ui::)?Widget\b|[^a-zA-Z_.]rect\(|onDrawBackground|onDrawOverlay|onLayout' src/app/*.cpp src/app/*.h; then \
	  echo "check-no-render: drawing or layout code in src/app (use Graphicx widgets and layouts)"; exit 1; \
	else echo "check-no-render: src/app has no drawing code"; fi

$(B)/gfx/%.o: $(GRAPHICX)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(B)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

install: $(LIBS)
	mkdir -p $(PREFIX)/lib $(PREFIX)/include/tuiradio
	cp $(LIBS) $(PREFIX)/lib/
	for d in usb rtlsdr hackrf msisdr dsp decoders decoders/vara codecs audio sdrconnect icom dtv; do \
	  mkdir -p $(PREFIX)/include/tuiradio/$$d; cp src/$$d/*.h $(PREFIX)/include/tuiradio/$$d/; done
	mkdir -p $(PREFIX)/share/tuiradio/vara
	cp data/vara/*.flac $(PREFIX)/share/tuiradio/vara/

check-static: $(BIN)/tuiradio
ifeq ($(TARGET_OS),Darwin)
	@echo "macOS cannot link libSystem statically; only OS libraries may appear here:"
	otool -L $(BIN)/tuiradio
else
	file $(BIN)/tuiradio
	-ldd $(BIN)/tuiradio
endif

# Release binaries (spec D60, §1.3): -O3 -DNDEBUG, no -g, stripped, checked
# static, one folder per target under $(DELIVERY)/build; ./env.sh installs the
# compilers.  CXXFLAGS / LDFLAGS from the environment are cleared for it.  CI (.github/workflows/release.yml) runs the same target.
DELIVERY     ?= delivery
DELIVERY_OPT := -O3 -DNDEBUG
MACOS_MIN    ?= 11.0
HOST_ARCH    := $(shell uname -m)
ifeq ($(UNAME),Darwin)
  DELIVERY_TARGETS ?= macos-universal linux-x86_64 linux-arm64
  CXX_LINUX_x86_64 ?= toolchains/x86_64-unknown-linux-gnu/bin/x86_64-unknown-linux-gnu-g++
  CXX_LINUX_arm64  ?= toolchains/aarch64-unknown-linux-gnu/bin/aarch64-unknown-linux-gnu-g++
else ifeq ($(HOST_ARCH),x86_64)
  DELIVERY_TARGETS ?= linux-x86_64 linux-arm64
  CXX_LINUX_x86_64 ?= g++
  CXX_LINUX_arm64  ?= aarch64-linux-gnu-g++
else
  DELIVERY_TARGETS ?= linux-x86_64 linux-arm64
  CXX_LINUX_x86_64 ?= x86_64-linux-gnu-g++
  CXX_LINUX_arm64  ?= g++
endif
DELIVERY_HOST_TOOLS := bin/embed bin/js8-jscgen

delivery: $(addprefix delivery-,$(DELIVERY_TARGETS))
	cd $(DELIVERY) && shasum -a 256 $(addprefix tuiradio-,$(DELIVERY_TARGETS)) > SHA256SUMS
	@cat $(DELIVERY)/SHA256SUMS

delivery-macos-arm64 delivery-macos-x86_64: delivery-macos-%: $(DELIVERY_HOST_TOOLS)
	@test "$(UNAME)" = Darwin || { echo "delivery-macos-$*: needs a Mac (Apple clang and SDK)"; exit 1; }
	CXXFLAGS= LDFLAGS= $(MAKE) UPDATE=0 TARGET_OS=Darwin CXX="c++ -arch $*" OPT="$(DELIVERY_OPT) -mmacosx-version-min=$(MACOS_MIN)" \
	  B=$(DELIVERY)/build/macos-$* BIN=$(DELIVERY)/build/macos-$* $(DELIVERY)/build/macos-$*/tuiradio
	strip -o $(DELIVERY)/tuiradio-macos-$* $(DELIVERY)/build/macos-$*/tuiradio
	codesign --force --sign - $(DELIVERY)/tuiradio-macos-$*
	@if otool -L $(DELIVERY)/tuiradio-macos-$* | tail -n +2 | grep -vE '^[[:space:]]+(/usr/lib/|/System/)'; then \
	  echo "delivery-macos-$*: links a library outside the OS (D6)"; exit 1; \
	else echo "delivery-macos-$*: OS libraries only"; fi

delivery-macos-universal: delivery-macos-arm64 delivery-macos-x86_64
	lipo -create -output $(DELIVERY)/tuiradio-macos-universal $(DELIVERY)/tuiradio-macos-arm64 $(DELIVERY)/tuiradio-macos-x86_64
	lipo -info $(DELIVERY)/tuiradio-macos-universal
	codesign --verify $(DELIVERY)/tuiradio-macos-universal

delivery-linux-x86_64 delivery-linux-arm64: delivery-linux-%: $(DELIVERY_HOST_TOOLS)
	@command -v $(firstword $(CXX_LINUX_$*)) >/dev/null || { echo "delivery-linux-$*: $(CXX_LINUX_$*) not found: run ./env.sh"; exit 1; }
	CXXFLAGS= LDFLAGS= $(MAKE) UPDATE=0 TARGET_OS=Linux STATIC=1 CXX="$(CXX_LINUX_$*)" AR="$(patsubst %g++,%ar,$(firstword $(CXX_LINUX_$*)))" OPT="$(DELIVERY_OPT)" \
	  B=$(DELIVERY)/build/linux-$* BIN=$(DELIVERY)/build/linux-$* $(DELIVERY)/build/linux-$*/tuiradio
	$(patsubst %g++,%strip,$(firstword $(CXX_LINUX_$*))) -o $(DELIVERY)/tuiradio-linux-$* $(DELIVERY)/build/linux-$*/tuiradio
	@file $(DELIVERY)/tuiradio-linux-$*
	@file $(DELIVERY)/tuiradio-linux-$* | grep -q 'statically linked' || { echo "delivery-linux-$*: not statically linked (D6)"; exit 1; }

clean:
	rm -rf build bin $(DELIVERY)

-include $(shell find $(B) -name '*.d' 2>/dev/null)
