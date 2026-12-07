// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/Civ.h
//  Layer:  Library libtuiradio-icom (public header)
//
//  What this file does
//  -------------------
//  ICOM's CI-V control protocol: the frames every ICOM transceiver speaks on
//  its USB serial port, its remote jack and inside its network stream.
//
//      FE FE <to> <from> <command> [sub-command] [data...] FD
//
//  The controller (TUIRadio) is E0; each model has a default address (IC-7300
//  94, IC-705 A4, IC-9700 A2, ...; 00 reaches any).  Frequencies are BCD,
//  least significant pair first (5 bytes: 1 Hz .. 1 GHz); meters are BCD,
//  most significant first (0000 .. 0255).
//
//      std::vector<unsigned char> f = icom::civFrame(0x94, icom::kController, 0x05, icom::freqToBcd(14.074e6));
//      icom::CivParser p;  std::vector<icom::CivFrame> got;  p.feed(bytes, n, got);
//
//  How it fits in
//  --------------
//  Pure (no I/O).  IcomLan carries the frames over the network, the serial
//  port over USB; the app's IcomSource builds and reads them.  Tests:
//  tests/test_icom.cpp.
// ============================================================================
#ifndef TUIRADIO_ICOM_CIV_H
#define TUIRADIO_ICOM_CIV_H

#include <cstddef>
#include <string>
#include <vector>

namespace icom {

const unsigned char kController = 0xE0;  // TUIRadio's own address
const unsigned char kAnyRadio = 0x00;    // a broadcast: whichever radio answers

// CI-V commands used here.
enum Command : unsigned char {
    CmdFreqTransceive = 0x00,  // the radio's dial changed (sent unasked, "CI-V transceive")
    CmdModeTransceive = 0x01,
    CmdReadFreq = 0x03,
    CmdReadMode = 0x04,
    CmdSetFreq = 0x05,
    CmdSetMode = 0x06,
    CmdLevel = 0x14,           // 0x14 0x01 AF, 0x14 0x02 RF gain
    CmdMeter = 0x15,           // 0x15 0x02 S-meter
    CmdPreampAgc = 0x16,
    CmdReadId = 0x19,          // 0x19 0x00: the radio's address
    CmdTuner = 0x1C,           // 0x1C 0x01: the ATU (00 off, 01 on, 02 tune now / tuning)
    CmdScope = 0x27,           // 0x27 0x00 waveform; 0x10 scope on, 0x11 data output, 0x14 mode, 0x15 span
    CmdNg = 0xFA,
    CmdOk = 0xFB,
};

// Operating modes (CmdSetMode / CmdReadMode).
enum Mode : unsigned char {
    ModeLsb = 0x00, ModeUsb = 0x01, ModeAm = 0x02, ModeCw = 0x03, ModeRtty = 0x04, ModeFm = 0x05,
    ModeWfm = 0x06, ModeCwR = 0x07, ModeRttyR = 0x08, ModeDv = 0x17,
};
const char* modeName(unsigned char mode);  // "USB", ... ("?" if unknown)

struct CivFrame {
    unsigned char to, from, cmd;
    std::vector<unsigned char> data;  // after the command (sub-command first, if any)
};

// FE FE to from cmd data FD.
std::vector<unsigned char> civFrame(unsigned char to, unsigned char from, unsigned char cmd,
                                    const std::vector<unsigned char>& data = std::vector<unsigned char>());

// Frames out of a byte stream (FE FE ... FD), across reads.  A collision
// (FC) or a frame longer than 512 bytes is dropped; bytes before FE FE are
// skipped.
class CivParser {
public:
    void feed(const unsigned char* bytes, std::size_t n, std::vector<CivFrame>& out);
    void clear() { buf_.clear(); }

private:
    std::vector<unsigned char> buf_;
};

// A frequency as BCD, least significant pair first (5 bytes up to 9.99 GHz,
// 6 for the IC-905's 10 GHz band).  Negative or NaN: 0.
std::vector<unsigned char> freqToBcd(double hz, int bytes = 5);
// The reverse; false if a nibble is not 0-9 or n is 0 or over 6.
bool bcdToFreq(const unsigned char* bcd, std::size_t n, double& hz);
// A meter / level: BCD, most significant pair first (00 02 55 -> 255); -1 if not BCD.
int bcdToInt(const unsigned char* bcd, std::size_t n);
// 0 .. 255 as two BCD bytes, most significant first (levels: 0x14 commands).
std::vector<unsigned char> intToBcd2(int v);

// The S-meter reading (0 .. 255: S0 at 0, S9 at 120, S9+60 dB at 241) in
// dBm (S9 = -73 dBm, 6 dB per S unit below it).
double meterToDbm(int reading);
// The SWR meter (15 12, 0000-0255) as an SWR: 0 = 1.0, 48 = 1.5, 80 = 2.0,
// 120 = 3.0 (ICOM's CI-V reference), straight lines between, and on beyond
// 120 at the last slope (a reading past 3 is "high", not exact).
double meterToSwr(int reading);

// A model by its default CI-V address ("IC-7300"; "" if not known), its
// highest receive frequency (Hz; 0 if not known) and whether it has a
// network (LAN / Wi-Fi) remote of its own.
struct Model {
    unsigned char address;
    const char* name;
    double maxHz;
    bool network;
};
const Model* modelByAddress(unsigned char address);
const Model* modelByName(const std::string& name);  // "IC-705" (case and the dash ignored)
const std::vector<Model>& models();

}  // namespace icom

#endif
