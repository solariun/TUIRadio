// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Ble.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  Bluetooth Low Energy advertising (Kind::Ble): the packets every beacon,
//  sensor, watch and phone sends unasked on 2402, 2426 or 2480 MHz, checked
//  with their CRC-24 and tallied by packet type, maker and service:
//
//      dec::BleDecoder b;
//      b.processIq(iq, n, 4e6, 2402e6, 2402e6);
//      b.view()->makers;      // "Apple" 812, "Microsoft" 90 ...
//
//  Drones that broadcast an open Remote ID (ASTM F3411 / EN 4709-002, meant
//  for everybody around) are listed with their position.
//
//  Who sends, and every packet as it came (D78):
//
//      b.view()->devices;     // address, maker, name, level, last heard
//      std::vector<dec::BlePacket> p;
//      b.takePackets(p);      // the bytes, header first, since the last call
//
//  Privacy: both live in memory only, bounded, and go with the decoder (a
//  device after kDeviceKeep seconds of silence); takeText(), which programs
//  log, never holds an address or a name.  How many senders are around is
//  estimated apart, from a bitmap of hashes forgotten every minute.
//
//  Tuning: the dial near one of the three channels (IQ, 4 MS/s).
//
//  How it works
//  ------------
//  FM discriminator, one bit = 4 samples; the 32-bit access address of
//  advertising is looked for at every sample with a few wrong bits allowed;
//  then the header and the payload are de-whitened (x^7 + x^4 + 1 from the
//  channel's number) and the CRC decides.  After the method of the BLE
//  receiver in esp32-space-observatory by Keven Crick (GPL-3.0).
// ============================================================================
#ifndef TUIRADIO_DECODERS_BLE_H
#define TUIRADIO_DECODERS_BLE_H

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "Decoder.h"

namespace dec {

const int kBlePduTypes = 8;
const char* blePduName(int type);  // "ADV_IND" ...; "" outside 0..7
std::string bleMaker(int companyId);      // "Apple", "company 0x1234"
std::string bleService(int uuid16);       // "Heart Rate", "service 0x1234"
double bleChannelNear(double hz);         // 2402, 2426 or 2480 MHz
int bleChannelNumber(double hz);          // 37, 38, 39 (the nearest)

struct BleDrone {
    BleDrone() : lat(0), lon(0), altitudeM(0), speedMs(0), courseDeg(0), hasPosition(false), airborne(false), lastSeen(0) {}
    std::string id;  // the serial number it broadcasts for this purpose
    double lat, lon, altitudeM, speedMs, courseDeg;
    bool hasPosition, airborne;
    double lastSeen;
};

// One sender.  A phone's address changes every quarter of an hour or so:
// then it is another line.
struct BleDevice {
    BleDevice() : address(0), random(false), lastType(0), levelDb(-120), packets(0), firstSeen(0), lastSeen(0) {}
    uint64_t address;                  // 48 bits, as written: the most significant byte first
    bool random;                       // not a registered (public) address
    int lastType;                      // PDU type of its last packet
    std::string maker, service, name;  // as it says itself ("" = not said); name is safe to show
    double levelDb;                    // smoothed, dB below full scale
    unsigned long long packets;
    double firstSeen, lastSeen;        // Unix seconds
};
std::string bleAddressText(uint64_t address);  // "C0:11:22:33:44:55"
// "public", "static", "private" (changes, its owner's devices can resolve
// it) or "one-time" (changes, nobody can).
const char* bleAddressKind(uint64_t address, bool random);

// One packet with a good checksum: the PDU without whitening and checksum.
struct BlePacket {
    BlePacket() : time(0), channel(37), levelDb(-120), address(0) {}
    double time;                       // Unix seconds
    int channel;
    double levelDb;
    uint64_t address;                  // the sender's, 0 = not in it (ADV_EXT_IND)
    std::vector<unsigned char> bytes;  // the two header bytes, then the payload
};

struct BleView {
    BleView() : serial(0), channel(37), packets(0), badCrc(0), perSecond(0), senders(0), rssiDb(-120), last(0) {
        for (int i = 0; i < kBlePduTypes; ++i) types[i] = 0;
    }
    unsigned long long serial;
    int channel;
    unsigned long long packets, badCrc;
    double perSecond;                  // smoothed
    int senders;                       // different ones in the last minute (estimated)
    double rssiDb;                     // of the last packet, dB below full scale
    double last;                       // Unix seconds
    unsigned long long types[kBlePduTypes];
    std::map<std::string, unsigned long long> makers, services;
    std::vector<float> levels;         // the last packets' levels, dB, oldest first
    std::vector<float> trace;          // the last packet's first bits, kHz
    std::map<std::string, BleDrone> drones;
    std::vector<BleDevice> devices;    // first heard first
    static const std::size_t kMaxNames = 256, kMaxLevels = 240, kMaxDrones = 64, kMaxDevices = 256, kTraceBits = 64;
};

// CRC-24 of advertising over the PDU's bytes, as a 24-bit number.
uint32_t bleCrc(const unsigned char* p, std::size_t n);
// Whitening on or off, in place; `channel` 37..39.
void bleWhiten(unsigned char* p, std::size_t n, int channel);

class BleDecoder : public Decoder {
public:
    BleDecoder();
    Kind kind() const { return Kind::Ble; }
    void reset();
    void process(const float* audio, std::size_t n, double rate);  // (audio is ignored)
    void takeText(std::string& out);
    Status status() const;
    double audioCenterHz() const { return 0; }
    bool wantsIq() const { return true; }
    void processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz);
    void setTimestamp(double unixSeconds) { timestamp_ = unixSeconds; }

    std::shared_ptr<const BleView> view() const;  // any thread
    // The packets since the last call, oldest first; at most kMaxWaiting
    // wait (the oldest go).  Any thread.
    void takePackets(std::vector<BlePacket>& out);
    static const std::size_t kMaxWaiting = 512;

private:
    bool packet(std::size_t at);     // from the first bit after the address
    void read(const unsigned char* pdu, int length);
    BleDevice& device(uint64_t address, bool random);
    void remoteId(const unsigned char* p, int n);
    void publish();

    double timestamp_, rateStart_, minuteStart_;
    unsigned rateCount_;
    int channel_;
    bool rateOk_;
    std::complex<float> last_;
    std::vector<float> fm_, power_;  // discriminator (rad a sample), |x|^2
    std::vector<unsigned char> seen_;  // the bitmap of the current minute
    uint32_t seed_;
    uint32_t droneSeed_;             // the same all session: a drone keeps its place
    std::string droneId_;            // of the packet being read
    BleView work_;
    mutable std::mutex mutex_;
    std::shared_ptr<const BleView> view_;
    std::string text_;
    std::deque<BlePacket> waiting_;  // mutex_
};

}  // namespace dec

#endif
