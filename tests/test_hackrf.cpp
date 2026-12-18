// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_hackrf.cpp
//
//  What this file does
//  -------------------
//  Tests the HackRF driver (src/hackrf) without a board: FakeBoard is a
//  usb::Device that answers the firmware's vendor requests and records
//  what it was sent, so each request's number, value, index and payload
//  is checked against libhackrf's protocol.
//
//  Contributing
//  ------------
//  Request numbers here are written out on purpose (not taken from the
//  driver): the test is the second, independent copy of the protocol.
// ============================================================================
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hackrf/HackRf.h"

namespace {

int g_pass = 0, g_fail = 0;

void check(bool ok, const std::string& what) {
    if (ok) ++g_pass;
    else {
        ++g_fail;
        std::printf("FAIL  %s\n", what.c_str());
    }
}

struct Sent {
    std::uint16_t value, index;
    std::vector<std::uint8_t> data;
};

// What the board was sent: outlives the board (HackRf destroys it on close).
struct Log {
    std::map<int, Sent> last;   // request -> its last call
    std::map<int, int> count;
    bool refuseGain;
    bool streaming;
    usb::BulkCallback stream;  // the driver's sample callback, to feed samples
    std::vector<std::pair<int, int> > order;  // (request, value) in the order sent
    Log() : refuseGain(false), streaming(false) {}
};

class FakeBoard : public usb::Device {
public:
    explicit FakeBoard(Log& log)
        : last(log.last), count(log.count), refuseGain(log.refuseGain), streaming(log.streaming), stream(log.stream),
          order(log.order) {}
    std::map<int, Sent>& last;
    std::map<int, int>& count;
    bool& refuseGain;
    bool& streaming;
    usb::BulkCallback& stream;
    std::vector<std::pair<int, int> >& order;

    int control(std::uint8_t type, std::uint8_t request, std::uint16_t value, std::uint16_t index, std::uint8_t* data,
                std::uint16_t length, unsigned) {
        Sent s = {value, index, std::vector<std::uint8_t>()};
        if ((type & 0x80) == 0 && length) s.data.assign(data, data + length);
        last[request] = s;
        ++count[request];
        order.push_back(std::make_pair(static_cast<int>(request), static_cast<int>(value)));
        if (type & 0x80) {
            switch (request) {
                case 14: data[0] = 2; return 1;  // HackRF One
                case 15: {
                    const char v[] = "2024.02.1";
                    for (std::size_t i = 0; i < sizeof v - 1; ++i) data[i] = static_cast<std::uint8_t>(v[i]);
                    return static_cast<int>(sizeof v - 1);
                }
                case 18:
                    for (int i = 0; i < 24; ++i) data[i] = static_cast<std::uint8_t>(i);
                    return 24;
                case 19:
                case 20: data[0] = refuseGain ? 0 : 1; return 1;
                default: return -1;
            }
        }
        return length;
    }
    int bulkRead(std::uint8_t, std::uint8_t*, std::size_t, unsigned) { return 0; }
    bool startStream(std::uint8_t endpoint, std::size_t, int, usb::BulkCallback cb) {
        stream = cb;
        streaming = endpoint == 0x81;
        return streaming;
    }
    void stopStream() { streaming = false; }
    std::string lastError() const { return "fake"; }
};

// Waits (up to timeoutMs) for a condition the driver's gain thread makes true.
template <class F>
bool waitFor(F ok, int timeoutMs = 2000) {
    const int kSliceMs = 1;
    for (int t = 0; t < timeoutMs; t += kSliceMs) {
        if (ok()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(kSliceMs));
    }
    return ok();
}

std::uint32_t le32(const std::vector<std::uint8_t>& d, std::size_t at) {
    return d.size() < at + 4 ? 0 : d[at] | (d[at + 1] << 8) | (d[at + 2] << 16) | (std::uint32_t(d[at + 3]) << 24);
}

}  // namespace

int main() {
    // ---- the gain split, without a board
    int lna = -1, vga = -1;
    bool amp = true;
    hackrf::HackRf::splitGain(30, lna, vga, amp);
    check(lna == 24 && vga == 6 && !amp, "splitGain 30 dB: LNA 24, VGA 6, no amplifier");
    hackrf::HackRf::splitGain(116, lna, vga, amp);
    check(lna == 40 && vga == 62 && amp, "splitGain 116 dB: everything on");
    hackrf::HackRf::splitGain(-5, lna, vga, amp);
    check(lna == 0 && vga == 0 && !amp, "splitGain below 0: all off");
    hackrf::HackRf::splitGain(1e300, lna, vga, amp);
    check(lna == 40 && vga == 62 && amp, "splitGain huge: clamped, no overflow");
    hackrf::HackRf::splitGain(104, lna, vga, amp);
    check(amp && lna + vga + 14 == 104, "splitGain 104 dB: the amplifier only past 102 dB");
    std::int8_t s8[4] = {-128, -1, 0, 127};
    std::uint8_t u8[4];
    hackrf::HackRf::toUnsigned(s8, u8, 4);
    check(u8[0] == 0 && u8[1] == 127 && u8[2] == 128 && u8[3] == 255, "toUnsigned: signed I/Q to offset-128 bytes");

    // ---- a board
    Log record;
    Log* board = &record;  // (the FakeBoard itself belongs to rf after open)
    usb::DeviceInfo info;
    info.vendorId = 0x1d50;
    info.productId = 0x6089;
    hackrf::HackRf rf;
    check(rf.open(std::unique_ptr<usb::Device>(new FakeBoard(record)), info), "open a simulated HackRF One (" + rf.error() + ")");
    check(rf.boardName() == "HackRF One" && rf.firmwareVersion() == "2024.02.1", "board id 2 and the firmware version read");
    check(rf.serialNumber() == "0b0a09080f0e0d0c1312111017161514", "serial number: the four words after the part id");
    // D73: firmware before 2026.01.3 can tune 2.857 MHz off (mixer lock fault).
    check(!rf.firmwareAdvice().empty(), "the simulated board on 2024.02.1 is warned about");
    check(rf.firmwareAdvice().find("2026.01.3") != std::string::npos, "the warning names the firmware that fixes it");
    check(!hackrf::HackRf::firmwareAdvice("2026.01.2").empty(), "2026.01.2: warned");
    check(!hackrf::HackRf::firmwareAdvice("2025.12.9").empty(), "2025.12.9: warned");
    check(!hackrf::HackRf::firmwareAdvice("2018.01.1").empty(), "2018.01.1: warned");
    check(hackrf::HackRf::firmwareAdvice("2026.01.3").empty(), "2026.01.3: no warning");
    check(hackrf::HackRf::firmwareAdvice("2026.02.1").empty(), "2026.02.1: no warning");
    check(hackrf::HackRf::firmwareAdvice("2027.01.1").empty(), "2027.01.1: no warning");
    check(hackrf::HackRf::firmwareAdvice("2026.01.10").empty(), "2026.01.10: no warning (numbers, not text)");
    check(hackrf::HackRf::firmwareAdvice("git-2fbd5f4").empty(), "a build from source: no warning");
    check(hackrf::HackRf::firmwareAdvice("local-1234abcd").empty(), "local build: no warning");
    check(hackrf::HackRf::firmwareAdvice("").empty(), "no version read: no warning");
    check(hackrf::HackRf::firmwareAdvice("2024.02").empty(), "a version cut short: no warning");
    check(hackrf::HackRf::firmwareAdvice("99999999999999999999.01.1").empty(), "a huge year: no overflow, no warning");
    check(board->last[1].value == 0, "open: transceiver off (request 1, value 0)");
    check(board->last[19].index == 16 && board->last[20].index == 24, "open: LNA 16 dB, VGA 24 dB (requests 19, 20; SDR++'s defaults)");
    check(board->last[23].value == 0 && board->last[17].value == 0, "open: antenna power and amplifier off");

    check(rf.setSampleRate(2048000), "2.048 MS/s");
    check(le32(board->last[6].data, 0) == 2048000 && le32(board->last[6].data, 4) == 1,
          "sample rate: request 6, freq_hz 2048000, divider 1 (little-endian)");
    check(board->last[7].value == (1750000 & 0xffff) && board->last[7].index == (1750000 >> 16),
          "baseband filter: 1.75 MHz for 2.048 MS/s (3/4 of the rate, rounded down to a step)");
    check(rf.setSampleRate(10000000) && board->last[7].value == (7000000 & 0xffff) && board->last[7].index == (7000000 >> 16),
          "baseband filter: 7 MHz for 10 MS/s");
    check(!rf.setSampleRate(1000000) && !rf.setSampleRate(30000000), "sample rates outside 2-20 MS/s refused");
    check(rf.setBasebandFilter(5000000) && board->last[7].value == (5000000 & 0xffff), "an explicit 5 MHz filter");
    rf.setBasebandFilter(0);

    check(rf.setCenterFrequency(98900000), "98.9 MHz");
    check(le32(board->last[16].data, 0) == 98 && le32(board->last[16].data, 4) == 900000,
          "frequency: request 16, 98 MHz + 900000 Hz");
    check(rf.setCenterFrequency(5800000000ull) && le32(board->last[16].data, 0) == 5800,
          "frequency: 5.8 GHz (above 32 bits of Hz)");
    check(!rf.setCenterFrequency(500000) && !rf.setCenterFrequency(7000000000ull), "frequencies outside 1 MHz-6 GHz refused");
    rf.setCenterFrequency(100000000);
    check(rf.setFrequencyCorrection(10) && le32(board->last[16].data, 0) == 99 && le32(board->last[16].data, 4) == 999000,
          "10 ppm: 100 MHz asks the board for 99.999 MHz");
    check(le32(board->last[6].data, 0) == 9999900, "10 ppm: the sample rate corrected too");
    check(!rf.setFrequencyCorrection(1e9), "an absurd correction refused");
    rf.setFrequencyCorrection(0);

    check(rf.setGain(30) && board->last[19].index == 24 && board->last[20].index == 6 && board->last[17].value == 0,
          "setGain 30: LNA 24, VGA 6, amplifier off");
    check(rf.setGain(116) && board->last[17].value == 1 && board->last[19].index == 40 && board->last[20].index == 62,
          "setGain 116: amplifier on, LNA 40, VGA 62");
    check(rf.setLnaGain(37) && board->last[19].index == 32, "setLnaGain 37: rounded down to 32 (steps of 8)");
    check(rf.setVgaGain(63) && board->last[20].index == 62, "setVgaGain 63: clamped to 62");
    board->refuseGain = true;
    check(!rf.setGain(20) && !rf.error().empty(), "a gain the firmware refuses is an error");
    board->refuseGain = false;
    rf.setGain(30);  // LNA 24, VGA 6
    check(rf.setAutoGain() && rf.autoGain() && rf.currentGain() == 40 && rf.lnaGain() == 24 && rf.vgaGain() == 16 &&
              !rf.amp(),
          "automatic: starts at 40 dB keeping the LNA where it was (LNA 24, VGA 16), amplifier off");
    check(rf.gains().size() == 59 && rf.gains().back() == 116, "gains: 0-116 dB in 2 dB steps");
    check(rf.setAntennaPower(true) && board->last[23].value == 1, "antenna power on (request 23)");

    check(rf.start([](const std::int8_t*, std::size_t) {}) && board->streaming && board->last[1].value == 1,
          "start: transceiver to receive, bulk endpoint 0x81");
    check(!rf.start([](const std::int8_t*, std::size_t) {}, 1000), "a buffer that is not a multiple of 512 refused");
    {
        // E61: the sample clock must not be reprogrammed right after the
        // switch to receive (the board then streamed ~12.5 MS/s whatever
        // rate was asked; libhackrf's hackrf_transfer sends only frequency,
        // gains, amplifier and antenna there).
        rf.stop();
        board->order.clear();
        rf.start([](const std::int8_t*, std::size_t) {});
        std::size_t rx = board->order.size();
        for (std::size_t i = 0; i < board->order.size(); ++i)
            if (board->order[i].first == 1 && board->order[i].second == 1) rx = i;
        bool rateAfter = false, freqAfter = false, gainsAfter = false;
        for (std::size_t i = rx; i < board->order.size(); ++i) {
            rateAfter = rateAfter || board->order[i].first == 6 || board->order[i].first == 7;
            freqAfter = freqAfter || board->order[i].first == 16;
            gainsAfter = gainsAfter || board->order[i].first == 19;
        }
        check(rx < board->order.size() && !rateAfter, "start: no sample rate or filter request after receive is on");
        check(freqAfter && gainsAfter, "start: frequency and gains sent again after receive is on (as hackrf_transfer)");
    }
    // The software gain control, fed samples through the stream callback:
    // it decides on the stream's thread and writes from its own (E61).
    rf.setSampleRate(2048000);
    rf.setGain(30);  // LNA 24, VGA 6
    rf.setAutoGain();  // 40 dB: LNA 24, VGA 16
    std::size_t delivered = 0;
    rf.start([&delivered](const std::int8_t*, std::size_t n) { delivered += n; });
    std::vector<std::uint8_t> loud(32768, 127), quiet(32768, 2);  // (bytes as the USB layer delivers them)
    const int lnaWrites = board->count[19], vgaWrites = board->count[20];
    for (int i = 0; i < 26 && board->stream; ++i) board->stream(&loud[0], loud.size());  // ~0.4 s of samples
    check(waitFor([&rf]() { return rf.currentGain() == 34; }) && rf.lnaGain() == 24 && rf.vgaGain() == 10,
          "automatic: a clipping signal backs off 6 dB (40 -> 34) on the VGA alone (LNA 24, VGA 10)");
    check(board->count[19] == lnaWrites && board->count[20] == vgaWrites + 1, "automatic: one step is one USB request");
    check(delivered == 26 * loud.size(), "automatic: every block still reaches the program's callback");
    for (int i = 0; i < 26 && board->stream; ++i) board->stream(&quiet[0], quiet.size());  // (flushes the last loud block)
    waitFor([&rf]() { return rf.currentGain() == 38; });
    const int before = rf.currentGain();
    for (int k = 0; k < 2; ++k)
        for (int i = 0; i < 25 && board->stream; ++i) board->stream(&quiet[0], quiet.size());
    check(waitFor([&rf, before]() { return rf.currentGain() == before + 8; }),
          "automatic: a quiet signal (-36 dBFS) rises 4 dB per decision");
    for (int i = 0; i < 2000 && board->stream && rf.vgaGain() < 62; ++i) {
        board->stream(&quiet[0], quiet.size());
        waitFor([]() { return false; }, 1);
    }
    for (int k = 0; k < 4; ++k)
        for (int i = 0; i < 25 && board->stream; ++i) board->stream(&quiet[0], quiet.size());
    check(waitFor([&rf]() { return rf.lnaGain() > 24; }) && rf.vgaGain() <= 62,
          "automatic: past the VGA's top the LNA moves up a step and the VGA comes back in range");
    rf.setGain(20);
    for (int i = 0; i < 26 && board->stream; ++i) board->stream(&loud[0], loud.size());
    check(!rf.autoGain() && rf.currentGain() == 20, "a manual gain stops the control (loud samples change nothing)");
    rf.stop();
    check(!board->streaming && board->last[1].value == 0, "stop: stream ended, transceiver off");
    rf.close();
    check(!rf.isOpen() && board->last[23].value == 0, "close: antenna power switched off, board released");
    std::printf("%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
