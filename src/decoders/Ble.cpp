// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/Ble.cpp
//  Layer:  Library libtuiradio-decoders
//
//  See Ble.h.  Bluetooth Core Specification, Vol. 6 Part B; assigned
//  numbers from the Bluetooth SIG's public list.
// ============================================================================
#include "Ble.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

namespace dec {

namespace {

const double kRate = 4e6;
const int kSamplesPerBit = 4;
const uint32_t kAccessAddress = 0x8E89BED6;      // sent least significant bit first
const int kMaxAddressErrors = 3;                 // (the CRC decides; an offset carrier bends single bits)
const int kHeaderBytes = 2, kCrcBytes = 3, kAddressBytes = 6;
const int kMaxLength = 255, kLegacyMaxLength = 37;
const std::size_t kTail = static_cast<std::size_t>((32 + 8 * (kHeaderBytes + kMaxLength + kCrcBytes) + 2) * kSamplesPerBit);
const std::size_t kSeenBits = 8192;
const double kRateWindow = 1, kSeenWindow = 60, kFreshSeconds = 5;
const double kDeviceKeep = 120;  // seconds without a packet: gone
const double kLevelSmoothing = 0.2;
const double kDroneKeep = 600;  // seconds without a message: gone
const int kRemoteIdService = 0xFFFA, kRemoteIdCode = 0x0D, kRemoteIdMessage = 25;
const double kChannelsHz[3] = {2402e6, 2426e6, 2480e6};

struct Name { int id; const char* name; };
const Name kMakers[] = {{0x0002, "Intel"},      {0x0006, "Microsoft"}, {0x000A, "Qualcomm"},  {0x000D, "Texas Instruments"},
                        {0x000F, "Broadcom"},   {0x0030, "ST"},        {0x003F, "Bluetooth SIG"}, {0x004C, "Apple"},
                        {0x0059, "Nordic"},     {0x0075, "Samsung"},   {0x0087, "Garmin"},    {0x009E, "Bose"},
                        {0x00C4, "LG"},         {0x00D2, "AbTemp"},    {0x00E0, "Google"},    {0x012D, "Sony"},
                        {0x0131, "Cypress"},    {0x0157, "Huami"},     {0x0171, "Amazon"},    {0x01D1, "Dexcom"},
                        {0x01DA, "Logitech"},   {0x022B, "Tesla"},     {0x027D, "Huawei"},    {0x02E5, "Espressif"},
                        {0x038F, "Xiaomi"},     {0x0499, "Ruuvi"},     {0x0822, "Adafruit"},  {0x0969, "Woan (SwitchBot)"}};
const Name kServices[] = {{0x1800, "Generic Access"},     {0x180A, "Device Information"}, {0x180D, "Heart Rate"},
                          {0x180F, "Battery"},            {0x1809, "Thermometer"},        {0x1810, "Blood Pressure"},
                          {0x1812, "Keyboard / mouse"},   {0x1816, "Cycling"},            {0x181A, "Environment"},
                          {0x1826, "Fitness Machine"},    {0x184E, "Audio Stream"},       {0x1852, "Broadcast Audio"},
                          {0x1853, "Common Audio"},       {0x1854, "Hearing Aid"},        {0xFCB2, "Unwanted trackers (DULT)"},
                          {0xFCF1, "Google"},             {0xFD5A, "Samsung SmartTag"},   {0xFD6F, "Exposure Notification"},
                          {0xFE2C, "Google Fast Pair"},   {0xFE95, "Xiaomi"},             {0xFEAA, "Eddystone beacon"},
                          {0xFEED, "Tile"},               {0xFE9F, "Google"},             {0xFFF6, "Matter"},
                          {0xFFFA, "Drone Remote ID"}};

template <std::size_t N>
std::string lookUp(const Name (&table)[N], int id, const char* other) {
    for (std::size_t i = 0; i < N; ++i)
        if (table[i].id == id) return table[i].name;
    char b[32];
    std::snprintf(b, sizeof b, "%s 0x%04X", other, id & 0xFFFF);
    return b;
}

void tally(std::map<std::string, unsigned long long>& m, const std::string& name) {
    if (m.size() >= BleView::kMaxNames && !m.count(name)) m["others"]++;
    else m[name]++;
}

int32_t little32(const unsigned char* p) {
    return static_cast<int32_t>(static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 | static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24);
}

}  // namespace

const char* blePduName(int type) {
    static const char* const kNames[kBlePduTypes] = {"ADV_IND", "ADV_DIRECT_IND", "ADV_NONCONN_IND", "SCAN_REQ", "SCAN_RSP", "CONNECT_IND", "ADV_SCAN_IND", "ADV_EXT_IND"};
    return type >= 0 && type < kBlePduTypes ? kNames[type] : "";
}
std::string bleAddressText(uint64_t a) {
    char b[24];
    std::snprintf(b, sizeof b, "%02X:%02X:%02X:%02X:%02X:%02X", static_cast<unsigned>(a >> 40 & 0xFF), static_cast<unsigned>(a >> 32 & 0xFF),
                  static_cast<unsigned>(a >> 24 & 0xFF), static_cast<unsigned>(a >> 16 & 0xFF), static_cast<unsigned>(a >> 8 & 0xFF), static_cast<unsigned>(a & 0xFF));
    return b;
}
const char* bleAddressKind(uint64_t a, bool random) {
    static const char* const kKinds[4] = {"one-time", "private", "reserved", "static"};  // the two highest bits
    return random ? kKinds[a >> 46 & 3] : "public";
}
std::string bleMaker(int id) { return lookUp(kMakers, id, "company"); }
std::string bleService(int id) { return lookUp(kServices, id, "service"); }
int bleChannelNumber(double hz) {
    int best = 0;
    for (int i = 1; i < 3; ++i)
        if (std::fabs(hz - kChannelsHz[i]) < std::fabs(hz - kChannelsHz[best])) best = i;
    return 37 + best;
}
double bleChannelNear(double hz) { return kChannelsHz[bleChannelNumber(hz) - 37]; }

uint32_t bleCrc(const unsigned char* p, std::size_t n) {
    const uint32_t kPolynomial = 0xDA6000, kInit = 0xAAAAAA;  // 0x65B and 0x555555, bit-reversed
    uint32_t c = kInit;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (int b = 0; b < 8; ++b) c = c & 1 ? c >> 1 ^ kPolynomial : c >> 1;
    }
    return c;  // (sent least significant bit first)
}

void bleWhiten(unsigned char* p, std::size_t n, int channel) {
    // position 0 = 1, positions 1..6 = the channel's bits, most significant first
    unsigned s = 0x40;
    for (int i = 0; i < 6; ++i)
        if (channel >> (5 - i) & 1) s |= 1u << (5 - i);
    // s: bit 6 = position 0 ... bit 0 = position 6 (the output)
    for (std::size_t i = 0; i < n; ++i)
        for (int b = 0; b < 8; ++b) {
            const unsigned out = s & 1;
            p[i] = static_cast<unsigned char>(p[i] ^ out << b);
            s >>= 1;
            if (out) s ^= 0x44;  // into positions 0 and 4
        }
}

BleDecoder::BleDecoder() : timestamp_(0), rateStart_(0), minuteStart_(0), rateCount_(0), channel_(37), rateOk_(true), seed_(std::random_device()()), droneSeed_(std::random_device()()) { reset(); }

void BleDecoder::reset() {
    last_ = std::complex<float>();
    fm_.clear();
    power_.clear();
    seen_.assign(kSeenBits, 0);
    rateStart_ = minuteStart_ = timestamp_;
    rateCount_ = 0;
    work_ = BleView();
    work_.channel = channel_;
    std::lock_guard<std::mutex> lock(mutex_);
    view_ = std::make_shared<BleView>(work_);
    text_.clear();
    waiting_.clear();
}

void BleDecoder::process(const float*, std::size_t, double) {}

bool BleDecoder::packet(std::size_t at) {
    // The carrier's offset: the middle of the address's bits, 16 ones and 16 zeros.
    float middle = 0;
    for (int b = 0; b < 32; ++b) middle += fm_[at - static_cast<std::size_t>((32 - b) * kSamplesPerBit) + 1] + fm_[at - static_cast<std::size_t>((32 - b) * kSamplesPerBit) + 2];
    middle /= 64;
    unsigned char pdu[kHeaderBytes + kMaxLength + kCrcBytes];
    int have = 0, need = kHeaderBytes;
    for (; have < need; ++have) {
        unsigned v = 0;
        for (int b = 0; b < 8; ++b) {
            const std::size_t s = at + static_cast<std::size_t>((8 * have + b) * kSamplesPerBit);
            if (fm_[s + 1] + fm_[s + 2] > 2 * middle) v |= 1u << b;
        }
        pdu[have] = static_cast<unsigned char>(v);
        if (have == kHeaderBytes - 1 && need == kHeaderBytes) {
            unsigned char h[kHeaderBytes] = {pdu[0], pdu[1]};
            bleWhiten(h, kHeaderBytes, channel_);
            const int type = h[0] & 0xF, length = h[1];
            if (type >= kBlePduTypes || length < 1 || (type != 7 && (length < kAddressBytes || length > kLegacyMaxLength))) return false;
            need = kHeaderBytes + length + kCrcBytes;
        }
    }
    bleWhiten(pdu, static_cast<std::size_t>(need), channel_);
    const int body = need - kCrcBytes;
    const uint32_t crc = static_cast<uint32_t>(pdu[body]) | static_cast<uint32_t>(pdu[body + 1]) << 8 | static_cast<uint32_t>(pdu[body + 2]) << 16;
    if (crc != bleCrc(pdu, static_cast<std::size_t>(body))) {
        work_.badCrc++;
        return false;
    }
    float p = 0;
    for (int i = 0; i < 32 * kSamplesPerBit; ++i) p += power_[at - static_cast<std::size_t>(i) - 1];
    work_.rssiDb = 10 * std::log10(static_cast<double>(p) / (32 * kSamplesPerBit) + 1e-12);
    work_.levels.push_back(static_cast<float>(work_.rssiDb));
    if (work_.levels.size() > BleView::kMaxLevels) work_.levels.erase(work_.levels.begin());
    const float toKhz = static_cast<float>(kRate / (2 * 3.14159265358979323846) / 1000);
    work_.trace.assign(fm_.begin() + static_cast<long>(at) - 32 * kSamplesPerBit,
                       fm_.begin() + static_cast<long>(at) + static_cast<long>(BleView::kTraceBits - 32) * kSamplesPerBit);
    for (std::size_t i = 0; i < work_.trace.size(); ++i) work_.trace[i] = (work_.trace[i] - middle) * toKhz;
    read(pdu, body - kHeaderBytes);
    return true;
}

void BleDecoder::read(const unsigned char* pdu, int length) {
    const int type = pdu[0] & 0xF;
    const unsigned char* p = pdu + kHeaderBytes;
    work_.packets++;
    work_.types[type]++;
    work_.last = timestamp_;
    rateCount_++;
    BlePacket packet;
    packet.time = timestamp_;
    packet.channel = channel_;
    packet.levelDb = work_.rssiDb;
    packet.bytes.assign(pdu, pdu + kHeaderBytes + length);
    if (type != 7)  // (sent least significant byte first)
        for (int i = kAddressBytes - 1; i >= 0; --i) packet.address = packet.address << 8 | p[i];
    {
        std::lock_guard<std::mutex> lock(mutex_);
        waiting_.push_back(packet);
        if (waiting_.size() > kMaxWaiting) waiting_.pop_front();
    }
    if (type == 7) return;  // (an extended advertisement: its data is on another channel)
    BleDevice& from = device(packet.address, (pdu[0] & 0x40) != 0);
    from.packets++;
    from.lastType = type;
    from.lastSeen = timestamp_;
    from.levelDb = from.packets == 1 ? work_.rssiDb : from.levelDb + kLevelSmoothing * (work_.rssiDb - from.levelDb);
    uint32_t h = seed_;
    for (int i = 0; i < kAddressBytes; ++i) h = (h ^ p[i]) * 16777619u;
    h ^= h >> 15;
    seen_[h % kSeenBits] = 1;
    if (type == 1 || type == 3 || type == 5) return;  // (no advertising data)
    droneId_.clear();
    for (int at = kAddressBytes; at < length;) {
        const int n = p[at];
        if (n < 1 || at + 1 + n > length) break;
        const int what = p[at + 1];
        const unsigned char* d = p + at + 2;
        const int size = n - 1;
        if (what == 0xFF && size >= 2) {
            from.maker = bleMaker(d[0] | d[1] << 8);
            tally(work_.makers, from.maker);
        } else if (what == 2 || what == 3) {
            for (int i = 0; i + 1 < size; i += 2) {
                from.service = bleService(d[i] | d[i + 1] << 8);
                tally(work_.services, from.service);
            }
        } else if (what == 8 || what == 9) from.name = safeText(std::string(reinterpret_cast<const char*>(d), static_cast<std::size_t>(size)));
        else if (what == 0x16 && size >= 2) {
            const int uuid = d[0] | d[1] << 8;
            from.service = bleService(uuid);
            tally(work_.services, from.service);
            if (uuid == kRemoteIdService && size >= 4 + kRemoteIdMessage && d[2] == kRemoteIdCode) {
                // the address links a drone's messages: only as a hash, never shown
                uint32_t drone = droneSeed_;
                for (int i = 0; i < kAddressBytes; ++i) drone = (drone ^ p[i]) * 16777619u;
                char key[16];
                std::snprintf(key, sizeof key, "%08X", drone ^ drone >> 15);
                droneId_ = key;
                remoteId(d + 4, size - 4);
            }
        }
        at += 1 + n;
    }
}

// The sender's line; a new one takes the place of the longest silent when
// the table is full (addresses are free to invent).
BleDevice& BleDecoder::device(uint64_t address, bool random) {
    std::vector<BleDevice>& all = work_.devices;
    std::size_t oldest = 0;
    for (std::size_t i = 0; i < all.size(); ++i) {
        if (all[i].address == address && all[i].random == random) return all[i];
        if (all[i].lastSeen < all[oldest].lastSeen) oldest = i;
    }
    if (all.size() >= BleView::kMaxDevices) all.erase(all.begin() + static_cast<long>(oldest));
    BleDevice d;
    d.address = address;
    d.random = random;
    d.firstSeen = timestamp_;
    all.push_back(d);
    return all.back();
}

void BleDecoder::remoteId(const unsigned char* p, int n) {
    const int type = p[0] >> 4;
    if (type == 0xF) {  // a pack of messages
        if (n < 3 || p[1] != kRemoteIdMessage) return;
        for (int i = 0; i < p[2] && 3 + (i + 1) * kRemoteIdMessage <= n; ++i)
            if (p[3 + i * kRemoteIdMessage] >> 4 != 0xF) remoteId(p + 3 + i * kRemoteIdMessage, kRemoteIdMessage);
        return;
    }
    if (type > 1) return;
    for (std::map<std::string, BleDrone>::iterator i = work_.drones.begin(); i != work_.drones.end();)
        if (std::fabs(timestamp_ - i->second.lastSeen) > kDroneKeep) work_.drones.erase(i++);
        else ++i;
    if (work_.drones.size() >= BleView::kMaxDrones && !work_.drones.count(droneId_)) return;
    BleDrone& d = work_.drones[droneId_];
    const bool fresh = d.lastSeen == 0;
    d.lastSeen = timestamp_;
    if (type == 0) {
        std::string id;
        for (int i = 2; i < 22 && p[i]; ++i) id += static_cast<char>(p[i]);
        d.id = safeText(id);
    } else {
        const int status = p[1];
        d.airborne = (status >> 4) == 2;
        d.courseDeg = p[2] + (status & 2 ? 180 : 0);
        d.speedMs = status & 1 ? p[3] * 0.75 + 255 * 0.25 : p[3] * 0.25;
        const double lat = little32(p + 5) * 1e-7, lon = little32(p + 9) * 1e-7;
        if (std::fabs(lat) <= 90 && std::fabs(lon) <= 180 && (lat != 0 || lon != 0)) {
            d.lat = lat;
            d.lon = lon;
            d.hasPosition = true;
        }
        d.altitudeM = (p[15] | p[16] << 8) * 0.5 - 1000;
    }
    if (fresh) {
        std::lock_guard<std::mutex> lock(mutex_);
        text_ += "drone broadcasting Remote ID\n";
    }
}

void BleDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double, double dialHz) {
    rateOk_ = std::fabs(rate - kRate) < 1;
    if (!rateOk_) return;
    const int channel = bleChannelNumber(dialHz);
    if (channel != channel_) {
        channel_ = channel;
        reset();
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::complex<float> x = std::isfinite(iq[i].real()) && std::isfinite(iq[i].imag()) ? iq[i] : std::complex<float>();
        const std::complex<float> d = x * std::conj(last_);
        last_ = x;
        fm_.push_back(d.real() != 0 || d.imag() != 0 ? std::atan2(d.imag(), d.real()) : 0.f);
        power_.push_back(std::norm(x));
    }
    const std::size_t history = 32 * kSamplesPerBit;
    if (fm_.size() < history + kTail) return;
    uint32_t bits[kSamplesPerBit] = {0, 0, 0, 0};
    const std::size_t end = fm_.size() - kTail;
    std::size_t skip = 0;
    for (std::size_t s = 0; s < end; ++s) {
        uint32_t& r = bits[s % kSamplesPerBit];
        r = r >> 1 | (fm_[s + 1] + fm_[s + 2] > 0 ? 0x80000000u : 0u);
        const std::size_t next = s + kSamplesPerBit;
        if (next < history || next < skip) continue;
        uint32_t wrong = r ^ kAccessAddress;
        int errors = 0;
        for (; wrong && errors <= kMaxAddressErrors; wrong &= wrong - 1) ++errors;
        if (errors > kMaxAddressErrors) continue;
        if (packet(next)) skip = next + history;
    }
    fm_.erase(fm_.begin(), fm_.begin() + static_cast<long>(end - history));
    power_.erase(power_.begin(), power_.begin() + static_cast<long>(end - history));
    publish();
}

void BleDecoder::publish() {
    const double span = timestamp_ - rateStart_;
    if (span < kRateWindow && span >= 0) return;
    const double now = span > 0 ? rateCount_ / span : 0;
    work_.perSecond = work_.perSecond > 0 ? 0.7 * work_.perSecond + 0.3 * now : now;
    rateCount_ = 0;
    rateStart_ = timestamp_;
    std::size_t zeros = 0;
    for (std::size_t i = 0; i < seen_.size(); ++i) zeros += !seen_[i];
    work_.senders = static_cast<int>(std::lrint(-static_cast<double>(kSeenBits) * std::log(std::max<double>(1, static_cast<double>(zeros)) / kSeenBits)));
    char b[160];
    std::snprintf(b, sizeof b, "BLE channel %d: %llu packets, %.0f a second, about %d devices\n", channel_, work_.packets, work_.perSecond, work_.senders);
    const bool minute = timestamp_ - minuteStart_ >= kSeenWindow || timestamp_ < minuteStart_;
    if (minute) {
        minuteStart_ = timestamp_;
        seen_.assign(kSeenBits, 0);
        seed_ = seed_ * 1664525u + 1013904223u;
    }
    for (std::size_t i = work_.devices.size(); i-- > 0;)
        if (std::fabs(timestamp_ - work_.devices[i].lastSeen) > kDeviceKeep) work_.devices.erase(work_.devices.begin() + static_cast<long>(i));
    work_.serial++;
    std::shared_ptr<const BleView> v = std::make_shared<BleView>(work_);
    std::lock_guard<std::mutex> lock(mutex_);
    view_ = v;
    if (minute && work_.packets) text_ += b;
}

void BleDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out += text_;
    text_.clear();
}

void BleDecoder::takePackets(std::vector<BlePacket>& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.insert(out.end(), waiting_.begin(), waiting_.end());
    waiting_.clear();
}

std::shared_ptr<const BleView> BleDecoder::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return view_;
}

Status BleDecoder::status() const {
    Status s;
    const std::shared_ptr<const BleView> v = view();
    s.locked = s.signal = v->packets > 0 && timestamp_ - v->last < kFreshSeconds;
    const double all = static_cast<double>(v->packets + v->badCrc);
    s.quality = all > 0 ? static_cast<double>(v->packets) / all : 0;
    s.characters = static_cast<unsigned>(v->packets);
    char b[96];
    std::snprintf(b, sizeof b, "BLE channel %d", v->channel);
    s.mode = b;
    std::snprintf(b, sizeof b, "%.0f packets a second, about %d devices", v->perSecond, v->senders);
    s.info = !rateOk_ ? "needs 4 MS/s" : v->packets ? b : "listening";
    return s;
}

}  // namespace dec
