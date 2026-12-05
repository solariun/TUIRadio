// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LoraEncoders.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The LoRa / Meshtastic test transmitter (LoraEncoders.h).
// ============================================================================
#include "LoraEncoders.h"

#include <cmath>

#include "LoraInternal.h"

namespace dec {

namespace {
const double kPi = 3.14159265358979323846;
bool ldroOf(const LoraTx& tx) { return tx.ldro < 0 ? lora::ldroFor(tx.sf, tx.bandwidth) : tx.ldro != 0; }

// Phase (cycles) of a chirp after tau seconds: kind 0 up-chirp id s, 1 down.
double chirpCycles(int kind, int s, double tau, double bw, double ts, int n) {
    const double a = bw / ts;
    if (kind == 1) return 0.5 * bw * tau - 0.5 * a * tau * tau;
    const double f0 = bw * (static_cast<double>(s) / n - 0.5);
    const double tf = (1 - static_cast<double>(s) / n) * ts;
    double c = f0 * tau + 0.5 * a * tau * tau;
    if (tau > tf) c -= bw * (tau - tf);
    return c;
}
}  // namespace

std::vector<int> loraChirps(const LoraTx& tx, const std::vector<unsigned char>& payload) {
    return lora::encodeSymbols(payload, tx.sf, tx.codingRate - 4, tx.crc, ldroOf(tx));
}

double loraAirtime(const LoraTx& tx, std::size_t len) {
    const double ts = (1 << tx.sf) / tx.bandwidth;
    return ts * (tx.preamble + 4.25 + 8 +
                 lora::payloadSymbols(static_cast<int>(len), tx.sf, tx.codingRate - 4, tx.crc, ldroOf(tx)));
}

void loraAddIq(std::vector<std::complex<float> >& buf, double rate, double t0, double freqHz, double amp,
               double clockPpm, const LoraTx& tx, const std::vector<unsigned char>& payload) {
    if (tx.sf < 7 || tx.sf > 12 || !(rate > 0) || !(tx.bandwidth > 0)) return;
    const int n = 1 << tx.sf;
    const double ts = n / tx.bandwidth, k = 1 + clockPpm * 1e-6;
    // the symbol list: kind (0 up, 1 down, 2 quarter down), id
    std::vector<std::pair<int, int> > sym;
    for (int i = 0; i < tx.preamble; ++i) sym.push_back(std::make_pair(0, 0));
    sym.push_back(std::make_pair(0, (8 * ((tx.syncWord >> 4) & 15)) % n));
    sym.push_back(std::make_pair(0, (8 * (tx.syncWord & 15)) % n));
    sym.push_back(std::make_pair(1, 0));
    sym.push_back(std::make_pair(1, 0));
    sym.push_back(std::make_pair(2, 0));
    const std::vector<int> data = loraChirps(tx, payload);
    for (std::size_t i = 0; i < data.size(); ++i) sym.push_back(std::make_pair(0, data[i]));
    // phase at the start of each symbol (continuous)
    std::vector<double> start(sym.size() + 1, 0.0);
    std::vector<double> at(sym.size() + 1, 0.0);
    for (std::size_t i = 0; i < sym.size(); ++i) {
        const double len = sym[i].first == 2 ? ts / 4 : ts;
        const double c = chirpCycles(sym[i].first == 0 ? 0 : 1, sym[i].second, len, tx.bandwidth, ts, n);
        start[i + 1] = std::fmod(start[i] + c, 1.0);
        at[i + 1] = at[i] + len;
    }
    const double total = at[sym.size()] / k;
    const long long i0 = static_cast<long long>(std::ceil(t0 * rate));
    const long long i1 = static_cast<long long>(std::floor((t0 + total) * rate));
    if (i0 < 0 || i1 < i0) return;
    if (buf.size() < static_cast<std::size_t>(i1 + 1)) buf.resize(static_cast<std::size_t>(i1 + 1));
    std::size_t s = 0;
    for (long long i = i0; i <= i1; ++i) {
        const double t = i / rate, tau = (t - t0) * k;
        while (s + 1 < sym.size() && tau >= at[s + 1]) ++s;
        if (tau >= at[sym.size()]) break;
        const double local = tau - at[s];
        double cyc = start[s] + chirpCycles(sym[s].first == 0 ? 0 : 1, sym[s].second, local, tx.bandwidth, ts, n);
        cyc += std::fmod(freqHz * t, 1.0);
        const double ph = 2 * kPi * std::fmod(cyc, 1.0);
        buf[static_cast<std::size_t>(i)] +=
            std::complex<float>(static_cast<float>(amp * std::cos(ph)), static_cast<float>(amp * std::sin(ph)));
    }
}

std::vector<unsigned char> loraAprsPayload(const std::string& tnc2) {
    std::vector<unsigned char> v;
    v.push_back('<');
    v.push_back(0xFF);
    v.push_back(0x01);
    v.insert(v.end(), tnc2.begin(), tnc2.end());
    return v;
}

unsigned char meshHash(const std::string& name, const std::string& psk) {
    std::vector<unsigned char> raw, key;
    lora::base64Decode(psk, raw);
    lora::meshExpandKey(raw, key);
    return lora::meshChannelHash(name, key);
}

std::vector<unsigned char> meshPacket(const MeshTxHeader& h, const std::vector<unsigned char>& data,
                                      const std::string& psk) {
    std::vector<unsigned char> o;
    const unsigned w[3] = {h.dest, h.from, h.id};
    for (int k = 0; k < 3; ++k)
        for (int i = 0; i < 4; ++i) o.push_back(static_cast<unsigned char>(w[k] >> (8 * i)));
    o.push_back(static_cast<unsigned char>((h.hopLimit & 7) | (h.wantAck ? 8 : 0) | (h.viaMqtt ? 16 : 0) |
                                           (h.hopStart & 7) << 5));
    o.push_back(h.channelHash);
    o.push_back(h.nextHop);
    o.push_back(h.relayNode);
    std::vector<unsigned char> body(data);
    std::vector<unsigned char> raw, key;
    lora::base64Decode(psk, raw);
    lora::meshExpandKey(raw, key);
    if (!body.empty()) lora::meshCrypt(key, h.id, h.from, &body[0], body.size());
    o.insert(o.end(), body.begin(), body.end());
    return o;
}

std::vector<unsigned char> meshData(unsigned port, const std::vector<unsigned char>& payload) {
    std::vector<unsigned char> o;
    lora::pbVarint(o, 1, port);
    lora::pbBytes(o, 2, payload);
    return o;
}

std::vector<unsigned char> meshText(const std::string& text) {
    return meshData(1, std::vector<unsigned char>(text.begin(), text.end()));
}

std::vector<unsigned char> meshPosition(double lat, double lon, int alt, unsigned time, unsigned sats) {
    std::vector<unsigned char> p;
    lora::pbFixed32(p, 1, static_cast<unsigned>(static_cast<int>(std::floor(lat * 1e7 + 0.5))));
    lora::pbFixed32(p, 2, static_cast<unsigned>(static_cast<int>(std::floor(lon * 1e7 + 0.5))));
    lora::pbVarint(p, 3, static_cast<unsigned long long>(static_cast<long long>(alt)));
    if (time) lora::pbFixed32(p, 4, time);
    if (sats) lora::pbVarint(p, 19, sats);
    return meshData(3, p);
}

std::vector<unsigned char> meshNodeInfo(const std::string& id, const std::string& ln, const std::string& sn,
                                        unsigned hw, unsigned role) {
    std::vector<unsigned char> u;
    lora::pbString(u, 1, id);
    lora::pbString(u, 2, ln);
    lora::pbString(u, 3, sn);
    if (hw) lora::pbVarint(u, 5, hw);
    if (role) lora::pbVarint(u, 7, role);
    return meshData(4, u);
}

std::vector<unsigned char> meshDeviceTelemetry(unsigned battery, float volts, float chUtil, float airTx,
                                               unsigned uptime) {
    std::vector<unsigned char> d, t;
    lora::pbVarint(d, 1, battery);
    lora::pbFloat(d, 2, volts);
    lora::pbFloat(d, 3, chUtil);
    lora::pbFloat(d, 4, airTx);
    lora::pbVarint(d, 5, uptime);
    lora::pbBytes(t, 2, d);
    return meshData(67, t);
}

std::vector<unsigned char> meshEnvironmentTelemetry(float tempC, float humidity, float hpa) {
    std::vector<unsigned char> e, t;
    lora::pbFloat(e, 1, tempC);
    lora::pbFloat(e, 2, humidity);
    lora::pbFloat(e, 3, hpa);
    lora::pbBytes(t, 3, e);
    return meshData(67, t);
}

}  // namespace dec
