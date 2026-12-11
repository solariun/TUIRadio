// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/DatvTx.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The DVB-S / DVB-S2 modulator of the tests (see DatvTx.h), from ETSI
//  EN 300 421 and EN 302 307-1.
// ============================================================================
#include "DatvTx.h"

#include <algorithm>
#include <cmath>

namespace dtv {
namespace datv {

namespace {

const int kPacket = 188;
const int kRsPacket = 204;
const int kRsParity = 16;
const int kGroup = 8;  // packets per energy-dispersal period
const std::uint8_t kSync = 0x47, kSyncInverted = 0xB8;
const int kIlBranches = 12, kIlDepth = 17;
const int kPulseSpan = 16;    // symbols the shaping pulse covers
const int kPulsePhases = 64;  // table points per symbol (linear between)
const std::uint8_t kNullPacketHead[4] = {0x47, 0x1F, 0xFF, 0x10};
const int kNullPid = 0x1FFF;
const int kMaxDnp = 255;
const int kPrimeGroups = 2;  // null-packet groups through the interleaver before the first symbol

std::uint8_t crc8Byte(std::uint8_t c, std::uint8_t b) {
    for (int i = 7; i >= 0; --i) {
        const unsigned top = ((c >> 7) ^ (b >> i)) & 1u;
        c = static_cast<std::uint8_t>(c << 1);
        if (top) c ^= 0xD5;
    }
    return c;
}

}  // namespace

DatvTx::DatvTx(const DatvTxConfig& c)
    : cfg_(c), rs_(kRsParity, 0), il_(kIlBranches, kIlDepth, false), conv_(c.dvbsRate) {
    if (!(c.symbolRate > 0) || !(c.sampleRate > 0)) {
        why_ = "symbol and sample rates must be positive";
        return;
    }
    if (c.standard == Standard::DvbS2) {
        Pls p;
        p.modcod = c.modcod;
        p.shortFrame = c.shortFrame;
        p.pilots = c.pilots;
        if (!plsUsable(plsCode(p)) || c.modcod == kModcodDummy) {
            why_ = "no such MODCOD / frame size";
            return;
        }
    } else if (c.standard != Standard::DvbS) {
        why_ = "the standard must be DVB-S or DVB-S2";
        return;
    }
    // A transmitter that has been running: the interleaver full of null
    // packets (an empty one sends mostly zeros for 11 packets: a carrier).
    if (c.standard == Standard::DvbS)
        for (int g = 0; g < kPrimeGroups; ++g) dvbsGroup(false);
    pulse_.resize(static_cast<std::size_t>(kPulseSpan * kPulsePhases + 1));
    for (std::size_t i = 0; i < pulse_.size(); ++i)
        pulse_[i] = static_cast<float>(rrc(static_cast<double>(i) / kPulsePhases - kPulseSpan / 2, c.rollOff));
    valid_ = true;
}

void DatvTx::push(const std::uint8_t* ts, std::size_t bytes) { ts_.insert(ts_.end(), ts, ts + bytes); }

void DatvTx::takePacket(std::uint8_t* p) {
    for (;;) {
        const bool have = ts_.size() >= static_cast<std::size_t>(kPacket) && ts_.front() == kSync;
        if (!have) {
            // out of step or short: drop to the next sync byte, else a null packet
            while (!ts_.empty() && ts_.front() != kSync) ts_.pop_front();
            if (ts_.size() < static_cast<std::size_t>(kPacket)) {
                std::fill(p, p + kPacket, 0xFF);
                std::copy(kNullPacketHead, kNullPacketHead + 4, p);
                return;
            }
        }
        std::copy(ts_.begin(), ts_.begin() + kPacket, p);
        ts_.erase(ts_.begin(), ts_.begin() + kPacket);
        ++packets_;
        const int pid = (p[1] & 0x1F) << 8 | p[2];
        if (cfg_.standard == Standard::DvbS2 && cfg_.nullDeletion && pid == kNullPid && deletedNulls_ < kMaxDnp) {
            ++deletedNulls_;
            continue;
        }
        return;
    }
}

void DatvTx::generate(std::size_t n, std::vector<Cf>& out) {
    if (!valid_) {
        out.insert(out.end(), n, Cf(0, 0));
        return;
    }
    const double step = cfg_.symbolRate / cfg_.sampleRate;  // symbols per sample
    const int half = kPulseSpan / 2;
    for (std::size_t m = 0; m < n; ++m, ++sampleIndex_) {
        const double tau = static_cast<double>(sampleIndex_) * step;  // in symbols
        const long long last = static_cast<long long>(std::floor(tau)) + half;
        while (symbolsMade() <= last) more();
        const long long first = std::max(0LL, last - kPulseSpan + 1);
        Cf acc(0, 0);
        for (long long k = first; k <= last; ++k) {
            const double pos = (tau - static_cast<double>(k) + half) * kPulsePhases;  // into the table
            const int i = static_cast<int>(pos);
            if (i < 0 || i >= kPulseSpan * kPulsePhases) continue;
            const float f = static_cast<float>(pos - i);
            const float g = pulse_[i] + (pulse_[i + 1] - pulse_[i]) * f;
            acc += sym_[static_cast<std::size_t>(k - symBase_)] * g;
        }
        out.push_back(acc);
        // forget the symbols no later sample reaches
        const long long keep = static_cast<long long>(std::floor(tau)) - half - 1;
        while (symBase_ < keep && !sym_.empty()) {
            sym_.pop_front();
            ++symBase_;
        }
    }
}

void DatvTx::more() {
    if (cfg_.standard == Standard::DvbS) dvbsGroup(true);
    else s2Frame();
}

// ------------------------------------------------------------------ DVB-S

void DatvTx::dvbsGroup(bool send) {
    std::vector<unsigned char> bits;
    bits.reserve(static_cast<std::size_t>(kGroup * kRsPacket * 8));
    EnergyDispersal prbs;
    for (int k = 0; k < kGroup; ++k) {
        std::uint8_t p[kRsPacket];
        if (send) {
            takePacket(p);
        } else {
            std::fill(p, p + kPacket, 0xFF);
            std::copy(kNullPacketHead, kNullPacketHead + 4, p);
        }
        // energy dispersal: the PRBS restarts after the inverted sync byte and
        // runs on (unused) through the other sync bytes
        if (k == 0) {
            prbs.reset();
            p[0] = kSyncInverted;
        } else {
            prbs.next();
        }
        for (int i = 1; i < kPacket; ++i) p[i] ^= prbs.next();
        rs_.encode(p, kPacket, p + kPacket);
        for (int i = 0; i < kRsPacket; ++i) {
            const std::uint8_t b = il_.push(p[i]);
            for (int n = 7; n >= 0; --n) bits.push_back(static_cast<unsigned char>((b >> n) & 1));
        }
    }
    if (!send) return;
    conv_.encode(&bits[0], bits.size(), pendingBits_);
    std::size_t i = 0;
    for (; i + 1 < pendingBits_.size(); i += 2) sym_.push_back(dvbsSymbol(pendingBits_[i], pendingBits_[i + 1]));
    pendingBits_.erase(pendingBits_.begin(), pendingBits_.begin() + static_cast<std::ptrdiff_t>(i));
}

// ----------------------------------------------------------------- DVB-S2

// The next byte of the user-packet stream: each packet's sync byte replaced
// by the CRC-8 of the packet before (EN 302 307-1 5.1.4), and with null-packet
// deletion the count of nulls deleted before it after it (DNP).
std::uint8_t DatvTx::nextUnitByte() {
    if (unit_.empty()) {
        std::uint8_t p[kPacket];
        deletedNulls_ = 0;
        takePacket(p);
        unit_.push_back(crc_);
        std::uint8_t c = 0;
        for (int i = 1; i < kPacket; ++i) {
            unit_.push_back(p[i]);
            c = crc8Byte(c, p[i]);
        }
        crc_ = c;
        if (cfg_.nullDeletion) unit_.push_back(static_cast<std::uint8_t>(deletedNulls_));
        unitLen_ = static_cast<int>(unit_.size());
    }
    const std::uint8_t b = unit_.front();
    unit_.pop_front();
    return b;
}

void DatvTx::bbFrame(int kbch, std::vector<std::uint8_t>& bits) {
    bits.assign(static_cast<std::size_t>(kbch), 0);
    t2::BbHeader h;
    h.tsGs = 3;
    h.sisMis = true;  // single input stream
    h.ccmAcm = true;  // CCM
    h.npd = cfg_.nullDeletion;
    // RO: 0 = 0.35, 1 = 0.25, 2 = 0.20
    h.ext = cfg_.rollOff < 0.225 ? 2 : cfg_.rollOff < 0.3 ? 1 : 0;
    h.upl = kPacket * 8;
    h.dfl = kbch - 80;
    h.sync = kSync;
    h.syncd = unit_.empty() ? 0 : static_cast<int>(unit_.size()) * 8;
    if (cfg_.tamperBb) cfg_.tamperBb(h);
    t2::bbHeaderBits(h, &bits[0]);
    const int bytes = (kbch - 80) / 8;
    int o = 80;
    for (int j = 0; j < bytes; ++j) {
        const std::uint8_t b = nextUnitByte();
        for (int n = 7; n >= 0; --n) bits[o++] = (b >> n) & 1;
    }
    t2::bbScramble(&bits[0], kbch);
}

void DatvTx::s2Frame() {
    const bool dummy = cfg_.dummyEvery > 0 && frames_ % (cfg_.dummyEvery + 1) == cfg_.dummyEvery;
    Pls pls;
    pls.modcod = dummy ? kModcodDummy : cfg_.modcod;
    pls.shortFrame = dummy ? false : cfg_.shortFrame;
    pls.pilots = dummy ? false : cfg_.pilots;
    int code = plsCode(pls);
    if (cfg_.tamperPls) cfg_.tamperPls(code);
    Cf hdr[kPlHeaderSymbols];
    plHeader(code, hdr);
    sym_.insert(sym_.end(), hdr, hdr + kPlHeaderSymbols);
    ++frames_;

    std::vector<Cf> slots;  // the XFECFRAME
    if (dummy) {
        slots.assign(static_cast<std::size_t>(kDummySlots * kSlotSymbols), pilotSymbol());
    } else {
        ModCod mc;
        modcodInfo(cfg_.modcod, mc);
        const S2Fec f = s2Fec(cfg_.shortFrame, mc.rate);
        std::vector<std::uint8_t> bb, bc(static_cast<std::size_t>(f.kldpc)), cw(static_cast<std::size_t>(f.nldpc));
        bbFrame(f.kbch, bb);
        s2Bch(cfg_.shortFrame, mc.rate).encode(&bb[0], &bc[0]);
        s2Ldpc(cfg_.shortFrame, mc.rate).encode(&bc[0], &cw[0]);
        std::vector<int> pos;
        s2BitPositions(mc.mod, mc.rate, f.nldpc, pos);
        std::vector<Cf> pts;
        s2Constellation(mc.mod, mc.rate, pts);
        const int bps = bitsPerSymbol(mc.mod), n = f.nldpc / bps;
        slots.resize(static_cast<std::size_t>(n));
        for (int s = 0; s < n; ++s) {
            int label = 0;
            for (int i = 0; i < bps; ++i) label = label << 1 | cw[static_cast<std::size_t>(pos[s * bps + i])];
            slots[s] = pts[static_cast<std::size_t>(label)];
        }
    }
    // pilot blocks after every 16 slots (not after the last), then the PL
    // scrambling over everything after the header
    const std::vector<std::uint8_t>& scr = plScrambling(cfg_.goldN);
    const int nSlots = static_cast<int>(slots.size()) / kSlotSymbols;
    int i = 0;
    static const Cf kRot[4] = {Cf(1, 0), Cf(0, 1), Cf(-1, 0), Cf(0, -1)};
    for (int s = 0; s < nSlots; ++s) {
        for (int k = 0; k < kSlotSymbols; ++k, ++i)
            sym_.push_back(slots[static_cast<std::size_t>(s * kSlotSymbols + k)] * kRot[scr[static_cast<std::size_t>(i)]]);
        if (pls.pilots && (s + 1) % kPilotPeriodSlots == 0 && s + 1 < nSlots)
            for (int k = 0; k < kPilotBlockSymbols; ++k, ++i) sym_.push_back(pilotSymbol() * kRot[scr[static_cast<std::size_t>(i)]]);
    }
}

}  // namespace datv
}  // namespace dtv
