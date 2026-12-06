// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/IsdbtTx.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The one-seg test modulator (see IsdbtTx.h).  Byte layout as gr-isdbt
//  (and the stations it receives): the sync byte passes byte-interleaver
//  branch 11, the dispersal starts on the byte after a sync.
// ============================================================================
#include "IsdbtTx.h"
#include "dsp/Fft.h"

#include <cmath>

namespace dtv {
namespace isdbt {

IsdbtTx::IsdbtTx(const TxConfig& c)
    : cfg_(c),
      fft_(oneSegFft(c.mode)),
      N_(segmentCarriers(c.mode)),
      Nd_(dataCarriers(c.mode)),
      bits_(bitsPerSymbol(c.mod)),
      ppf_(isdbt::packetsPerFrame(c.mode, c.mod, c.rate)),
      rs_(16, 0),
      byteIl_(12, 17, false),
      enc_(c.rate),
      packetCount_(0),
      symbolInFrame_(0),
      frame_(0),
      rng_(c.seed * 2654435761u + 1) {
    dispersal_ = dispersalTable(ppf_);
    byteIl_.setBranch(11);  // the first byte is a sync byte
    bitLanes_.resize(static_cast<std::size_t>(bits_));
    for (int i = 0; i < bits_; ++i) bitLanes_[static_cast<std::size_t>(i)].assign(static_cast<std::size_t>(120 * i / (bits_ - 1)), 0);
    const int I = interleaveLength(c.mode, c.interleave);
    timeIl_.resize(static_cast<std::size_t>(Nd_));
    for (int k = 0; k < Nd_; ++k) timeIl_[static_cast<std::size_t>(k)].assign(static_cast<std::size_t>(I * ((5 * k) % 96)), cf(0, 0));
    const SegmentLayout& s = segment0(c.mode);
    tmccState_.assign(s.tmcc.size(), 0);
    acState_.assign(s.ac.size(), 0);
    std::fill(tmccWord_, tmccWord_ + 204, 0);
}

void IsdbtTx::putPackets(const unsigned char* ts, std::size_t packets) { queue_.insert(queue_.end(), ts, ts + 188 * packets); }

void IsdbtTx::nextPacket() {
    unsigned char p[204];
    if (queue_.size() >= 188) {
        for (int i = 0; i < 188; ++i) p[i] = queue_[static_cast<std::size_t>(i)];
        queue_.erase(queue_.begin(), queue_.begin() + 188);
    } else {
        p[0] = 0x47;
        p[1] = 0x1f;
        p[2] = 0xff;
        p[3] = 0x10;
        for (int i = 4; i < 188; ++i) p[i] = 0xff;
    }
    p[0] = 0x47;
    rs_.encode(p, 188, p + 188);
    const unsigned char* d = &dispersal_[static_cast<std::size_t>(packetCount_ % ppf_) * 203];
    for (int i = 1; i < 204; ++i) p[i] ^= d[i - 1];
    ++packetCount_;
    std::vector<unsigned char> bits;
    bits.reserve(204 * 8);
    for (int i = 0; i < 204; ++i) {
        const unsigned char b = byteIl_.push(p[i]);
        for (int k = 7; k >= 0; --k) bits.push_back(static_cast<unsigned char>((b >> k) & 1u));
    }
    std::vector<unsigned char> out;
    enc_.encode(&bits[0], bits.size(), out);
    coded_.insert(coded_.end(), out.begin(), out.end());
}

void IsdbtTx::needBits(std::size_t n) {
    while (coded_.size() < n) nextPacket();
}

void IsdbtTx::modulate(int symbols, std::vector<cf>& iq) {
    const SegmentLayout& s = segment0(cfg_.mode);
    const short* perm = randomPerm(cfg_.mode);
    dsp::detail::Fft fft(fft_);
    const int ng = fft_ / cfg_.guard;
    const float scale = 1.0f / std::sqrt(static_cast<float>(cfg_.neighbours ? fft_ * 0.85f : N_));
    std::vector<cf> carriers(static_cast<std::size_t>(Nd_)), slots(static_cast<std::size_t>(Nd_)), X(static_cast<std::size_t>(fft_));
    for (int sym = 0; sym < symbols; ++sym) {
        if (symbolInFrame_ == 0) {
            Tmcc t;
            t.partialReception = true;
            t.layer[0].used = true;
            t.layer[0].mod = cfg_.mod;
            t.layer[0].rate = cfg_.rate;
            t.layer[0].interleave = cfg_.interleave;
            t.layer[0].segments = 1;
            tmccEncode(t, (frame_ & 1) != 0, tmccWord_);
        }
        // Data: coded bits through the bit interleaver, mapped.
        needBits(static_cast<std::size_t>(Nd_ * bits_));
        for (int c = 0; c < Nd_; ++c) {
            unsigned word = 0;
            for (int b = 0; b < bits_; ++b) {
                std::deque<unsigned char>& lane = bitLanes_[static_cast<std::size_t>(b)];
                lane.push_back(coded_.front());
                coded_.pop_front();
                word = word << 1 | lane.front();
                lane.pop_front();
            }
            const cf v = mapSymbol(cfg_.mod, word);
            std::deque<cf>& d = timeIl_[static_cast<std::size_t>(c)];
            d.push_back(v);
            carriers[static_cast<std::size_t>(c)] = d.front();
            d.pop_front();
        }
        for (int c = 0; c < Nd_; ++c) slots[static_cast<std::size_t>(perm[c])] = carriers[static_cast<std::size_t>(c)];

        // The segment's carriers.
        std::fill(X.begin(), X.end(), cf(0, 0));
        const int phase = symbolInFrame_ % 4;
        std::vector<cf> seg(static_cast<std::size_t>(N_), cf(0, 0));
        const std::vector<int>& data = s.data[static_cast<std::size_t>(phase)];
        for (std::size_t j = 0; j < data.size(); ++j) seg[static_cast<std::size_t>(data[j])] = slots[j];
        const std::vector<int>& sp = s.sp[static_cast<std::size_t>(phase)];
        for (std::size_t j = 0; j < sp.size(); ++j) seg[static_cast<std::size_t>(sp[j])] = pilotValue(s.w[static_cast<std::size_t>(sp[j])]);
        for (std::size_t j = 0; j < s.tmcc.size(); ++j) {
            const int k = s.tmcc[j];
            unsigned char& st = tmccState_[j];
            st = symbolInFrame_ == 0 ? s.w[static_cast<std::size_t>(k)] : static_cast<unsigned char>(st ^ tmccWord_[symbolInFrame_]);
            seg[static_cast<std::size_t>(k)] = pilotValue(st);
        }
        for (std::size_t j = 0; j < s.ac.size(); ++j) {
            const int k = s.ac[j];
            unsigned char& st = acState_[j];
            st = symbolInFrame_ == 0 ? s.w[static_cast<std::size_t>(k)] : st;  // AC data: all zero
            seg[static_cast<std::size_t>(k)] = pilotValue(st);
        }
        for (int k = 0; k < N_; ++k) X[static_cast<std::size_t>((k - N_ / 2 + fft_) % fft_)] = seg[static_cast<std::size_t>(k)];
        if (cfg_.neighbours) {
            for (int off = N_ / 2; off < fft_ / 2 - fft_ / 64; ++off) {
                for (int side = 0; side < 2; ++side) {
                    rng_ = rng_ * 1103515245u + 12345u;
                    const int bin = side ? (off + fft_) % fft_ : (fft_ - off - 1) % fft_;
                    X[static_cast<std::size_t>(bin)] = mapSymbol(Modulation::Qpsk, (rng_ >> 16) & 3u);
                }
            }
        }
        // Inverse FFT: conjugate, forward, conjugate.
        for (int i = 0; i < fft_; ++i) X[static_cast<std::size_t>(i)] = std::conj(X[static_cast<std::size_t>(i)]);
        fft.forward(&X[0]);
        const std::size_t at = iq.size();
        iq.resize(at + static_cast<std::size_t>(fft_ + ng));
        for (int i = 0; i < fft_; ++i) iq[at + static_cast<std::size_t>(ng + i)] = std::conj(X[static_cast<std::size_t>(i)]) * scale;
        for (int i = 0; i < ng; ++i) iq[at + static_cast<std::size_t>(i)] = iq[at + static_cast<std::size_t>(fft_ + i)];

        if (++symbolInFrame_ == 204) {
            symbolInFrame_ = 0;
            ++frame_;
        }
    }
}

}  // namespace isdbt
}  // namespace dtv
