// Dvbt2Tx.cpp - see Dvbt2Tx.h (ETSI EN 302 755; the test modulator).

#include "Dvbt2Tx.h"

#include "dsp/Fft.h"

#include <cmath>
#include <map>

namespace dtv {
namespace t2 {

namespace {

int s2Field1(int fft, int guard) {
    const bool g19 = guard == G1_128 || guard == G19_128 || guard == G19_256;
    switch (fft) {
    case 2048: return 0;
    case 8192: return g19 ? 6 : 1;
    case 4096: return 2;
    case 1024: return 3;
    case 16384: return 4;
    default: return g19 ? 7 : 5;
    }
}

std::uint8_t crc8Byte(std::uint8_t crc, std::uint8_t b) {
    for (int i = 7; i >= 0; --i) {
        const unsigned top = ((crc >> 7) ^ (b >> i)) & 1u;
        crc = static_cast<std::uint8_t>(crc << 1);
        if (top) crc ^= 0xD5;
    }
    return crc;
}

}  // namespace

Dvbt2Tx::Dvbt2Tx(const TxConfig& c) : cfg_(c), f_(c.shape) {
    f_.papr = PaprNone;
    if (!derive(f_)) {
        why_ = "frame: " + f_.why;
        return;
    }
    if (c.plps.empty()) {
        why_ = "no PLP";
        return;
    }
    pre_.type = 0;
    pre_.bwtExt = f_.extended;
    pre_.s1 = 0;
    pre_.s2 = s2Field1(f_.fft, f_.guard) << 1;
    pre_.guard = f_.guard;
    pre_.papr = 0;
    pre_.l1Mod = c.l1Mod;
    pre_.l1Cod = 0;
    pre_.l1FecType = 0;
    pre_.pilotPattern = f_.pp - 1;
    pre_.cellId = c.cellId;
    pre_.networkId = c.networkId;
    pre_.t2SystemId = c.t2SystemId;
    pre_.numT2Frames = c.numT2Frames;
    pre_.numDataSymbols = f_.dataSymbols;
    pre_.numRf = 1;
    pre_.t2Version = 2;
    int start = 0;
    for (std::size_t i = 0; i < c.plps.size(); ++i) {
        PlpState p;
        p.cfg = c.plps[i];
        const FecParams fp = fecParams(p.cfg.size, p.cfg.rate);
        if (!fp.valid || bitsPerCell(p.cfg.mod) == 0 || p.cfg.blocks <= 0) {
            why_ = "PLP parameters";
            return;
        }
        p.cellsPerBlock = fp.nldpc / bitsPerCell(p.cfg.mod);
        p.start = start;
        start += p.cellsPerBlock * p.cfg.blocks;
        plps_.push_back(p);
    }
    std::vector<std::uint8_t> post;
    L1Post lp;
    for (std::size_t i = 0; i < plps_.size(); ++i) {
        PlpInfo q;
        q.id = plps_[i].cfg.id;
        q.numBlocksMax = plps_[i].cfg.blocks;
        lp.plps.push_back(q);
    }
    l1PostBits(lp, 1, false, post);
    postCells_ = l1PostCells(static_cast<int>(post.size()), c.l1Mod, f_.np2);
    if (postCells_ <= 0) {
        why_ = "L1-post";
        return;
    }
    pre_.l1PostSize = postCells_;
    pre_.l1PostInfoSize = static_cast<int>(post.size()) - 32;
    cellLayout(f_, postCells_, layout_);
    if (start > static_cast<int>(layout_.data.size())) {
        why_ = "the PLPs need more cells than the frame has";
        return;
    }
    valid_ = true;
}

void Dvbt2Tx::push(std::size_t p, const std::uint8_t* ts, std::size_t bytes) {
    if (p < plps_.size()) plps_[p].ts.insert(plps_[p].ts.end(), ts, ts + bytes);
}

void Dvbt2Tx::bbFrame(PlpState& p, std::vector<std::uint8_t>& bits) {
    const FecParams fp = fecParams(p.cfg.size, p.cfg.rate);
    bits.assign(static_cast<std::size_t>(fp.kbch), 0);
    BbHeader h;
    h.hem = p.cfg.hem;
    h.isi = p.cfg.id;
    h.sisMis = plps_.size() > 1;
    h.upl = p.cfg.hem ? 0 : 188 * 8;
    h.sync = p.cfg.hem ? 0 : 0x47;
    h.dfl = fp.kbch - 80;
    h.syncd = p.count == 0 ? 0 : (188 - p.count) * 8;
    if (cfg_.tamperBb) cfg_.tamperBb(h);
    bbHeaderBits(h, &bits[0]);
    int o = 80;
    const int bytes = (fp.kbch - 80) / 8;
    for (int j = 0; j < bytes; ++j) {
        std::uint8_t b;
        if (p.count == 0) {
            if (p.ts.size() < 188 || p.ts.front() != 0x47) {  // short of packets: a null packet
                static const std::uint8_t nul[4] = {0x47, 0x1F, 0xFF, 0x10};
                p.ts.insert(p.ts.begin(), 188 - 4, 0xFF);
                p.ts.insert(p.ts.begin(), nul, nul + 4);
            }
            p.ts.pop_front();
            p.count = 1;
            if (p.cfg.hem) {
                --j;
                continue;
            }
            b = p.crc;
            p.crc = 0;
        } else {
            b = p.ts.front();
            p.ts.pop_front();
            p.crc = crc8Byte(p.crc, b);
            p.count = (p.count + 1) % 188;
        }
        for (int n = 7; n >= 0; --n) bits[o++] = (b >> n) & 1;
    }
    bbScramble(&bits[0], fp.kbch);
}

void Dvbt2Tx::plpCells(PlpState& p, std::vector<Cf>& out) {
    const FecParams fp = fecParams(p.cfg.size, p.cfg.rate);
    const int eta = bitsPerCell(p.cfg.mod), cells = p.cellsPerBlock, blocks = p.cfg.blocks;
    std::vector<int> perm, l0;
    bitPermutation(p.cfg.size, p.cfg.rate, p.cfg.mod, perm);
    cellPermutation(p.cfg.size, p.cfg.mod, l0);
    std::vector<Cf> pts;
    constellation(p.cfg.mod, p.cfg.rotated, pts);
    const Bch& bch = bchCode(p.cfg.size, p.cfg.rate);
    const LdpcCode& ldpc = ldpcCode(p.cfg.size, p.cfg.rate);
    std::vector<std::uint8_t> bb, bc(static_cast<std::size_t>(fp.kldpc)), cw(static_cast<std::size_t>(fp.nldpc));
    std::vector<Cf> mapped(static_cast<std::size_t>(cells)), ti(static_cast<std::size_t>(cells) * blocks);
    // FEC blocks per TI block (small ones first, as the standard splits them)
    const int nti = p.cfg.tiBlocks <= 0 ? blocks : p.cfg.tiBlocks;
    const int small = blocks / nti, big = (blocks + nti - 1) / nti, nBig = blocks % nti;
    int r = 0, inTi = 0, tiIndex = 0, index = 0;
    for (int b = 0; b < blocks; ++b) {
        bbFrame(p, bb);
        bch.encode(bb.data(), bc.data());
        ldpc.encode(bc.data(), cw.data());
        for (int c = 0; c < cells; ++c) {
            int v = 0;
            for (int i = 0; i < eta; ++i) v = (v << 1) | cw[perm[c * eta + i]];
            mapped[c] = pts[v];
        }
        if (p.cfg.rotated) {  // Q delay: each cell's Q from the one before (cyclic in the block)
            std::vector<Cf> m2(mapped);
            for (int c = 0; c < cells; ++c) mapped[c] = Cf(m2[c].real(), m2[(c + cells - 1) % cells].imag());
        }
        const int blocksThisTi = (tiIndex < nti - nBig) ? small : big;
        const int shift = cellShift(p.cfg.size, p.cfg.mod, r);
        for (int w = 0; w < cells; ++w) ti[index + (l0[w] + shift) % cells] = mapped[w];
        index += cells;
        ++r;
        if (++inTi == (p.cfg.tiBlocks <= 0 ? 1 : blocksThisTi)) {
            inTi = 0;
            r = 0;
            ++tiIndex;
        }
    }
    if (p.cfg.tiBlocks <= 0) {
        out.insert(out.end(), ti.begin(), ti.end());
        return;
    }
    int base = 0;
    for (int s = 0; s < nti; ++s) {
        const int nb = s < nti - nBig ? small : big, cols = 5 * nb, rows = cells / 5;
        for (int k = 0; k < rows; ++k)
            for (int w = 0; w < cols; ++w) out.push_back(ti[base + rows * w + k]);
        base += rows * cols;
    }
}

void Dvbt2Tx::symbol(int l, const std::vector<Cf>& frameCells, std::vector<Cf>& out) {
    const int n = symbolCells(f_, l), first = symbolFirstCell(f_, l);
    std::vector<int> h;
    freqPermutation(f_.fft, n, (l % 2) != 0, h);
    std::vector<std::uint8_t> map;
    carrierMap(f_, l, map);
    std::vector<Cf> X(static_cast<std::size_t>(f_.fft), Cf(0, 0));
    int q = 0;
    const int half = (f_.cps - 1) / 2;
    for (int k = 0; k < f_.cps; ++k) {
        const int bin = (k - half + f_.fft) % f_.fft;
        if (map[k] == CData) {
            X[bin] = q < n ? frameCells[first + h[q]] : Cf(0, 0);
            ++q;
        } else {
            X[bin] = Cf(pilotValue(f_, l, k, map[k]), 0);
        }
    }
    for (std::size_t i = 0; i < X.size(); ++i) X[i] = std::conj(X[i]);
    dsp::detail::Fft fft(f_.fft);
    fft.forward(&X[0]);
    const float s = 5.f / std::sqrt(27.f * f_.cps);
    for (std::size_t i = 0; i < X.size(); ++i) X[i] = std::conj(X[i]) * s;
    out.insert(out.end(), X.end() - f_.gi, X.end());
    out.insert(out.end(), X.begin(), X.end());
}

void Dvbt2Tx::frame(std::vector<Cf>& out) {
    if (!valid_) return;
    std::vector<Cf> cells(static_cast<std::size_t>(f_.frameCells()), Cf(0, 0));
    std::vector<std::uint8_t> bits;
    std::vector<Cf> l1;
    L1Post lp;
    lp.frameIdx = frameIdx_ % std::max(1, cfg_.numT2Frames);
    lp.rf.push_back(std::make_pair(0, cfg_.frequency));
    for (std::size_t i = 0; i < plps_.size(); ++i) {
        const TxPlp& c = plps_[i].cfg;
        PlpInfo q;
        q.id = c.id;
        q.type = 1;
        q.payload = 3;
        q.cod = static_cast<int>(c.rate);
        q.mod = c.mod;
        q.rotation = c.rotated;
        q.fecType = c.size == FecSize::Normal ? 1 : 0;
        q.numBlocksMax = c.blocks;
        q.frameInterval = 1;
        q.tiLength = c.tiBlocks;
        q.tiType = false;
        q.plpMode = c.hem ? 2 : 1;
        q.start = plps_[i].start;
        q.numBlocks = c.blocks;
        lp.plps.push_back(q);
    }
    L1Pre pre = pre_;
    if (cfg_.tamper) cfg_.tamper(pre, lp);
    l1PreBits(pre, bits);
    encodeL1Pre(bits, l1);
    for (int i = 0; i < 1840; ++i) cells[layout_.l1pre[i]] = l1[i];
    l1PostBits(lp, 1, false, bits);
    encodeL1Post(bits, cfg_.l1Mod, f_.np2, l1);
    for (int i = 0; i < postCells_ && i < static_cast<int>(l1.size()); ++i) cells[layout_.l1post[i]] = l1[i];
    int used = 0;
    for (std::size_t i = 0; i < plps_.size(); ++i) {
        std::vector<Cf> pc;
        plpCells(plps_[i], pc);
        for (std::size_t j = 0; j < pc.size(); ++j) cells[layout_.data[plps_[i].start + j]] = pc[j];
        used = plps_[i].start + static_cast<int>(pc.size());
    }
    // Dummy cells: the PRBS as BPSK.
    std::vector<std::uint8_t> d(layout_.data.size() - used, 0);
    if (!d.empty()) bbScramble(&d[0], static_cast<int>(d.size()));
    for (std::size_t j = 0; j < d.size(); ++j) cells[layout_.data[used + j]] = Cf(d[j] ? -1.f : 1.f, 0);
    last_ = cells;
    std::vector<Cf> p1;
    p1Symbol(pre_.s1, pre_.s2, p1);
    out.insert(out.end(), p1.begin(), p1.end());
    for (int l = 0; l < f_.symbols(); ++l) symbol(l, cells, out);
    ++frameIdx_;
}

}  // namespace t2
}  // namespace dtv
