// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDvModem.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  FreeDvModem.h's Rx and Tx: how FreeDV wires its modems, FEC and text
//  channel for each voice mode, ported from codec2's freedv_1600.c,
//  freedv_700.c (the OFDM voice parts), interldpc.c and freedv_api.c (David
//  Rowe, LGPL-2.1; clone named in FreeDvInternal.h).
//
//  1600 (freedv_comptx_fdmdv_1600 / freedv_comprx_fdmdv_1600): a Codec2 1300
//  frame (52 bits) + 11 Golay parity bits over its 12 most important bits
//  (voicing, pitch and energy MSBs) + a spare bit = two 32-bit FDMDV frames.
//  The pilot's sync pattern marks which FDMDV frame is the second of a pair.
//  Voicing bit 2 carries the text channel, one bit a frame; the receiver
//  rebuilds it from its neighbours (codec2_rebuild_spare_bit).
//
//  700D/E (freedv_comptx_ofdm / freedv_comp_short_rx_ofdm): the codec
//  frames are the LDPC code's data bits; codeword to QPSK symbols, Golden
//  Prime interleaved, unique word and text symbols placed, one OFDM packet.
//  The receiver searches, demodulates every frame while in sync,
//  de-interleaves, LDPC-decodes with likelihoods from the symbols and the
//  pilots' amplitudes, and runs the sync state machine on the unique word.
//
//  Input scaling: codec2 receives 16-bit samples; here +/-1.0 maps to
//  +/-32768 and the modem's own scaling follows (1600: /825, OFDM: /32767).
// ============================================================================
#include "FreeDvModem.h"

#include "FreeDvInternal.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>

namespace dec {
namespace freedv {

using namespace detail;

const char* modeName(Mode m) {
    return m == Mode::Fdv1600 ? "1600" : m == Mode::Fdv700D ? "700D" : "700E";
}
const char* codec2ModeName(Mode m) { return m == Mode::Fdv1600 ? "1300" : "700C"; }
int codecBits(Mode m) { return m == Mode::Fdv1600 ? 52 : 28; }
int codecBytes(Mode m) { return (codecBits(m) + 7) / 8; }
int codecFramesPerModemFrame(Mode m) { return m == Mode::Fdv1600 ? 1 : m == Mode::Fdv700D ? 4 : 2; }
int samplesPerModemFrame(Mode m) { return m == Mode::Fdv1600 ? 320 : m == Mode::Fdv700D ? 1280 : 640; }

namespace {

const int kNc1600 = 16;
const int kSpareBit = 2;            // codec2_get_spare_bit_index(1300): v2, the third voicing bit
const float kInScale = 32768.0f;    // +/-1.0 <-> 16-bit samples

// freedv_pack / freedv_unpack (MSB first)
void packBits(unsigned char* bytes, const unsigned char* bits, int nbits) {
    std::memset(bytes, 0, (nbits + 7) / 8);
    for (int i = 0; i < nbits; i++) bytes[i / 8] = static_cast<unsigned char>(bytes[i / 8] | ((bits[i] & 1) << (7 - i % 8)));
}
void unpackBits(unsigned char* bits, const unsigned char* bytes, int nbits) {
    for (int i = 0; i < nbits; i++) bits[i] = (bytes[i / 8] >> (7 - i % 8)) & 1;
}

// The text channel's transmit side: freedv_api's varicode bit queue, fed
// from the text string the way its get_next_tx_char callback would be.
struct TextSource {
    std::string text;
    size_t pos;
    short bits[16];
    int nbits, index;
    TextSource() : pos(0), nbits(0), index(0) {}
    void nextChar() {
        if (text.empty()) return;   // no callback in freedv_api terms
        char c = text[pos];
        pos = (pos + 1) % text.size();
        nbits = varicodeEncode(c, bits, 12);
        index = 0;
    }
};

}  // namespace

// ============================================================================ Rx
struct Rx::Impl {
    struct Frame {
        std::vector<unsigned char> bits;
        FrameInfo info;
    };

    Mode mode;
    std::vector<float> buf;   // input not yet used, at 16-bit scale
    size_t bufPos;
    int nin;
    std::deque<Frame> frames;
    std::string text;
    VaricodeDecoder vdec;
    bool syncNow;
    float snr;

    // 1600
    std::unique_ptr<Fdmdv> fdmdv;
    Golay23 golay;
    int evenFrame;
    int fdmdvBits[2 * 2 * kNc1600];

    // 700D / 700E
    std::unique_ptr<Ofdm> ofdm;
    std::unique_ptr<Ldpc> ldpc;
    float statsSnr;

    explicit Impl(Mode m) : mode(m), bufPos(0), nin(0), syncNow(false), snr(0.0f), evenFrame(0), statsSnr(0.0f) {
        std::memset(fdmdvBits, 0, sizeof fdmdvBits);
        if (m == Mode::Fdv1600) {
            fdmdv.reset(new Fdmdv(kNc1600));
            nin = Fdmdv::kM;
        } else {
            ofdm.reset(new Ofdm(m == Mode::Fdv700E));
            ldpc.reset(new Ldpc(m == Mode::Fdv700E));
            nin = ofdm->nin;
            snr = -5.0f;
        }
    }

    void pushFrame(const unsigned char* bits, int nbits, const FrameInfo& info) {
        Frame f;
        f.bits.resize((nbits + 7) / 8);
        packBits(&f.bits[0], bits, nbits);
        f.info = info;
        frames.push_back(f);
        // a stalled reader must not grow memory without bound (about 40 s of speech)
        while (frames.size() > 1000) frames.pop_front();
    }

    void textBit(int b) {
        char c;
        if (vdec.bit(b, &c)) {
            text.push_back(c);
            if (text.size() > 4096) text.erase(0, text.size() - 4096);
        }
    }

    // freedv_comprx_fdmdv_1600
    void step1600(const float* x) {
        Cf in[Fdmdv::kMaxNin];
        const float scale = static_cast<float>(1.0 / Fdmdv::kScale);
        for (int i = 0; i < nin; i++) in[i] = fcmul(scale, cf(x[i], 0.0f));
        const int nb = fdmdv->bitsPerFrame();
        int bits[2 * kNc1600];
        int reliable = 0;
        fdmdv->demod(bits, &reliable, in, &nin);
        syncNow = fdmdv->sync();
        snr = fdmdv->snrDb();
        if (reliable == 1) evenFrame = 1;
        if (!syncNow) return;
        if (evenFrame == 0) {
            std::memcpy(fdmdvBits, bits, nb * sizeof(int));
        } else {
            std::memcpy(&fdmdvBits[nb], bits, nb * sizeof(int));
            const int ncodec = 52;
            int recd = 0;
            for (int i = 0; i < 8; i++) recd = (recd << 1) | (fdmdvBits[i] & 1);
            for (int i = 11; i < 15; i++) recd = (recd << 1) | (fdmdvBits[i] & 1);
            for (int i = ncodec; i < ncodec + 11; i++) recd = (recd << 1) | (fdmdvBits[i] & 1);
            int cw = golay.decode(recd);
            unsigned char payload[52];
            for (int i = 0; i < ncodec; i++) payload[i] = static_cast<unsigned char>(fdmdvBits[i] & 1);
            for (int i = 0; i < 8; i++) payload[i] = static_cast<unsigned char>((cw >> (22 - i)) & 1);
            for (int i = 8, j = 11; i < 12; i++, j++) payload[j] = static_cast<unsigned char>((cw >> (22 - i)) & 1);
            textBit(payload[kSpareBit]);
            // codec2_rebuild_spare_bit (1300): voiced if either neighbour is
            payload[kSpareBit] = static_cast<unsigned char>(payload[1] || payload[3]);
            FrameInfo info;
            info.corrected = Golay23::popcount(static_cast<unsigned>(recd ^ cw));
            info.ok = info.corrected == 0;
            info.snrDb = snr;
            pushFrame(payload, ncodec, info);
        }
        // free-wheels if the reliable sync bit fades
        evenFrame = evenFrame ? 0 : 1;
    }

    // freedv_comp_short_rx_ofdm
    void stepOfdm(const float* x) {
        Ofdm& o = *ofdm;
        std::vector<float> in(nin > 0 ? nin : 1);
        for (int i = 0; i < nin; i++) in[i] = x[i] / 32767.0f;
        unsigned char rxUw[64];
        std::memset(rxUw, 0, sizeof rxUw);
        syncNow = false;
        if (o.syncState == Ofdm::kSearch) {
            o.syncSearch(&in[0]);
            snr = -5.0f;
        }
        if (o.syncState == Ofdm::kSynced || o.syncState == Ofdm::kTrial) {
            const bool trial = o.syncState == Ofdm::kTrial;
            std::vector<int> rxBits(o.bitsPerFrame);
            o.demod(&rxBits[0], &in[0]);
            // np = 1: the packet is this frame's symbols
            const int nsyms = o.bitsPerPacket / o.bps;
            const std::vector<Cf>& rxSyms = o.rxNp;
            const std::vector<float>& rxAmps = o.rxAmp;
            o.extractUw(&rxSyms[0], rxUw);
            syncNow = true;

            const int npayloadBits = o.bitsPerPacket - o.nuwbits - o.ntxtbits;
            const int npayloadSyms = npayloadBits / o.bps;
            std::vector<Cf> payloadSyms(npayloadSyms), payloadSymsDe(npayloadSyms);
            std::vector<float> payloadAmps(npayloadSyms), payloadAmpsDe(npayloadSyms);
            short txtBits[8] = {0, 0, 0, 0, 0, 0, 0, 0};
            o.disassemblePacket(&rxSyms[0], &rxAmps[0], &payloadSyms[0], &payloadAmps[0], txtBits);
            gpDeinterleave(&payloadSymsDe[0], &payloadSyms[0], npayloadSyms);
            gpDeinterleave(&payloadAmpsDe[0], &payloadAmps[0], npayloadSyms);
            std::vector<float> llr(npayloadBits);
            const float esNo = 3.0f;   // freedv_700.c: fixed, "further work: estimate this"
            symbolsToLlrs(&llr[0], &payloadSymsDe[0], &payloadAmpsDe[0], esNo, o.meanAmp, npayloadSyms);
            std::vector<unsigned char> decoded(ldpc->codeLength());
            int pcc = 0;
            int iter = ldpc->decode(&decoded[0], &llr[0], &pcc);

            FrameInfo info;
            info.trialSync = trial;
            info.iterations = iter;
            info.ok = ldpc->satisfiedChecks(&decoded[0]) == ldpc->parityBits();
            int corrected = 0;
            for (int i = 0; i < ldpc->codeLength(); i++)
                if ((llr[i] < 0 ? 1 : 0) != decoded[i]) corrected++;
            info.corrected = corrected;
            info.fdvBitErrors = pcc != ldpc->parityBits();
            // ofdm_get_demod_stats: voice modes smooth, fast attack, slow decay
            float snr3k = o.snrFromEsno(o.esnoEst(&rxSyms[0], nsyms));
            if (snr3k > statsSnr)
                statsSnr = snr3k;
            else
                statsSnr = 0.9f * statsSnr + 0.1f * snr3k;
            snr = statsSnr;
            info.snrDb = snr;
            const int nframes = codecFramesPerModemFrame(mode);
            for (int k = 0; k < nframes; k++) pushFrame(&decoded[k * 28], 28, info);

            for (int k = 0; k < o.ntxtbits; k++) textBit(txtBits[k]);
        }
        nin = o.nin;
        o.syncStateMachine(rxUw);
    }

    void step(const float* x) {
        if (mode == Mode::Fdv1600)
            step1600(x);
        else
            stepOfdm(x);
    }
};

Rx::Rx(Mode mode) : impl_(new Impl(mode)) {}
Rx::~Rx() {}

Mode Rx::mode() const { return impl_->mode; }

void Rx::process(const float* x, std::size_t n) {
    Impl& d = *impl_;
    for (std::size_t i = 0; i < n; i++) {
        float v = x[i];
        if (!std::isfinite(v)) v = 0.0f;
        v *= kInScale;
        if (v > 32767.0f) v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        d.buf.push_back(v);
    }
    // nin can be 0 right after OFDM acquisition (the frame starts here); the
    // next step always asks for samples, so this loop ends
    for (int guard = 0; guard < 100000; guard++) {
        if (d.buf.size() - d.bufPos < static_cast<size_t>(d.nin)) break;
        const float* p = d.buf.empty() ? 0 : &d.buf[0] + d.bufPos;
        size_t used = static_cast<size_t>(d.nin);
        d.step(p);
        d.bufPos += used;
    }
    if (d.bufPos > 0 && d.bufPos * 2 >= d.buf.size()) {
        d.buf.erase(d.buf.begin(), d.buf.begin() + static_cast<std::ptrdiff_t>(d.bufPos));
        d.bufPos = 0;
    }
}

bool Rx::takeFrame(std::vector<unsigned char>& codecBits, FrameInfo* info) {
    Impl& d = *impl_;
    if (d.frames.empty()) return false;
    codecBits.swap(d.frames.front().bits);
    if (info) *info = d.frames.front().info;
    d.frames.pop_front();
    return true;
}

std::size_t Rx::pendingFrames() const { return impl_->frames.size(); }
bool Rx::sync() const { return impl_->syncNow; }
float Rx::snrDb() const { return impl_->snr; }

float Rx::freqOffsetHz() const {
    const Impl& d = *impl_;
    return d.mode == Mode::Fdv1600 ? d.fdmdv->foff() : d.ofdm->foffEstHz;
}

std::string Rx::takeText() {
    std::string s;
    s.swap(impl_->text);
    return s;
}

void Rx::reset() { impl_.reset(new Impl(impl_->mode)); }

// ============================================================================ Tx
struct Tx::Impl {
    Mode mode;
    TextSource textSrc;
    std::vector<unsigned char> payload;   // unpacked codec bits of the modem frame being filled
    int framesIn;
    // 1600
    std::unique_ptr<Fdmdv> fdmdv;
    Golay23 golay;
    // 700D / 700E
    std::unique_ptr<Ofdm> ofdm;
    std::unique_ptr<Ldpc> ldpc;

    explicit Impl(Mode m) : mode(m), payload(codecBits(m) * codecFramesPerModemFrame(m), 0), framesIn(0) {
        if (m == Mode::Fdv1600) {
            fdmdv.reset(new Fdmdv(kNc1600));
        } else {
            ofdm.reset(new Ofdm(m == Mode::Fdv700E));
            ldpc.reset(new Ldpc(m == Mode::Fdv700E));
        }
    }

    // freedv_comptx_fdmdv_1600
    void mod1600(std::vector<float>& out) {
        if (textSrc.nbits) {
            payload[kSpareBit] = static_cast<unsigned char>(textSrc.bits[textSrc.index++]);
            textSrc.nbits--;
        }
        if (textSrc.nbits == 0) textSrc.nextChar();
        int data = 0;
        for (int i = 0; i < 8; i++) data = (data << 1) | payload[i];
        for (int i = 11; i < 15; i++) data = (data << 1) | payload[i];
        int cw = golay.encode(data);
        int txBits[64];
        int i = 0;
        for (; i < 52; i++) txBits[i] = payload[i];
        for (int j = 0; i < 52 + 11; i++, j++) txBits[i] = (cw >> (10 - j)) & 1;
        txBits[i] = 0;   // spare
        Cf tx[2 * Fdmdv::kM];
        int syncBit;
        fdmdv->mod(tx, txBits, &syncBit);
        fdmdv->mod(tx + Fdmdv::kM, txBits + fdmdv->bitsPerFrame(), &syncBit);
        for (int k = 0; k < 2 * Fdmdv::kM; k++) {
            Cf s = fcmul(static_cast<float>(Fdmdv::kScale), tx[k]);
            out.push_back(s.r / kInScale);
        }
    }

    // freedv_comptx_ofdm + ofdm_ldpc_interleave_tx
    void modOfdm(std::vector<float>& out) {
        Ofdm& o = *ofdm;
        unsigned char txt[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        for (int k = 0; k < o.ntxtbits; k++) {
            if (textSrc.nbits == 0) textSrc.nextChar();
            if (textSrc.nbits) {
                txt[k] = static_cast<unsigned char>(textSrc.bits[textSrc.index++]);
                textSrc.nbits--;
            }
        }
        const int ndata = ldpc->dataBits();
        const int ncoded = ldpc->codeLength();
        std::vector<unsigned char> codeword(ncoded);
        for (int i = 0; i < ndata; i++) codeword[i] = payload[i];
        ldpc->encode(&payload[0], &codeword[ndata]);
        const int nsyms = ncoded / o.bps;
        std::vector<Cf> syms(nsyms), symsInter(nsyms);
        for (int s = 0, i = 0; i < nsyms; s += 2, i++) syms[i] = qpskMod(codeword[s + 1], codeword[s]);
        gpInterleave(&symsInter[0], &syms[0], nsyms);
        std::vector<Cf> packet(o.bitsPerPacket / o.bps);
        o.assemblePacketSymbols(&packet[0], &symsInter[0], txt);
        std::vector<Cf> tx(o.np * o.samplesPerFrame);
        o.txFrame(&tx[0], &packet[0]);
        for (size_t k = 0; k < tx.size(); k++) out.push_back(tx[k].r / kInScale);
    }
};

Tx::Tx(Mode mode) : impl_(new Impl(mode)) {}
Tx::~Tx() {}

Mode Tx::mode() const { return impl_->mode; }

void Tx::setText(const std::string& text) {
    impl_->textSrc.text = text;
    if (impl_->textSrc.pos >= text.size()) impl_->textSrc.pos = 0;
}

void Tx::setClip(bool on) {
    if (impl_->ofdm) impl_->ofdm->clipEn = on;
}

std::size_t Tx::putFrame(const unsigned char* codecBitsIn, std::vector<float>& out) {
    Impl& d = *impl_;
    const int nb = codecBits(d.mode);
    unpackBits(&d.payload[d.framesIn * nb], codecBitsIn, nb);
    if (++d.framesIn < codecFramesPerModemFrame(d.mode)) return 0;
    d.framesIn = 0;
    size_t before = out.size();
    if (d.mode == Mode::Fdv1600)
        d.mod1600(out);
    else
        d.modOfdm(out);
    return out.size() - before;
}

}  // namespace freedv
}  // namespace dec
