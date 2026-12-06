// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_dtv.cpp
//  Layer:  Tests
//
//  What this file does
//  -------------------
//  Self-checking test of the digital-TV library (src/dtv/):
//    - FEC: the K = 7 code and Viterbi at every rate, clean and with noise
//      (and the channel bit-error count), Reed-Solomon (204,188) with 8
//      errors corrected and 9 refused, the byte interleaver pair's delay,
//      the energy-dispersal PRBS, the MPEG CRC-32;
//    - the transport stream: a multiplex built by TsMux (PAT, PMT, SDT, NIT,
//      EIT now / next, TOT, PES with PTS / DTS and PCR) read back by TsDemux
//      in uneven pieces after garbage; a bad CRC refused, a lost packet
//      counted, SI text in ISO 8859-15;
//    - ISDB-T: the TMCC word and its parity; the one-seg chain end to end
//      (IsdbtTx -> impairments -> IsdbtRx): numbered packets must come back
//      byte for byte and in order, in every mode, with every guard and
//      modulation, through noise, a frequency offset of tens of kHz, a
//      sample-clock offset and an echo;
//    - H.264: three Constrained Baseline clips made with x264 (tests/data/
//      dtv) decode to pictures whose MD5s equal ffmpeg's, frame by frame
//      (I and P slices, several references, all partitions, several
//      slices, cropping, deblocking on / off / with offsets); a damaged
//      stream (flipped bits, cut NAL units) decodes without crashing.
//    - LATM / LOAS: AAC-LC and HE-AAC v2 clips (ffmpeg) parsed in odd pieces
//      after garbage and decoded by codec::AacDecoder to ffmpeg's length and
//      level; the same units rewrapped as ADTS; damaged LOAS survives;
//    - ISDB-T TV end to end: a transport stream with an H.264 picture, HE-AAC
//      v2 sound and the SI (PAT, PMT, SDT, NIT, EIT now / next, TOT) paced
//      in real time through IsdbtTx, at 2.03 MS/s with the channel a quarter
//      of the rate up (as the app tunes), noise and a frequency error, into
//      dec::makeDecoder(Kind::Isdbt): the service, network, programme guide
//      and clock read; every picture shown bit-exact and due by the sound's
//      clock; the sound's length and level.
//      Run from the repository root (it reads tests/data/dtv).
//  ./bin/test_dtv h264 | latm | tv runs one part.
// ============================================================================
#include "../src/dtv/Fec.h"
#include "../src/dtv/H264.h"
#include "../src/dtv/Latm.h"
#include "../src/codecs/Aac.h"
#include "../src/decoders/IsdbtTv.h"
#include "../src/dsp/DspCommon.h"
#include "../src/dtv/Ts.h"
#include "../src/dtv/IsdbtRx.h"
#include "../src/dtv/IsdbtTx.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

namespace {

int failures = 0, checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
}

// Encodes n random bits at rate r, sends them as +-1 with Gaussian noise of
// deviation sigma, decodes; the number of decoded bits that differ.
int viterbiErrors(dtv::CodeRate r, std::size_t n, double sigma, unsigned seed, double* channelBer = 0) {
    std::mt19937 rng(seed);
    std::vector<unsigned char> bits(n), coded;
    for (std::size_t i = 0; i < n; ++i) bits[i] = static_cast<unsigned char>(rng() & 1u);
    dtv::ConvEncoder enc(r);
    enc.encode(&bits[0], n, coded);
    std::normal_distribution<double> noise(0.0, sigma);
    std::vector<float> soft(coded.size());
    for (std::size_t i = 0; i < coded.size(); ++i) soft[i] = static_cast<float>((coded[i] ? 1.0 : -1.0) + (sigma > 0 ? noise(rng) : 0.0));
    dtv::Depuncturer dep(r);
    dtv::Viterbi vit;
    std::vector<float> pairs;
    std::vector<unsigned char> out;
    // In uneven pieces, to exercise the streaming.
    std::size_t at = 0, piece = 1;
    while (at < soft.size()) {
        const std::size_t m = std::min(piece, soft.size() - at);
        pairs.clear();
        dep.process(&soft[at], m, pairs);
        vit.decode(pairs.empty() ? 0 : &pairs[0], pairs.size() / 2, out);
        at += m;
        piece = piece * 3 % 997 + 1;
    }
    vit.flush(out);
    if (channelBer) *channelBer = vit.channelBits() ? double(vit.channelErrors()) / double(vit.channelBits()) : 0.0;
    if (out.size() != n) return -1;
    int errs = 0;
    for (std::size_t i = 0; i < n; ++i) errs += out[i] != bits[i];
    return errs;
}

void testViterbi() {
    const dtv::CodeRate rates[] = {dtv::CodeRate::R1_2, dtv::CodeRate::R2_3, dtv::CodeRate::R3_4, dtv::CodeRate::R5_6,
                                   dtv::CodeRate::R7_8};
    for (int i = 0; i < 5; ++i) {
        const std::string name = dtv::codeRateName(rates[i]);
        check(viterbiErrors(rates[i], 20000, 0.0, 1 + i) == 0, "Viterbi " + name + ": clean, every bit back");
    }
    // Theory (soft decisions, K = 7): rate 1/2 at Eb/N0 3.1 dB gives a BER
    // near 1e-4; rate 2/3 at 3.9 dB about the same; well above, none.
    double ber = 0;
    char buf[96];
    const int e12 = viterbiErrors(dtv::CodeRate::R1_2, 50000, 0.7, 11, &ber);
    std::snprintf(buf, sizeof buf, "Viterbi 1/2: Eb/N0 3.1 dB, %d errors in 50000 (about 1e-4)", e12);
    check(e12 >= 0 && e12 < 50, buf);
    std::snprintf(buf, sizeof buf, "Viterbi 1/2: channel BER counted %.3f (expected about 0.077)", ber);
    check(ber > 0.06 && ber < 0.095, buf);
    const int e23 = viterbiErrors(dtv::CodeRate::R2_3, 50000, 0.55, 12);
    std::snprintf(buf, sizeof buf, "Viterbi 2/3: Eb/N0 3.9 dB, %d errors in 50000", e23);
    check(e23 >= 0 && e23 < 50, buf);
    check(viterbiErrors(dtv::CodeRate::R1_2, 50000, 0.5, 14) == 0, "Viterbi 1/2: Eb/N0 6 dB, no errors");
    check(viterbiErrors(dtv::CodeRate::R2_3, 50000, 0.42, 15) == 0, "Viterbi 2/3: Eb/N0 6.3 dB, no errors");
    const int e78 = viterbiErrors(dtv::CodeRate::R7_8, 50000, 0.4, 13);
    std::snprintf(buf, sizeof buf, "Viterbi 7/8: noise sigma 0.4, %d errors in 50000", e78);
    check(e78 >= 0 && e78 < 50, buf);
}

void testReedSolomon() {
    dtv::ReedSolomon rs(16, 0);
    std::mt19937 rng(5);
    unsigned char pkt[204];
    for (int i = 0; i < 188; ++i) pkt[i] = static_cast<unsigned char>(rng());
    pkt[0] = 0x47;
    rs.encode(pkt, 188, pkt + 188);
    unsigned char c[204];
    std::copy(pkt, pkt + 204, c);
    check(rs.decode(c, 204) == 0, "RS(204,188): a clean packet");
    bool all8 = true;
    for (int trial = 0; trial < 50; ++trial) {
        std::copy(pkt, pkt + 204, c);
        const int nerr = 1 + trial % 8;
        std::vector<int> at;
        while (static_cast<int>(at.size()) < nerr) {
            const int p = static_cast<int>(rng() % 204);
            if (std::find(at.begin(), at.end(), p) == at.end()) at.push_back(p);
        }
        for (std::size_t k = 0; k < at.size(); ++k) c[at[k]] ^= static_cast<unsigned char>(1 + rng() % 255);
        if (rs.decode(c, 204) != nerr || !std::equal(c, c + 204, pkt)) all8 = false;
    }
    check(all8, "RS(204,188): 1 to 8 byte errors corrected (50 packets)");
    int refused = 0;
    for (int trial = 0; trial < 50; ++trial) {
        std::copy(pkt, pkt + 204, c);
        for (int k = 0; k < 9; ++k) c[(k * 23 + trial) % 204] ^= static_cast<unsigned char>(1 + rng() % 255);
        const int r = rs.decode(c, 204);
        if (r < 0) ++refused;
    }
    char buf[80];
    std::snprintf(buf, sizeof buf, "RS(204,188): 9 errors refused in %d of 50 (nearly all)", refused);
    check(refused >= 45, buf);
}

void testInterleaver() {
    dtv::ConvInterleaver tx(12, 17, false), rx(12, 17, true);
    const int delay = 11 * 12 * 17;  // 2244 bytes
    std::vector<unsigned char> in(5000), out;
    for (std::size_t i = 0; i < in.size(); ++i) in[i] = static_cast<unsigned char>(i * 7 + 3);
    for (std::size_t i = 0; i < in.size(); ++i) out.push_back(rx.push(tx.push(in[i])));
    bool ok = true;
    for (std::size_t i = delay; i < in.size(); ++i) ok = ok && out[i] == in[i - delay];
    check(ok, "byte interleaver I=12 M=17: the pair delays every byte 2244");
    // Every 12th byte (branch 0) leaves the interleaver at once.
    dtv::ConvInterleaver t2(12, 17, false);
    bool b0 = true;
    for (int i = 0; i < 1200; ++i) {
        const unsigned char o = t2.push(static_cast<unsigned char>(i));
        if (i % 12 == 0) b0 = b0 && o == static_cast<unsigned char>(i);
    }
    check(b0, "byte interleaver: branch 0 has no delay (the sync bytes pass straight)");
}

void testPrbsCrc() {
    dtv::EnergyDispersal e;
    // EN 300 744 Fig. 2: the PRBS starts 0000 0011 1111 ... (first byte 0x03).
    const unsigned char b0 = e.next(), b1 = e.next();
    char buf[80];
    std::snprintf(buf, sizeof buf, "energy dispersal: first bytes %02X %02X (expected 03 F6)", b0, b1);
    check(b0 == 0x03 && b1 == 0xF6, buf);
    const unsigned char s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    check(dtv::crc32Mpeg(s, 9) == 0x0376E6E7u, "CRC-32/MPEG-2 of \"123456789\" = 0376E6E7");
}


void testTs() {
    using namespace dtv;
    TsMux mux;
    std::vector<std::uint8_t> ts;
    // Garbage first: the demux must find the packets.
    for (int i = 0; i < 300; ++i) ts.push_back(static_cast<std::uint8_t>(i * 37 + 11));
    std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
    progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
    progs.push_back(std::make_pair(std::uint16_t(0xe760), std::uint16_t(0x1fc8)));
    mux.putSection(0x0000, TsMux::pat(0x0640, progs), ts);
    std::vector<EsInfo> es(2);
    es[0].pid = 0x0081;
    es[0].type = StreamH264;
    es[1].pid = 0x0083;
    es[1].type = StreamAacLatm;
    es[1].language = "por";
    mux.putSection(0x1fc8, TsMux::pmt(0xe760, 0x0081, es), ts);
    std::vector<TsMux::SdtEntry> sv(1);
    sv[0].id = 0xe760;
    sv[0].type = 0xc0;
    sv[0].provider = "Rede Teste";
    sv[0].name = "TV Côrrego €1";
    mux.putSection(0x0011, TsMux::sdt(0x0640, 0x0640, sv), ts);
    mux.putSection(0x0010, TsMux::nit(0x0640, "Rede São Paulo"), ts);
    Event now, next;
    now.valid = next.valid = true;
    now.id = 1;
    now.start = 1796558400;  // 2026-12-06 12:00:00
    now.duration = 3600;
    now.name = "Jornal da Tarde";
    now.text = "Notícias";
    next.id = 2;
    next.start = now.start + 3600;
    next.duration = 1800 + 15 * 60 + 30;
    next.name = "Novela";
    mux.putSection(0x0027, TsMux::eitPf(0xe760, 0x0640, 0x0640, 0, now), ts);
    mux.putSection(0x0027, TsMux::eitPf(0xe760, 0x0640, 0x0640, 1, next), ts);
    mux.putSection(0x0014, TsMux::tot(now.start + 125, -180), ts);
    // A big video PES (unbounded length) and two audio PES.
    std::vector<std::uint8_t> video(70000), audio(333);
    for (std::size_t i = 0; i < video.size(); ++i) video[i] = static_cast<std::uint8_t>(i * 13);
    for (std::size_t i = 0; i < audio.size(); ++i) audio[i] = static_cast<std::uint8_t>(i ^ 0x5a);
    mux.putPes(0x0081, 0xe0, &video[0], video.size(), 900000, 897000, 897000LL * 300, ts);
    mux.putPes(0x0083, 0xc0, &audio[0], audio.size(), 901234, -1, -1, ts);
    mux.putPes(0x0083, 0xc0, &audio[0], 1, 902234, -1, -1, ts);
    mux.putPes(0x0081, 0xe0, &video[0], 10, 903003, -1, -1, ts);  // ends the big one
    TsMux::putNull(ts);
    check((ts.size() - 300) % 188 == 0, "TS: the muxer makes whole packets");

    TsDemux dmx;
    std::vector<Pes> got;
    std::vector<std::vector<std::uint8_t> > gotData;
    dmx.setPesHandler([&](const Pes& p) {
        got.push_back(p);
        gotData.push_back(std::vector<std::uint8_t>(p.data, p.data + p.size));
    });
    dmx.subscribe(0x0081);
    dmx.subscribe(0x0083);
    std::size_t at = 0, piece = 7;
    while (at < ts.size()) {
        const std::size_t m = std::min(piece, ts.size() - at);
        dmx.feed(&ts[at], m);
        at += m;
        piece = piece * 5 % 401 + 1;
    }
    const Service* s = dmx.service(0xe760);
    check(s && s->hasPmt && s->pmtPid == 0x1fc8, "TS: the PAT and the PMT read");
    check(s && s->videoPid() == 0x81 && s->videoType() == StreamH264 && s->audioPid() == 0x83 &&
              s->audioType() == StreamAacLatm && s->pcrPid == 0x81 && s->streams[1].language == "por",
          "TS: the PMT's streams (H.264, AAC LATM, language)");
    check(s && s->name == "TV Côrrego €1" && s->provider == "Rede Teste" && s->type == 0xc0,
          "TS: the SDT's names in ISO 8859-15 (" + (s ? s->name : std::string()) + ")");
    check(dmx.networkName() == "Rede São Paulo" && dmx.transportStreamId() == 0x0640, "TS: the NIT's network name");
    check(s && s->present.valid && s->present.name == "Jornal da Tarde" && s->present.text == "Notícias" &&
              s->present.start == now.start && s->present.duration == 3600,
          "TS: EIT now (one-seg PID 0x0027)");
    check(s && s->following.valid && s->following.name == "Novela" && s->following.duration == 2730,
          "TS: EIT next, its duration in BCD");
    check(dmx.hasClock() && dmx.clock() == now.start + 125 && dmx.clockOffsetMinutes() == -180,
          "TS: the TOT's clock and its offset (-3 h)");
    check(got.size() == 4, "TS: four PES (the unbounded video one ends at the next start)");
    if (got.size() == 4) {
        check(got[0].pid == 0x83 && got[0].pts == 901234 && gotData[0] == audio, "TS: audio PES, its PTS and bytes");
        check(got[2].pid == 0x81 && got[2].pts == 900000 && got[2].dts == 897000 && gotData[2] == video,
              "TS: the 70000-byte video PES (no length), PTS and DTS");
        check(got[1].size == 1 && got[3].size == 10 && got[3].dts == -1, "TS: short PES, a PTS without DTS");
    }
    check(dmx.stats().ccErrors == 0 && dmx.stats().crcErrors == 0 && dmx.stats().resyncs == 1,
          "TS: no continuity or CRC errors, one resync (the garbage)");

    // A corrupted section is refused; a lost packet is counted.
    TsDemux d2;
    std::vector<std::uint8_t> t2;
    TsMux m2;
    std::vector<std::uint8_t> sec = TsMux::sdt(1, 1, sv);
    sec[15] ^= 0x20;
    m2.putSection(0x0011, sec, t2);
    m2.putSection(0x0011, TsMux::sdt(1, 1, sv), t2);  // cc 1: dropped below
    m2.putSection(0x0011, TsMux::nit(1, "x"), t2);
    t2.erase(t2.begin() + 188, t2.begin() + 376);
    d2.feed(&t2[0], t2.size());
    check(d2.stats().crcErrors == 1 && d2.stats().ccErrors == 1 && d2.services().empty(),
          "TS: a bad CRC refused, a lost packet counted");
    // Text with a selector: 0x10 0x00 0x01 (8859-1, where 0xa4 is a currency sign).
    const std::uint8_t t1[] = {0x10, 0x00, 0x01, 'a', 0xa4, 0x8a, 'b'};
    check(siText(t1, sizeof t1) == "a\xc2\xa4\nb", "SI text: 8859-1 selector and the CR/LF code");
}


void testTmcc() {
    using namespace dtv::isdbt;
    Tmcc t;
    t.partialReception = true;
    t.layer[0].used = true;
    t.layer[0].mod = Modulation::Qpsk;
    t.layer[0].rate = dtv::CodeRate::R2_3;
    t.layer[0].interleave = 2;
    t.layer[0].segments = 1;
    t.layer[1].used = true;
    t.layer[1].mod = Modulation::Qam64;
    t.layer[1].rate = dtv::CodeRate::R3_4;
    t.layer[1].interleave = 3;
    t.layer[1].segments = 12;
    unsigned char b[204];
    tmccEncode(t, false, b);
    Tmcc r;
    check(tmccDecode(b, r) && r.partialReception && r.layer[0].used && r.layer[0].mod == Modulation::Qpsk &&
              r.layer[0].rate == dtv::CodeRate::R2_3 && r.layer[0].interleave == 2 && r.layer[1].segments == 12 &&
              r.layer[1].mod == Modulation::Qam64 && !r.layer[2].used,
          "TMCC: encoded and decoded (" + describe(r) + ")");
    unsigned char odd[204];
    tmccEncode(t, true, odd);
    check(tmccDecode(odd, r), "TMCC: the odd frame's inverted sync word");
    b[60] ^= 1;
    check(!tmccDecode(b, r), "TMCC: one information bit wrong, refused by the parity");
    // The sync word and the coded constants: ARIB STD-B31 Table 3-17 / 3-18.
    unsigned sync = 0;
    for (int i = 1; i <= 16; ++i) sync = sync << 1 | odd[i];
    check(sync == 0xCA11, "TMCC: odd-frame sync 1100 1010 0001 0001");
    check(interleaveLength(3, 2) == 2 && interleaveLength(1, 3) == 16 && interleaveLength(2, 1) == 2 && interleaveLength(3, 0) == 0,
          "time interleave lengths per mode");
    check(packetsPerFrame(3, Modulation::Qpsk, dtv::CodeRate::R2_3) == 64 && packetsPerFrame(1, Modulation::Qam64, dtv::CodeRate::R7_8) == 63,
          "packets per frame (mode 3 QPSK 2/3: 64)");
    const SegmentLayout& s3 = segment0(3);
    bool counts = true;
    for (int p = 0; p < 4; ++p) counts = counts && s3.data[p].size() == 384 && s3.sp[p].size() == 36;
    check(counts && s3.tmcc.size() == 4 && s3.ac.size() == 8, "segment 0, mode 3: 384 data, 36 pilots, 4 TMCC, 8 AC");
}

struct ChainResult {
    int good = 0, bad = 0, wrong = 0, firstSeq = -1, lastSeq = -1;
    bool inOrder = true;
    dtv::isdbt::RxStatus st;
};

struct Impair {
    double snrDb = 99, cfoHz = 0, ppm = 0;
    int echoDelay = 0;
    float echoGain = 0;
};

// Numbered packets (PID 0x100, the number in bytes 4-7, the rest a pattern
// of it) through the modulator, the impairments and the receiver.
ChainResult runChain(const dtv::isdbt::TxConfig& cfg, const Impair& im, int symbols, unsigned seed) {
    using namespace dtv::isdbt;
    IsdbtTx tx(cfg);
    const int npk = symbols * tx.packetsPerFrame() / 204 + 50;
    std::vector<unsigned char> ts(static_cast<std::size_t>(npk) * 188);
    for (int i = 0; i < npk; ++i) {
        unsigned char* p = &ts[static_cast<std::size_t>(i) * 188];
        p[0] = 0x47;
        p[1] = 0x01;
        p[2] = 0x00;
        p[3] = static_cast<unsigned char>(0x10 | (i & 15));
        p[4] = static_cast<unsigned char>(i >> 24);
        p[5] = static_cast<unsigned char>(i >> 16);
        p[6] = static_cast<unsigned char>(i >> 8);
        p[7] = static_cast<unsigned char>(i);
        for (int k = 8; k < 188; ++k) p[k] = static_cast<unsigned char>(i * 31 + k * 7);
    }
    tx.putPackets(&ts[0], static_cast<std::size_t>(npk));
    std::vector<cf> iq;
    tx.modulate(symbols, iq);

    std::mt19937 rng(seed);
    // Echo, then sample clock, then frequency offset, then noise.
    if (im.echoDelay > 0) {
        std::vector<cf> y(iq);
        for (std::size_t n = static_cast<std::size_t>(im.echoDelay); n < iq.size(); ++n)
            y[n] += iq[n - static_cast<std::size_t>(im.echoDelay)] * cf(im.echoGain * 0.6f, im.echoGain * 0.8f);
        iq.swap(y);
    }
    if (im.ppm != 0) {
        // The receiver's clock runs (1 + ppm) fast: windowed-sinc resampling.
        const double step = 1.0 / (1.0 + im.ppm * 1e-6);
        std::vector<cf> y;
        for (double t = 16; t < iq.size() - 17.0; t += step) {
            const long i0 = static_cast<long>(std::floor(t));
            const double fr = t - i0;
            cf acc;
            for (int k = -15; k <= 16; ++k) {
                const double x = k - fr;
                const double sinc = std::fabs(x) < 1e-9 ? 1.0 : std::sin(M_PI * x) / (M_PI * x);
                const double win = 0.5 + 0.5 * std::cos(M_PI * x / 16.5);
                acc += iq[static_cast<std::size_t>(i0 + k)] * static_cast<float>(sinc * win);
            }
            y.push_back(acc);
        }
        iq.swap(y);
    }
    double power = 0;
    for (std::size_t n = 0; n < iq.size(); ++n) power += std::norm(iq[n]);
    power /= iq.size();
    const double sigma = std::sqrt(power / std::pow(10.0, im.snrDb / 10.0) / 2.0);
    std::normal_distribution<double> g(0.0, sigma);
    double ph = 0.3;
    const double w = 2 * M_PI * im.cfoHz / kOneSegRate;
    for (std::size_t n = 0; n < iq.size(); ++n) {
        cf v = iq[n] * cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        ph += w;
        if (im.snrDb < 90) v += cf(static_cast<float>(g(rng)), static_cast<float>(g(rng)));
        iq[n] = v;
    }

    ChainResult r;
    IsdbtRx rx;
    rx.setPacketHandler([&](const unsigned char* p) {
        if (p[1] & 0x80) {
            ++r.bad;
            return;
        }
        if (p[0] != 0x47 || (p[1] & 0x1f) != 0x01 || p[2] != 0x00) {
            if (!(p[1] == 0x1f && p[2] == 0xff)) ++r.wrong;  // nulls are fine
            return;
        }
        const int seq = p[4] << 24 | p[5] << 16 | p[6] << 8 | p[7];
        if (seq < 0 || seq >= npk || !std::equal(p, p + 188, &ts[static_cast<std::size_t>(seq) * 188])) {
            ++r.wrong;
            return;
        }
        if (r.lastSeq >= 0 && seq != r.lastSeq + 1) r.inOrder = false;
        if (r.firstSeq < 0) r.firstSeq = seq;
        r.lastSeq = seq;
        ++r.good;
    });
    for (std::size_t at = 0; at < iq.size(); at += 8192) rx.process(&iq[at], std::min<std::size_t>(8192, iq.size() - at));
    r.st = rx.status();
    return r;
}

void chainCase(const std::string& name, const dtv::isdbt::TxConfig& cfg, const Impair& im, int symbols, int minGood,
               int maxBad = 0) {
    using namespace dtv::isdbt;
    const ChainResult r = runChain(cfg, im, symbols, 7);
    char buf[400];
    std::snprintf(buf, sizeof buf,
                  "%s: %d packets back in order (bad %d, wrong %d); found mode %d 1/%d, %.0f Hz, TMCC %s, MER %.1f dB, "
                  "BER before Viterbi %.4f, RS fixed %llu bytes, %d window moves",
                  name.c_str(), r.good, r.bad, r.wrong, r.st.mode, r.st.guard, r.st.frequencyHz,
                  r.st.tmccLocked ? describe(r.st.tmcc, r.st.mode).c_str() : "none", r.st.merDb, r.st.berBeforeViterbi,
                  r.st.rsBytesCorrected, r.st.timingShifts);
    check(r.good >= minGood && r.bad <= maxBad && r.wrong == 0 && r.inOrder && r.st.mode == cfg.mode && r.st.guard == cfg.guard,
          buf);
}

void testChain() {
    using namespace dtv::isdbt;
    TxConfig c;
    Impair clean;
    chainCase("one-seg mode 3 1/8 QPSK 2/3, clean", c, clean, 1400, 100);

    TxConfig a = c;
    a.neighbours = true;
    Impair ia;
    ia.snrDb = 8;
    ia.cfoHz = 20000 + 0.37 * carrierSpacing(3);
    chainCase("mode 3 QPSK 2/3, SNR 8 dB, +20.4 kHz, segments either side", a, ia, 1600, 120);

    Impair ib;
    ib.snrDb = 15;
    ib.cfoHz = -23456;
    ib.ppm = 20;
    ib.echoDelay = 30;
    ib.echoGain = 0.5f;
    chainCase("mode 3 QPSK 2/3, -23.5 kHz, clock +20 ppm, echo -6 dB at 30 us", a, ib, 1600, 120);

    TxConfig m1;
    m1.mode = 1;
    m1.guard = 4;
    m1.mod = Modulation::Qam16;
    m1.rate = dtv::CodeRate::R1_2;
    m1.interleave = 1;
    Impair i1;
    i1.snrDb = 16;
    i1.cfoHz = 3100;
    chainCase("mode 1 1/4 16QAM 1/2 I=4, SNR 16 dB", m1, i1, 2600, 100);

    TxConfig m2;
    m2.mode = 2;
    m2.guard = 16;
    m2.mod = Modulation::Qam64;
    m2.rate = dtv::CodeRate::R3_4;
    m2.interleave = 2;
    m2.neighbours = true;
    Impair i2;
    i2.snrDb = 24;
    i2.cfoHz = -7000;
    i2.ppm = -15;
    chainCase("mode 2 1/16 64QAM 3/4 I=4, SNR 24 dB, -15 ppm", m2, i2, 2200, 200);

    TxConfig m3;
    m3.mode = 3;
    m3.guard = 32;
    m3.rate = dtv::CodeRate::R7_8;
    m3.interleave = 3;
    Impair i3;
    i3.snrDb = 13;
    chainCase("mode 3 1/32 QPSK 7/8 I=4, SNR 13 dB", m3, i3, 1700, 100);

    TxConfig m4;
    m4.mode = 3;
    m4.guard = 4;
    m4.rate = dtv::CodeRate::R1_2;
    m4.interleave = 0;
    Impair i4;
    i4.snrDb = 5;
    i4.echoDelay = 120;
    i4.echoGain = 0.3f;
    chainCase("mode 3 1/4 QPSK 1/2 no interleave, SNR 5 dB, echo at 118 us", m4, i4, 1300, 80);

    // Noise only: nothing comes out, nothing crashes.
    std::vector<cf> noise(600000);
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0.0f, 1.0f);
    for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = cf(g(rng), g(rng));
    IsdbtRx rx;
    int pk = 0;
    rx.setPacketHandler([&](const unsigned char*) { ++pk; });
    rx.process(&noise[0], noise.size());
    check(pk == 0 && rx.status().stage == RxStatus::Searching, "ISDB-T: noise alone gives no packets");
}


// ---------------------------------------------------------------------------
// MD5 (RFC 1321), for comparing decoded pictures with ffmpeg's framemd5.
std::string md5(const std::vector<std::uint8_t>& data) {
    static const std::uint32_t K[64] = {
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
        0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
        0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
        0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
        0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
        0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
        0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391};
    static const int R[16] = {7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21};
    std::vector<std::uint8_t> m(data);
    const std::uint64_t bits = static_cast<std::uint64_t>(data.size()) * 8;
    m.push_back(0x80);
    while (m.size() % 64 != 56) m.push_back(0);
    for (int i = 0; i < 8; ++i) m.push_back(static_cast<std::uint8_t>(bits >> (8 * i)));
    std::uint32_t h[4] = {0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476};
    for (std::size_t off = 0; off < m.size(); off += 64) {
        std::uint32_t w[16];
        for (int i = 0; i < 16; ++i)
            w[i] = static_cast<std::uint32_t>(m[off + 4 * i]) | static_cast<std::uint32_t>(m[off + 4 * i + 1]) << 8 |
                   static_cast<std::uint32_t>(m[off + 4 * i + 2]) << 16 | static_cast<std::uint32_t>(m[off + 4 * i + 3]) << 24;
        std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
        for (int i = 0; i < 64; ++i) {
            std::uint32_t f;
            int g;
            if (i < 16) f = (b & c) | (~b & d), g = i;
            else if (i < 32) f = (d & b) | (~d & c), g = (5 * i + 1) % 16;
            else if (i < 48) f = b ^ c ^ d, g = (3 * i + 5) % 16;
            else f = c ^ (b | ~d), g = (7 * i) % 16;
            const std::uint32_t t = d;
            d = c;
            c = b;
            const std::uint32_t x = a + f + K[i] + w[g];
            const int r = R[(i / 16) * 4 + i % 4];
            b = b + ((x << r) | (x >> (32 - r)));
            a = t;
        }
        h[0] += a, h[1] += b, h[2] += c, h[3] += d;
    }
    char out[33];
    for (int i = 0; i < 16; ++i) std::snprintf(out + 2 * i, 3, "%02x", (h[i / 4] >> (8 * (i % 4))) & 0xff);
    return std::string(out, 32);
}

bool readFile(const std::string& path, std::vector<std::uint8_t>& out) {
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

std::string pictureMd5(const dtv::h264::Picture& p) {
    std::vector<std::uint8_t> all(p.y);
    all.insert(all.end(), p.u.begin(), p.u.end());
    all.insert(all.end(), p.v.begin(), p.v.end());
    return md5(all);
}

// Decodes a clip fed in uneven pieces; its pictures' MD5s.
std::vector<std::string> decodeClip(const std::vector<std::uint8_t>& es, dtv::h264::Decoder& dec, unsigned seed, int* w = 0, int* h = 0) {
    std::vector<std::string> sums;
    std::mt19937 rng(seed);
    dtv::h264::Picture pic;
    for (std::size_t at = 0; at < es.size();) {
        const std::size_t n = std::min<std::size_t>(es.size() - at, 1 + rng() % 3000);
        dec.decode(&es[at], n);
        at += n;
        while (dec.takePicture(pic)) {
            sums.push_back(pictureMd5(pic));
            if (w) *w = pic.width, *h = pic.height;
        }
    }
    dec.flush();
    while (dec.takePicture(pic)) sums.push_back(pictureMd5(pic));
    return sums;
}

void testH264() {
    check(md5(std::vector<std::uint8_t>()) == "d41d8cd98f00b204e9800998ecf8427e" &&
              md5(std::vector<std::uint8_t>((const std::uint8_t*)"abc", (const std::uint8_t*)"abc" + 3)) == "900150983cd24fb0d6963f7d28e17f72",
          "MD5 of \"\" and \"abc\"");
    const char* clips[] = {"h264_a", "h264_b", "h264_c"};
    for (int c = 0; c < 3; ++c) {
        const std::string base = std::string("tests/data/dtv/") + clips[c];
        std::vector<std::uint8_t> es, sumsFile;
        if (!readFile(base + ".264", es) || !readFile(base + ".md5", sumsFile)) {
            check(false, base + " found (run from the repository root)");
            continue;
        }
        std::vector<std::string> want;
        std::string line;
        for (std::size_t i = 0; i < sumsFile.size(); ++i) {
            if (sumsFile[i] == '\n') {
                if (!line.empty()) want.push_back(line);
                line.clear();
            } else if (sumsFile[i] != '\r') {
                line += static_cast<char>(sumsFile[i]);
            }
        }
        if (!line.empty()) want.push_back(line);
        dtv::h264::Decoder dec;
        int w = 0, h = 0;
        const std::vector<std::string> got = decodeClip(es, dec, 7u + static_cast<unsigned>(c), &w, &h);
        int same = 0, firstBad = -1;
        for (std::size_t i = 0; i < want.size() && i < got.size(); ++i) {
            if (got[i] == want[i]) ++same;
            else if (firstBad < 0) firstBad = static_cast<int>(i);
        }
        char what[200];
        std::snprintf(what, sizeof what, "H.264 %s: %d of %d pictures bit-exact (%dx%d, %llu slices, first wrong %d%s%s)", clips[c], same,
                      static_cast<int>(want.size()), w, h, static_cast<unsigned long long>(dec.stats().slices), firstBad,
                      *dec.lastRefusal() ? ", refused: " : "", dec.lastRefusal());
        check(got.size() == want.size() && same == static_cast<int>(want.size()) && dec.stats().concealedMbs == 0, what);
    }

    // Damage: flipped bits and cut NAL units; must not crash, pictures still come.
    std::vector<std::uint8_t> es;
    if (readFile("tests/data/dtv/h264_a.264", es)) {
        std::mt19937 rng(11);
        int pictures = 0, rounds = 0;
        for (int r = 0; r < 40; ++r, ++rounds) {
            std::vector<std::uint8_t> bad(es);
            for (int k = 0; k < 1 + r * 3; ++k) {
                const std::size_t at = 40 + rng() % (bad.size() - 40);
                bad[at] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            }
            if (r % 3 == 0) {  // cut a piece out
                const std::size_t at = 40 + rng() % (bad.size() - 2000);
                bad.erase(bad.begin() + static_cast<std::ptrdiff_t>(at), bad.begin() + static_cast<std::ptrdiff_t>(at + 1 + rng() % 1500));
            }
            dtv::h264::Decoder dec;
            pictures += static_cast<int>(decodeClip(bad, dec, static_cast<unsigned>(r)).size());
        }
        // Pure noise too.
        std::vector<std::uint8_t> noise(200000);
        for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<std::uint8_t>(rng());
        dtv::h264::Decoder dec;
        dec.decode(&es[0], 2000);  // parameter sets first, then garbage
        decodeClip(noise, dec, 3);
        check(pictures > 40 * 20, "H.264: 40 damaged copies of a clip decode without a crash (" + std::to_string(pictures) + " pictures)");
    }
}

// ---------------------------------------------------------------------------
// LATM / LOAS and AAC.
struct AudioResult {
    std::size_t frames = 0;
    double rms = 0;
    int fails = 0;
    std::string config;
    bool sbr = false, ps = false;
    unsigned rate = 0;
};

AudioResult decodeLoas(const std::vector<std::uint8_t>& loas, unsigned seed, std::vector<std::vector<std::uint8_t> >* units = 0,
                       std::vector<std::uint8_t>* asc = 0) {
    AudioResult r;
    dtv::LatmParser p;
    codec::AacDecoder aac;
    unsigned gen = 0;
    double e = 0;
    std::vector<std::uint8_t> au;
    std::vector<float> pcm;
    std::mt19937 rng(seed);
    std::vector<std::uint8_t> junk(777);
    for (std::size_t i = 0; i < junk.size(); ++i) junk[i] = static_cast<std::uint8_t>(rng());
    p.feed(&junk[0], junk.size());
    for (std::size_t at = 0; at < loas.size();) {
        const std::size_t n = std::min<std::size_t>(loas.size() - at, 1 + rng() % 500);
        p.feed(&loas[at], n);
        at += n;
        while (p.takeUnit(au)) {
            if (p.configGeneration() != gen) {
                gen = p.configGeneration();
                aac.init(p.config());
                r.config = p.audioConfig().describe();
                if (asc) *asc = p.config();
            }
            if (units) units->push_back(au);
            if (!aac.decode(au, pcm)) {
                ++r.fails;
                continue;
            }
            const std::size_t ch = std::max(1u, aac.channels());
            r.frames += pcm.size() / ch;
            for (std::size_t i = 0; i < pcm.size(); ++i) e += pcm[i] * pcm[i];
        }
    }
    r.rms = r.frames ? std::sqrt(e / (2.0 * r.frames)) : 0;
    r.sbr = aac.sbr();
    r.ps = aac.ps();
    r.rate = aac.sampleRate();
    return r;
}

void testLatm() {
    std::vector<std::uint8_t> lc, he;
    if (!readFile("tests/data/dtv/aac_lc.latm", lc) || !readFile("tests/data/dtv/aac_hev2.latm", he)) {
        check(false, "tests/data/dtv/aac_*.latm found (run from the repository root)");
        return;
    }
    // ffmpeg decodes 97280 / 102400 frames at RMS 0.0611 / 0.0607 (its
    // decoder adds one more frame at the start).
    std::vector<std::vector<std::uint8_t> > units;
    std::vector<std::uint8_t> asc;
    const AudioResult a = decodeLoas(lc, 1, &units, &asc);
    char b[240];
    std::snprintf(b, sizeof b, "LATM AAC-LC: %s, %zu frames at %u Hz, RMS %.4f, %d failures", a.config.c_str(), a.frames, a.rate, a.rms,
                  a.fails);
    check(a.config == "AAC-LC 48 kHz stereo" && a.frames == 96256 && a.fails == 0 && std::fabs(a.rms - 0.0611) < 0.002, b);
    const AudioResult h = decodeLoas(he, 2);
    std::snprintf(b, sizeof b, "LATM HE-AAC v2 (implicit SBR + PS): %zu frames at %u Hz, SBR %d PS %d, RMS %.4f, %d failures", h.frames,
                  h.rate, h.sbr, h.ps, h.rms, h.fails);
    check(h.frames == 100352 && h.rate == 48000 && h.sbr && h.ps && h.fails == 0 && std::fabs(h.rms - 0.0607) < 0.002, b);

    // The same access units as ADTS frames.
    if (asc.size() >= 2 && !units.empty()) {
        const int sfi = (asc[0] & 7) << 1 | asc[1] >> 7, ch = (asc[1] >> 3) & 15;
        std::vector<std::uint8_t> adts;
        for (std::size_t i = 0; i < units.size(); ++i) {
            const std::size_t len = units[i].size() + 7;
            const std::uint8_t hdr[7] = {0xff, 0xf1, static_cast<std::uint8_t>(1 << 6 | sfi << 2 | ch >> 2),
                                         static_cast<std::uint8_t>((ch & 3) << 6 | len >> 11), static_cast<std::uint8_t>(len >> 3),
                                         static_cast<std::uint8_t>((len & 7) << 5 | 0x1f), 0xfc};
            adts.insert(adts.end(), hdr, hdr + 7);
            adts.insert(adts.end(), units[i].begin(), units[i].end());
        }
        dtv::AdtsSplitter sp;
        codec::AacDecoder aac;
        std::vector<std::uint8_t> fr;
        std::vector<float> pcm;
        std::size_t frames = 0, count = 0;
        for (std::size_t at = 0; at < adts.size(); at += 99) {
            sp.feed(&adts[at], std::min<std::size_t>(99, adts.size() - at));
            while (sp.takeFrame(fr)) {
                ++count;
                if (!aac.ready()) aac.initAdts(&fr[0], fr.size());
                if (aac.decode(fr, pcm)) frames += pcm.size() / 2;
            }
        }
        check(count == units.size() && frames == a.frames, "ADTS: the same " + std::to_string(units.size()) + " units split and decoded");
    }

    // Damage: flipped bits and noise; no crash, and it finds its way back.
    std::mt19937 rng(5);
    std::size_t total = 0;
    for (int r = 0; r < 30; ++r) {
        std::vector<std::uint8_t> bad(he);
        for (int k = 0; k < 1 + r * 4; ++k) bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
        total += decodeLoas(bad, static_cast<unsigned>(r)).frames;
    }
    check(total > 30 * 50000, "LATM: 30 damaged copies decode without a crash (" + std::to_string(total) + " frames of sound)");
}

// ---------------------------------------------------------------------------
// ISDB-T TV end to end.

// An Annex B stream cut into access units (the parameter sets go with the
// picture after them).
std::vector<std::vector<std::uint8_t> > accessUnits(const std::vector<std::uint8_t>& es) {
    std::vector<std::size_t> starts;  // of each NAL (its start code)
    for (std::size_t i = 0; i + 3 < es.size(); ++i)
        if (es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1) {
            starts.push_back(i > 0 && es[i - 1] == 0 ? i - 1 : i);
            i += 2;
        }
    std::vector<std::size_t> cuts;
    bool prevSlice = false;
    std::size_t pending = std::string::npos;
    for (std::size_t k = 0; k < starts.size(); ++k) {
        std::size_t h = starts[k];
        while (es[h] == 0) ++h;
        ++h;  // the 1
        const int type = es[h] & 31;
        const bool slice = type == 1 || type == 5;
        if (!slice) {
            if (prevSlice || pending == std::string::npos) pending = starts[k];
            prevSlice = false;
            continue;
        }
        if (es[h + 1] & 0x80) {  // first_mb_in_slice == 0: a new picture
            cuts.push_back(pending != std::string::npos ? pending : starts[k]);
        }
        pending = std::string::npos;
        prevSlice = true;
    }
    std::vector<std::vector<std::uint8_t> > aus;
    for (std::size_t k = 0; k < cuts.size(); ++k) {
        const std::size_t end = k + 1 < cuts.size() ? cuts[k + 1] : es.size();
        aus.push_back(std::vector<std::uint8_t>(es.begin() + static_cast<std::ptrdiff_t>(cuts[k]), es.begin() + static_cast<std::ptrdiff_t>(end)));
    }
    return aus;
}

std::vector<std::vector<std::uint8_t> > loasFrames(const std::vector<std::uint8_t>& d) {
    std::vector<std::vector<std::uint8_t> > out;
    for (std::size_t i = 0; i + 3 <= d.size();) {
        const std::size_t len = 3 + static_cast<std::size_t>((d[i + 1] & 0x1f) << 8 | d[i + 2]);
        if (i + len > d.size()) break;
        out.push_back(std::vector<std::uint8_t>(d.begin() + static_cast<std::ptrdiff_t>(i), d.begin() + static_cast<std::ptrdiff_t>(i + len)));
        i += len;
    }
    return out;
}

void testTv() {
    using namespace dtv;
    using namespace dtv::isdbt;
    std::vector<std::uint8_t> es, loas;
    if (!readFile("tests/data/dtv/h264_a.264", es) || !readFile("tests/data/dtv/aac_hev2.latm", loas)) {
        check(false, "tests/data/dtv found (run from the repository root)");
        return;
    }
    const std::vector<std::vector<std::uint8_t> > aus = accessUnits(es), afr = loasFrames(loas);
    // The pictures' RGB MD5s, from the clip decoded directly.
    std::vector<std::string> want;
    {
        h264::Decoder dec;
        dec.decode(&es[0], es.size());
        dec.flush();
        h264::Picture p;
        std::vector<std::uint8_t> rgb;
        while (dec.takePicture(p)) {
            h264::toRgb(p, rgb);
            want.push_back(md5(rgb));
        }
    }
    check(aus.size() == 30 && want.size() == 30 && afr.size() == 50, "TV: the clip cut into " + std::to_string(aus.size()) +
                                                                          " access units, the sound into " + std::to_string(afr.size()) + " LOAS frames");

    // What is sent when (seconds of signal): the SI every 0.1 s; the
    // programme from 1.2 s, each PES 0.1 s ahead of its time.
    struct Item {
        double at;
        int kind;  // 0 SI, 1 video, 2 audio, 3 the end
        std::size_t index;
    };
    std::vector<Item> plan;
    const double t0 = 1.2, end = t0 + 2.2;
    for (double t = 0; t < end; t += 0.1) plan.push_back(Item{t, 0, 0});
    for (std::size_t i = 0; i < aus.size(); ++i) plan.push_back(Item{t0 + i / 30.0, 1, i});
    for (std::size_t i = 0; i < afr.size(); ++i) plan.push_back(Item{t0 + i * 2048 / 48000.0, 2, i});
    plan.push_back(Item{t0 + 1.1, 3, 0});
    std::stable_sort(plan.begin(), plan.end(), [](const Item& a, const Item& b) { return a.at < b.at; });
    const long long P0 = 1000000;  // the programme's first PTS
    const std::uint16_t sid = 0xe760, tsid = 0x0640, vpid = 0x0081, apid = 0x0083, pmtPid = 0x1fc8;
    Event now, next;
    now.valid = next.valid = true;
    now.id = 7;
    now.start = 1796558400;
    now.duration = 3600;
    now.name = "Jornal da Tarde";
    next.id = 8;
    next.start = now.start + 3600;
    next.duration = 1800;
    next.name = "Novela das Seis";

    TxConfig cfg;
    cfg.mod = Modulation::Qam16;
    cfg.rate = dtv::CodeRate::R3_4;
    IsdbtTx tx(cfg);
    TsMux mux;
    const double symSeconds = tx.symbolSamples() / kOneSegRate;
    std::vector<cf> base;
    std::size_t next_ = 0;
    for (long long sym = 0; sym * symSeconds < end + 0.6; sym += 4) {
        const double t = sym * symSeconds;
        std::vector<std::uint8_t> ts;
        for (; next_ < plan.size() && plan[next_].at <= t; ++next_) {
            const Item& it = plan[next_];
            if (it.kind == 0) {
                std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
                progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
                progs.push_back(std::make_pair(sid, pmtPid));
                mux.putSection(0x0000, TsMux::pat(tsid, progs), ts);
                std::vector<EsInfo> streams(2);
                streams[0].pid = vpid;
                streams[0].type = StreamH264;
                streams[1].pid = apid;
                streams[1].type = StreamAacLatm;
                streams[1].language = "por";
                mux.putSection(pmtPid, TsMux::pmt(sid, vpid, streams), ts);
                std::vector<TsMux::SdtEntry> sv(1);
                sv[0].id = sid;
                sv[0].type = 0xc0;
                sv[0].provider = "Rede Teste";
                sv[0].name = "TV Teste";
                mux.putSection(0x0011, TsMux::sdt(tsid, tsid, sv), ts);
                mux.putSection(0x0010, TsMux::nit(tsid, "Rede Teste Brasil"), ts);
                mux.putSection(0x0027, TsMux::eitPf(sid, tsid, tsid, 0, now), ts);
                mux.putSection(0x0027, TsMux::eitPf(sid, tsid, tsid, 1, next), ts);
                mux.putSection(0x0014, TsMux::tot(now.start + 125 + static_cast<long long>(t), -180), ts);
            } else if (it.kind == 1) {
                const long long pts = P0 + 3000LL * static_cast<long long>(it.index);
                mux.putPes(vpid, 0xe0, &aus[it.index][0], aus[it.index].size(), pts, pts, (pts - 9000) * 300, ts);
            } else if (it.kind == 2) {
                const long long pts = P0 + 3840LL * static_cast<long long>(it.index);
                mux.putPes(apid, 0xc0, &afr[it.index][0], afr[it.index].size(), pts, -1, -1, ts);
            } else {  // an access unit delimiter: ends the last picture and its PES
                const std::uint8_t aud[6] = {0, 0, 0, 1, 0x09, 0xf0};
                mux.putPes(vpid, 0xe0, aud, 6, P0 + 3000LL * 30, -1, -1, ts);
                mux.putPes(vpid, 0xe0, aud, 6, P0 + 3000LL * 31, -1, -1, ts);
            }
        }
        if (!ts.empty()) tx.putPackets(&ts[0], ts.size() / 188);
        tx.modulate(4, base);
    }
    check(tx.queued() == 0, "TV: the multiplex fits the channel (16QAM 3/4, " + std::to_string(tx.queued()) + " packets left)");

    // To 2.031746 MS/s, the channel rate/4 above the centre (as the app
    // tunes), 3 kHz of frequency error, noise 20 dB below the segment (its
    // 429 kHz of the 2.03 MHz).
    const double rate = 2 * kOneSegRate, dial = 473e6 + 1e6 / 7 + 3000, center = dial - rate / 4;
    const std::vector<float> h = dsp::detail::designLowPass(rate, 230e3, 480e3, 70, 255, 2.0);
    std::vector<cf> iq(2 * base.size());
    const int L = static_cast<int>(h.size());
    for (std::size_t m = 0; m < iq.size(); ++m) {
        cf acc(0, 0);
        for (int k = static_cast<int>(m & 1); k < L; k += 2) {
            const long long src = (static_cast<long long>(m) - k) / 2;
            if (src < 0) break;
            acc += h[static_cast<std::size_t>(k)] * base[static_cast<std::size_t>(src)];
        }
        iq[m] = acc;
    }
    std::mt19937 rng(17);
    std::normal_distribution<float> g(0.0f, static_cast<float>(std::sqrt(0.5 * std::pow(10.0, -2.0) * rate / 429e3)));
    const double w = 2 * 3.14159265358979323846 * (rate / 4 + 3000) / rate;
    for (std::size_t m = 0; m < iq.size(); ++m) {
        const double ph = std::fmod(w * static_cast<double>(m), 2 * 3.14159265358979323846);
        iq[m] = iq[m] * cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) + cf(g(rng), g(rng));
    }

    std::unique_ptr<dec::Decoder> d = dec::makeDecoder(dec::Kind::Isdbt);
    check(d && d->kind() == dec::Kind::Isdbt && d->wantsIq() && d->hasVideo() && d->hasAudio(), "TV: makeDecoder(Kind::Isdbt)");
    if (!d) return;
    std::string text;
    std::vector<float> sound;
    long long lastPts = -1;
    int shown = 0, exact = 0, ordered = 1;
    dec::Decoder::VideoFrame f;
    for (std::size_t at = 0; at < iq.size(); at += 20000) {
        d->processIq(&iq[at], std::min<std::size_t>(20000, iq.size() - at), rate, center, dial);
        d->takeAudio(sound);
        if (d->takeVideoFrame(f, 0.0)) {
            ++shown;
            const long long idx = (f.pts - P0) / 3000;
            if (idx >= 0 && idx < static_cast<long long>(want.size()) && md5(f.rgb) == want[static_cast<std::size_t>(idx)] && f.width == 320 &&
                f.height == 240)
                ++exact;
            if (f.pts <= lastPts) ordered = 0;
            lastPts = f.pts;
        }
        d->takeText(text);
    }
    dec::IsdbtDecoder* tv = dynamic_cast<dec::IsdbtDecoder*>(d.get());
    const dec::TvInfo info = tv->tv();
    const dec::Status st = d->status();
    char b[600];
    std::snprintf(b, sizeof b, "TV: locked, %s, MER %.1f dB, %llu packets (%llu bad); %s", st.info.c_str(), info.rx.merDb, info.rx.packetsOk,
                  info.rx.packetsBad, describe(info.rx.tmcc, info.rx.mode).c_str());
    check(st.locked && info.rx.mode == 3 && info.rx.guard == 8 && info.rx.tmcc.layer[0].mod == Modulation::Qam16 && info.rx.packetsBad == 0, b);
    const std::vector<dec::Service> sv = d->services();
    check(sv.size() == 1 && sv[0].id == sid && sv[0].label == "TV Teste" && sv[0].selected && info.serviceName == "TV Teste" &&
              info.provider == "Rede Teste" && info.network == "Rede Teste Brasil",
          "TV: service \"" + info.serviceName + "\" (" + info.provider + ") on network \"" + info.network + "\", chosen by itself");
    check(info.present.name == "Jornal da Tarde" && info.following.name == "Novela das Seis" && text.find("Now: Jornal da Tarde (12:00-13:00); next: Novela das Seis at 13:00") != std::string::npos,
          "TV: now / next from the EIT, and announced");
    check(info.clockValid && info.stationTime >= now.start + 125 + 3 * 3600 && info.stationTime <= now.start + 130 + 3 * 3600 && st.timeValid,
          "TV: the station's clock (TOT, local time 3 h behind UTC)");
    std::snprintf(b, sizeof b, "TV: %d pictures shown, %d bit-exact, in order %d (%s, %llu decoded, %llu macroblocks concealed)", shown, exact,
                  ordered, info.videoFormat.c_str(), info.pictures, info.concealedMbs);
    check(shown >= 20 && exact == shown && ordered && info.videoFormat == "H.264 320x240" && info.concealedMbs == 0, b);
    double e = 0;
    for (std::size_t i = 0; i < sound.size(); ++i) e += sound[i] * sound[i];
    const double secs = sound.size() / 2.0 / d->audioRate(), rms = sound.empty() ? 0 : std::sqrt(e / sound.size());
    std::snprintf(b, sizeof b, "TV: %.2f s of sound (%s), RMS %.4f, %llu units, %llu errors", secs, info.audioFormat.c_str(), rms, info.audioUnits,
                  info.audioErrors);
    check(secs > 2.0 && secs < 2.2 && std::fabs(rms - 0.0607) < 0.003 && info.audioFormat == "HE-AAC v2 48 kHz" && info.audioErrors == 0, b);
    check(text.find("Showing TV Teste") != std::string::npos && text.find("ISDB-T found: mode 3") != std::string::npos,
          "TV: the log says what it found and shows");
    check(!d->selectService(0x1234) && d->selectService(sid), "TV: selectService refuses an unknown service");

    // Nobody takes the sound: pictures are paced by the IQ (real time), at
    // most one per 20000 samples here (10 ms), so most still show, in order.
    {
        std::unique_ptr<dec::Decoder> q = dec::makeDecoder(dec::Kind::Isdbt);
        int n = 0, good = 0;
        long long last = -1;
        bool inOrder = true;
        for (std::size_t at = 0; at < iq.size(); at += 20000) {
            q->processIq(&iq[at], std::min<std::size_t>(20000, iq.size() - at), rate, center, dial);
            if (q->takeVideoFrame(f, 0.0)) {
                ++n;
                const long long idx = (f.pts - P0) / 3000;
                if (idx >= 0 && idx < 30 && md5(f.rgb) == want[static_cast<std::size_t>(idx)]) ++good;
                if (f.pts <= last) inOrder = false;
                last = f.pts;
            }
        }
        check(n >= 20 && good == n && inOrder, "TV without sound taken: " + std::to_string(n) + " pictures paced by the IQ clock, bit-exact, in order");
    }

    // Too low a rate is refused with a reason.
    std::vector<cf> slow(10000);
    d->processIq(&slow[0], slow.size(), 500e3, center, dial);
    check(d->status().info.find("1.02 MS/s") != std::string::npos, "TV: 500 kS/s refused: \"" + d->status().info + "\"");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) {  // one part
        if (std::strcmp(argv[1], "h264") == 0) testH264();
        if (std::strcmp(argv[1], "latm") == 0) testLatm();
        if (std::strcmp(argv[1], "tv") == 0) testTv();
        std::printf("\n%d checks, %d failed\n", checks, failures);
        return failures ? 1 : 0;
    }
    testViterbi();
    testReedSolomon();
    testInterleaver();
    testPrbsCrc();
    testTs();
    testTmcc();
    testChain();
    testH264();
    testLatm();
    testTv();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
