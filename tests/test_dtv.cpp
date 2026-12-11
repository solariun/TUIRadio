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
//      Main and High (D57): thirteen clips (x264, and Apple's VideoToolbox
//      as a second encoder) bit-exact the same way, with no refused or
//      damaged slice: CABAC P and B, B pyramids, spatial and temporal
//      direct, implicit and explicit weights, the 8x8 transform and Intra
//      8x8 (CABAC and CAVLC), default and custom scaling matrices, four
//      slices, odd sizes with cropping, a DATV-style High profile without B
//      pictures; an interlaced clip refused with "interlaced"; damaged
//      copies of the CABAC clips (flipped bits, cut and repeated pieces,
//      random bytes) decode without a crash in bounded time.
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
//    - DVB-T2: BCH + LDPC at every rate of both sizes through noise, BCH's
//      limit, LDPC giving up early on noise; the frequency, cell and bit interleavers are permutations;
//      L1-pre through its coding and back; the BBHEADER's CRC-8; SI text
//      in ISO 6937 (Annex A), logical channel numbers, the scrambled
//      service (SDT, PMT CA, packets), HEVC / AC-3 / subtitles named; the
//      chain Dvbt2Tx -> impairments -> Dvbt2Rx (2K to 32K, QPSK to
//      256QAM rotated, 16K and 64K FEC, normal and high-efficiency mode,
//      offsets of many carriers, a clock error measured or from one
//      crystal, an echo, 256QAM 3/5 near its threshold) with packets back
//      byte for byte; back at the next frame after lost samples or a moment
//      without the signal; and the TV end to
//      end: two services (one encrypted) with HE-AAC v2 sound into
//      dec::makeDecoder(Kind::Dvbt2): names by channel number, now / next,
//      the clock, the sound's length and level.
//  ./bin/test_dtv h264 | latm | tv | t2 runs one part.
// ============================================================================
#include "../src/dtv/Fec.h"
#include "../src/dtv/H264.h"
#include "../src/dtv/Hevc.h"
#include "../src/dtv/Latm.h"
#include "../src/codecs/Aac.h"
#include "../src/decoders/IsdbtTv.h"
#include "../src/dsp/DspCommon.h"
#include "../src/dtv/Ts.h"
#include "../src/dtv/IsdbtRx.h"
#include "../src/dtv/IsdbtTx.h"
#include "../src/dtv/Dvbt2.h"
#include "../src/dtv/Dvbt2Fec.h"
#include "../src/dtv/Dvbt2Rx.h"
#include "../src/dtv/Dvbt2Tx.h"
#include "../src/decoders/Dvbt2Tv.h"

#include <algorithm>
#include <chrono>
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

    // A lost packet in an audio PES: with subscribe(pid, true) its intact start
    // still comes, flagged partial; without, the whole PES goes.
    {
        std::vector<std::uint8_t> a(1000), t3;
        for (std::size_t i = 0; i < a.size(); ++i) a[i] = static_cast<std::uint8_t>(i * 7 + 3);
        TsMux m3;
        m3.putPes(0x0083, 0xc0, &a[0], a.size(), 1000, -1, -1, t3);
        const std::size_t first = t3.size();
        m3.putPes(0x0084, 0xc0, &a[0], a.size(), 1000, -1, -1, t3);
        m3.putPes(0x0083, 0xc0, &a[0], 50, 2000, -1, -1, t3);
        m3.putPes(0x0084, 0xc0, &a[0], 50, 2000, -1, -1, t3);
        // The third packet of each long PES lost.
        t3.erase(t3.begin() + static_cast<std::ptrdiff_t>(first + 2 * 188), t3.begin() + static_cast<std::ptrdiff_t>(first + 3 * 188));
        t3.erase(t3.begin() + 2 * 188, t3.begin() + 3 * 188);
        TsDemux d3;
        std::vector<Pes> g3;
        std::vector<std::vector<std::uint8_t> > b3;
        d3.setPesHandler([&](const Pes& p) {
            g3.push_back(p);
            b3.push_back(std::vector<std::uint8_t>(p.data, p.data + p.size));
        });
        d3.subscribe(0x0083, true);
        d3.subscribe(0x0084);
        d3.feed(&t3[0], t3.size());
        bool ok = g3.size() == 3 && g3[0].pid == 0x83 && g3[0].partial && g3[0].pts == 1000 && b3[0].size() > 300 &&
                  b3[0].size() < 400 && std::equal(b3[0].begin(), b3[0].end(), a.begin());
        ok = ok && !g3[1].partial && g3[1].pid == 0x83 && b3[1].size() == 50 && !g3[2].partial && g3[2].pid == 0x84;
        check(ok && d3.stats().partialPes == 1 && d3.stats().ccErrors == 2,
              "TS: a lost packet: the audio PES's intact start comes flagged partial (" +
                  std::to_string(g3.empty() ? 0 : b3[0].size()) + " bytes); unflagged PIDs drop it");
    }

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

// The MD5 lines of a framemd5 reference.
std::vector<std::string> readMd5s(const std::vector<std::uint8_t>& sumsFile) {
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
    return want;
}

// One clip against its reference: every picture bit-exact, in order, with no
// refused, damaged or concealed slice.
void checkH264Clip(const std::string& name, const std::string& what, unsigned seed) {
    const std::string base = "tests/data/dtv/" + name;
    std::vector<std::uint8_t> es, sumsFile;
    if (!readFile(base + ".264", es) || !readFile(base + ".md5", sumsFile)) {
        check(false, base + " found (run from the repository root)");
        return;
    }
    const std::vector<std::string> want = readMd5s(sumsFile);
    dtv::h264::Decoder dec;
    int w = 0, h = 0;
    const std::vector<std::string> got = decodeClip(es, dec, seed, &w, &h);
    int same = 0, firstBad = -1;
    for (std::size_t i = 0; i < want.size() && i < got.size(); ++i) {
        if (got[i] == want[i]) ++same;
        else if (firstBad < 0) firstBad = static_cast<int>(i);
    }
    const dtv::h264::Stats& st = dec.stats();
    char line[400];
    std::snprintf(line, sizeof line, "H.264 %s (%s): %d of %d pictures bit-exact (%dx%d, %llu slices, %llu refused, %llu damaged, first wrong %d%s%s)",
                  name.c_str(), what.c_str(), same, static_cast<int>(want.size()), w, h, static_cast<unsigned long long>(st.slices),
                  static_cast<unsigned long long>(st.refusedSlices), static_cast<unsigned long long>(st.errorSlices), firstBad,
                  *dec.lastRefusal() ? ", refused: " : "", dec.lastRefusal());
    check(!want.empty() && got.size() == want.size() && same == static_cast<int>(want.size()) && st.concealedMbs == 0 &&
              st.refusedSlices == 0 && st.errorSlices == 0,
          line);
}

void testH264() {
    check(md5(std::vector<std::uint8_t>()) == "d41d8cd98f00b204e9800998ecf8427e" &&
              md5(std::vector<std::uint8_t>((const std::uint8_t*)"abc", (const std::uint8_t*)"abc" + 3)) == "900150983cd24fb0d6963f7d28e17f72",
          "MD5 of \"\" and \"abc\"");
    const char* baseline[] = {"h264_a", "h264_b", "h264_c"};
    for (int c = 0; c < 3; ++c) checkH264Clip(baseline[c], "Constrained Baseline, CAVLC", 7u + static_cast<unsigned>(c));

    // Main and High (D57): tests/data/dtv/h264-clips.sh made them.
    const char* const mainHigh[][2] = {
        {"h264_main_p", "Main, CABAC, P only, 3 references, explicit weighted P"},
        {"h264_main_b", "Main, CABAC, 3 B pictures, B pyramid, spatial direct, implicit weights"},
        {"h264_temporal", "Main, CABAC, B pictures, temporal direct"},
        {"h264_high8x8", "High, CABAC, 8x8 transform, Intra 8x8, all partitions"},
        {"h264_weighted", "High, CABAC, a fade: explicit weighted P, implicit weighted B"},
        {"h264_cqm", "High, CABAC, JVT default scaling matrices"},
        {"h264_cqmfile", "High, CABAC, custom 4x4 and 8x8 scaling matrices"},
        {"h264_slices", "High, CABAC, 4 slices per picture"},
        {"h264_cavlc_b", "Main, CAVLC, 3 B pictures, B pyramid"},
        {"h264_cavlc_high", "High, CAVLC, 8x8 transform, Intra 8x8"},
        {"h264_crop", "High, CABAC, 202x134: cropping"},
        {"h264_datv", "High, CABAC, no B pictures, 8x8 transform: a DATV encoder's setting"},
        {"h264_vt", "High, CABAC, B pictures, default bi-prediction: Apple VideoToolbox"},
    };
    const int clips = static_cast<int>(sizeof mainHigh / sizeof mainHigh[0]);
    for (int c = 0; c < clips; ++c) checkH264Clip(mainHigh[c][0], mainHigh[c][1], 21u + static_cast<unsigned>(c));

    // Interlace is refused, with the reason.
    {
        std::vector<std::uint8_t> es;
        if (readFile("tests/data/dtv/h264_interlaced.264", es)) {
            dtv::h264::Decoder dec;
            const std::size_t pictures = decodeClip(es, dec, 5).size();
            const std::string why = dec.lastRefusal();
            check(pictures == 0 && dec.stats().refusedSlices > 0 && why.find("interlaced") != std::string::npos,
                  "H.264: an interlaced (PAFF / MBAFF) clip is refused: \"" + why + "\"");
        } else {
            check(false, "tests/data/dtv/h264_interlaced.264 found");
        }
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

    // Damaged Main / High clips (CABAC, B pictures, 8x8): flipped bits, a
    // piece cut out, a piece repeated, random bytes written over a piece;
    // each copy must decode without a crash and in bounded time.
    {
        const char* damaged[] = {"h264_main_b", "h264_temporal", "h264_high8x8", "h264_weighted", "h264_slices", "h264_datv", "h264_vt",
                                 "h264_cavlc_high"};
        const int kCopies = 20, kHeader = 40;
        const double kMaxSeconds = 5.0;  // a clean copy takes milliseconds; sanitizers ~ 20x
        std::mt19937 rng(17);
        int copies = 0, pictures = 0;
        double slowest = 0;
        for (std::size_t c = 0; c < sizeof damaged / sizeof damaged[0]; ++c) {
            std::vector<std::uint8_t> es2;
            if (!readFile(std::string("tests/data/dtv/") + damaged[c] + ".264", es2)) {
                check(false, std::string(damaged[c]) + " found");
                continue;
            }
            for (int r = 0; r < kCopies; ++r) {
                std::vector<std::uint8_t> bad(es2);
                const std::size_t n = bad.size() - kHeader;
                for (int k = 0; k < 1 + r * 2; ++k) bad[kHeader + rng() % n] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                const std::size_t at = kHeader + rng() % (bad.size() / 2), len = 1 + rng() % 2000;
                switch (r % 4) {
                case 0:  // cut a piece out
                    bad.erase(bad.begin() + static_cast<std::ptrdiff_t>(at), bad.begin() + static_cast<std::ptrdiff_t>(std::min(bad.size(), at + len)));
                    break;
                case 1: {  // repeat a piece
                    const std::vector<std::uint8_t> piece(bad.begin() + static_cast<std::ptrdiff_t>(at),
                                                          bad.begin() + static_cast<std::ptrdiff_t>(std::min(bad.size(), at + len)));
                    bad.insert(bad.begin() + static_cast<std::ptrdiff_t>(at), piece.begin(), piece.end());
                    break;
                }
                case 2:  // random bytes over a piece
                    for (std::size_t i = at; i < std::min(bad.size(), at + len); ++i) bad[i] = static_cast<std::uint8_t>(rng());
                    break;
                default: break;  // bit flips only
                }
                const auto t0 = std::chrono::steady_clock::now();
                dtv::h264::Decoder dec;
                pictures += static_cast<int>(decodeClip(bad, dec, static_cast<unsigned>(r)).size());
                slowest = std::max(slowest, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
                ++copies;
            }
            // Its parameter sets, then pure noise.
            std::vector<std::uint8_t> noise(100000);
            for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<std::uint8_t>(rng());
            const auto t0 = std::chrono::steady_clock::now();
            dtv::h264::Decoder dec;
            dec.decode(&es2[0], std::min<std::size_t>(es2.size(), 1000));
            decodeClip(noise, dec, 4);
            slowest = std::max(slowest, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        }
        char line[200];
        std::snprintf(line, sizeof line, "H.264: %d damaged copies of 8 Main / High clips decode without a crash (%d pictures, slowest %.3f s)",
                      copies, pictures, slowest);
        check(copies == kCopies * 8 && pictures > copies * 5 && slowest < kMaxSeconds, line);
    }
}

// ---------------------------------------------------------------------------
// HEVC: clips made with x265 (tests/data/dtv/hevc-*.265), each picture's MD5
// against ffmpeg's framemd5 (8-bit samples as bytes, 10-bit as 16-bit
// little-endian), as the H.264 clips are.
std::string pictureMd5(const dtv::hevc::Picture& p) {
    std::vector<std::uint8_t> all;
    const std::vector<std::uint16_t>* planes[3] = {&p.y, &p.u, &p.v};
    for (int c = 0; c < 3; ++c)
        for (std::size_t i = 0; i < planes[c]->size(); ++i) {
            const std::uint16_t v = (*planes[c])[i];
            all.push_back(static_cast<std::uint8_t>(v & 0xff));
            if (p.bitDepth > 8) all.push_back(static_cast<std::uint8_t>(v >> 8));
        }
    return md5(all);
}

std::vector<std::string> decodeHevc(const std::vector<std::uint8_t>& es, dtv::hevc::Decoder& dec, unsigned seed, int* w = 0, int* h = 0,
                                    int* bitDepth = 0) {
    std::vector<std::string> sums;
    std::mt19937 rng(seed);
    dtv::hevc::Picture pic;
    for (std::size_t at = 0; at < es.size();) {
        const std::size_t n = std::min<std::size_t>(es.size() - at, 1 + rng() % 3000);
        dec.decode(&es[at], n);
        at += n;
        while (dec.takePicture(pic)) {
            sums.push_back(pictureMd5(pic));
            if (w) *w = pic.width, *h = pic.height, *bitDepth = pic.bitDepth;
        }
    }
    dec.flush();
    while (dec.takePicture(pic)) sums.push_back(pictureMd5(pic));
    return sums;
}

std::vector<std::string> readLines(const std::vector<std::uint8_t>& f) {
    std::vector<std::string> out;
    std::string line;
    for (std::size_t i = 0; i < f.size(); ++i) {
        if (f[i] == '\n') {
            if (!line.empty()) out.push_back(line);
            line.clear();
        } else if (f[i] != '\r') {
            line += static_cast<char>(f[i]);
        }
    }
    if (!line.empty()) out.push_back(line);
    return out;
}

void testHevc() {
    // what each clip exercises (x265 options)
    const char* clips[][2] = {
        {"intra", "intra only, SAO, deblocking, wavefronts"},
        {"default", "P / B, merge, AMVP, temporal MVs, weighted P, adaptive QP"},
        {"bpyramid", "B pyramid, 4 references, weighted B, 5 merge candidates, AMP"},
        {"tools", "scaling lists, transform skip, lossless CUs, CTB 16, 2 slices"},
        {"opengop", "open GOP: CRA with RASL pictures"},
        {"nowpp", "no wavefronts, CTB 32, rectangular partitions"},
        {"main10", "Main 10"},
    };
    std::vector<std::uint8_t> firstClip;
    for (std::size_t c = 0; c < sizeof clips / sizeof clips[0]; ++c) {
        const std::string base = std::string("tests/data/dtv/hevc-") + clips[c][0];
        std::vector<std::uint8_t> es, sumsFile;
        if (!readFile(base + ".265", es) || !readFile(base + ".md5", sumsFile)) {
            check(false, base + " found (run from the repository root)");
            continue;
        }
        if (firstClip.empty()) firstClip = es;
        const std::vector<std::string> want = readLines(sumsFile);
        for (int threads = 1; threads <= 2; ++threads) {
            dtv::hevc::Decoder dec;
            dec.setThreads(threads);
            int w = 0, h = 0, bd = 0;
            const std::vector<std::string> got = decodeHevc(es, dec, 7u + static_cast<unsigned>(c), &w, &h, &bd);
            int same = 0, firstBad = -1;
            for (std::size_t i = 0; i < want.size() && i < got.size(); ++i) {
                if (got[i] == want[i]) ++same;
                else if (firstBad < 0) firstBad = static_cast<int>(i);
            }
            char what[300];
            std::snprintf(what, sizeof what, "HEVC %s (%s; %d thread%s): %d of %d pictures bit-exact (%dx%d, %d-bit, first wrong %d%s%s)",
                          clips[c][0], clips[c][1], threads, threads > 1 ? "s" : "", same, static_cast<int>(want.size()), w, h, bd,
                          firstBad, *dec.lastRefusal() ? ", refused: " : "", dec.lastRefusal());
            check(got.size() == want.size() && same == static_cast<int>(want.size()) && dec.stats().concealedCtbs == 0 &&
                      dec.stats().errorSlices == 0,
                  what);
        }
    }
    // Skipping the non-reference pictures: fewer pictures, each one still
    // one of the right ones.
    {
        std::vector<std::uint8_t> es, sumsFile;
        if (readFile("tests/data/dtv/hevc-bpyramid.265", es) && readFile("tests/data/dtv/hevc-bpyramid.md5", sumsFile)) {
            const std::vector<std::string> want = readLines(sumsFile);
            dtv::hevc::Decoder dec;
            dec.setSkipNonReference(true);
            const std::vector<std::string> got = decodeHevc(es, dec, 5);
            int found = 0;
            for (std::size_t i = 0; i < got.size(); ++i)
                if (std::find(want.begin(), want.end(), got[i]) != want.end()) ++found;
            check(!got.empty() && got.size() < want.size() && found == static_cast<int>(got.size()) && dec.stats().skippedPictures > 0,
                  "HEVC: skipping non-reference pictures gives " + std::to_string(got.size()) + " of " + std::to_string(want.size()) +
                      " pictures, all correct");
        }
    }
    // Joining mid-stream: nothing until the next random access point.
    {
        std::vector<std::uint8_t> es;
        if (readFile("tests/data/dtv/hevc-opengop.265", es)) {
            // the parameter sets (x265 sends them once, before the first slice), then a third of the way in
            std::size_t firstSlice = 0;
            for (std::size_t i = 0; i + 4 < es.size() && !firstSlice; ++i)
                if (es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1 && ((es[i + 3] >> 1) & 63) < 32) firstSlice = i;
            std::vector<std::uint8_t> joined(es.begin(), es.begin() + static_cast<std::ptrdiff_t>(firstSlice));
            joined.insert(joined.end(), es.begin() + static_cast<std::ptrdiff_t>(es.size() / 3), es.end());
            dtv::hevc::Decoder dec;
            const std::vector<std::string> got = decodeHevc(joined, dec, 9);
            check(!got.empty() && dec.stats().skippedPictures > 0 && dec.stats().concealedCtbs == 0,
                  "HEVC: joined a third of the way in, decodes from the next CRA (" + std::to_string(got.size()) + " pictures)");
        }
    }
    // Damage: flipped bits, cut pieces, noise; must not crash, pictures still come.
    if (!firstClip.empty()) {
        std::vector<std::uint8_t> es;
        readFile("tests/data/dtv/hevc-default.265", es);
        std::mt19937 rng(11);
        int pictures = 0;
        for (int r = 0; r < 60; ++r) {
            std::vector<std::uint8_t> bad(es);
            for (int k = 0; k < 1 + r; ++k) {
                const std::size_t at = 100 + rng() % (bad.size() - 100);
                bad[at] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            }
            if (r % 3 == 0) {
                const std::size_t at = 100 + rng() % (bad.size() - 1500);
                bad.erase(bad.begin() + static_cast<std::ptrdiff_t>(at), bad.begin() + static_cast<std::ptrdiff_t>(at + 1 + rng() % 1000));
            }
            dtv::hevc::Decoder dec;
            dec.setThreads(1 + r % 3);
            pictures += static_cast<int>(decodeHevc(bad, dec, static_cast<unsigned>(r)).size());
        }
        std::vector<std::uint8_t> noise(200000);
        for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<std::uint8_t>(rng());
        dtv::hevc::Decoder dec;
        dec.decode(&es[0], 200);  // parameter sets first, then garbage
        decodeHevc(noise, dec, 3);
        check(pictures > 60 * 6, "HEVC: 60 damaged copies of a clip decode without a crash (" + std::to_string(pictures) + " pictures)");
    }
    // RGB: a grey picture, both matrices; scaled.
    {
        dtv::hevc::Picture p;
        p.width = 4, p.height = 2, p.bitDepth = 10;
        p.y.assign(8, 940);  // white, limited range
        p.u.assign(2, 512), p.v.assign(2, 512);
        std::vector<std::uint8_t> rgb;
        dtv::hevc::toRgb(p, rgb);
        bool white = rgb.size() == 24;
        for (std::size_t i = 0; i < rgb.size(); ++i) white = white && rgb[i] >= 254;
        dtv::hevc::toRgb(p, rgb, 2, 1);
        check(white && rgb.size() == 6 && rgb[0] >= 254, "HEVC: 10-bit white to RGB, and scaled to 2x1");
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

// PES cut short by lost packets: the whole frames before the cut decode,
// dropPending() forgets the cut one, and the next PES decodes from its start.
void testLatmCut() {
    std::vector<std::uint8_t> he;
    if (!readFile("tests/data/dtv/aac_hev2.latm", he)) {
        check(false, "tests/data/dtv/aac_hev2.latm found");
        return;
    }
    const std::vector<std::vector<std::uint8_t> > fr = loasFrames(he);
    dtv::LatmParser p, q;
    codec::AacDecoder aac, aacQ;
    unsigned gen = 0, genQ = 0;
    std::vector<std::uint8_t> u;
    std::vector<float> pcm;
    std::size_t units = 0, expect = 0, fails = 0, unitsQ = 0, failsQ = 0;
    for (std::size_t at = 0; at + 12 <= fr.size() && at < 1200; at += 12) {  // "PES" of 12 frames
        std::vector<std::uint8_t> pes;
        for (std::size_t k = at; k < at + 12; ++k) pes.insert(pes.end(), fr[k].begin(), fr[k].end());
        const bool cut = (at / 12) % 3 == 1;  // every third loses its tail mid-frame
        std::size_t n = pes.size();
        if (cut) {
            std::size_t keep = 0;
            for (std::size_t k = at; k < at + 7; ++k) keep += fr[k].size();
            n = keep + fr[at + 7].size() / 2;  // 7 whole frames, then half of one
        }
        expect += cut ? 7 : 12;
        p.feed(&pes[0], n);
        q.feed(&pes[0], n);
        while (p.takeUnit(u)) {
            if (p.configGeneration() != gen) {
                gen = p.configGeneration();
                aac.init(p.config());
            }
            ++units;
            if (!aac.decode(u, pcm)) ++fails;
        }
        while (q.takeUnit(u)) {
            if (q.configGeneration() != genQ) {
                genQ = q.configGeneration();
                aacQ.init(q.config());
            }
            ++unitsQ;
            if (!aacQ.decode(u, pcm)) ++failsQ;
        }
        if (cut) p.dropPending();  // q: the cut frame left to run into the next PES
    }
    char b[200];
    std::snprintf(b, sizeof b, "LATM: PES cut mid-frame: %zu of %zu whole frames decoded, %zu failures (without dropPending: %zu, %zu)",
                  units, expect, fails, unitsQ, failsQ);
    // The first PES has no confirmed sync until its second frame: one held back at most.
    check(units + 1 >= expect && units <= expect && fails == 0, b);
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

// ---------------------------------------------------------------------------
// DVB-T2

// BCH + LDPC at every rate of both sizes: encode, noise, decode; BCH's
// limit; a permutation is a bijection.
bool isPermutation(const std::vector<int>& p, std::size_t n) {
    if (p.size() != n) return false;
    std::vector<char> seen(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
        if (p[i] < 0 || static_cast<std::size_t>(p[i]) >= n || seen[static_cast<std::size_t>(p[i])]) return false;
        seen[static_cast<std::size_t>(p[i])] = 1;
    }
    return true;
}

void testT2Fec() {
    using namespace dtv::t2;
    const CodeRate normal[] = {CodeRate::R1_2, CodeRate::R3_5, CodeRate::R2_3, CodeRate::R3_4, CodeRate::R4_5, CodeRate::R5_6};
    const CodeRate shortR[] = {CodeRate::R1_4, CodeRate::R1_3, CodeRate::R2_5, CodeRate::R1_2, CodeRate::R3_5,
                               CodeRate::R2_3, CodeRate::R3_4, CodeRate::R4_5, CodeRate::R5_6};
    std::mt19937 rng(41);
    for (int sz = 0; sz < 2; ++sz) {
        const FecSize size = sz ? FecSize::Short : FecSize::Normal;
        const int count = sz ? 9 : 6;
        int ok = 0, exact = 0, itSum = 0, bchOk = 0, bchLimit = 0, quick = 0, garbageIts = 0;
        for (int r = 0; r < count; ++r) {
            const CodeRate rate = sz ? shortR[r] : normal[r];
            const FecParams fp = fecParams(size, rate);
            const Bch& bch = bchCode(size, rate);
            const LdpcCode& code = ldpcCode(size, rate);
            std::vector<std::uint8_t> info(static_cast<std::size_t>(fp.kbch)), bc(static_cast<std::size_t>(fp.kldpc)),
                cw(static_cast<std::size_t>(fp.nldpc)), hard(cw.size());
            for (std::size_t i = 0; i < info.size(); ++i) info[i] = static_cast<std::uint8_t>(rng() & 1u);
            bch.encode(&info[0], &bc[0]);
            code.encode(&bc[0], &cw[0]);
            ok += code.check(&cw[0]) ? 1 : 0;
            // BPSK, 2 dB (16K: 2.7 dB) above the code's threshold (EN 302 307's QPSK
            // figures less 3 dB)
            const double qpsk[] = {-2.35, -1.24, -0.30, 1.00, 2.23, 3.10, 4.03, 4.68, 5.18};  // 1/4 ... 5/6
            const int ri = rate == CodeRate::R1_4 ? 0 : rate == CodeRate::R1_3 ? 1 : rate == CodeRate::R2_5 ? 2 : rate == CodeRate::R1_2 ? 3
                         : rate == CodeRate::R3_5 ? 4 : rate == CodeRate::R2_3 ? 5 : rate == CodeRate::R3_4 ? 6 : rate == CodeRate::R4_5 ? 7 : 8;
            const double esn0 = qpsk[ri] - 3 + 2 + (sz ? 0.7 : 0);
            const double sigma = std::sqrt(1 / (2 * std::pow(10.0, esn0 / 10)));
            std::normal_distribution<double> g(0.0, sigma);
            std::vector<float> llr(cw.size());
            for (std::size_t i = 0; i < cw.size(); ++i) {
                const double y = (cw[i] ? -1.0 : 1.0) + g(rng);
                llr[i] = static_cast<float>(2 * y / (sigma * sigma));
            }
            LdpcCode::Work w;
            const int it = code.decode(&llr[0], &hard[0], 50, w);
            itSum += std::abs(it);
            const int fixed = bch.decode(&hard[0]);
            exact += fixed >= 0 && std::equal(info.begin(), info.end(), hard.begin()) ? 1 : 0;
            // BCH alone: t errors fixed, t + 2 refused or at least not "fixed" to the original
            std::vector<std::uint8_t> e(bc);
            const int t = fp.t;
            for (int k = 0; k < t; ++k) e[static_cast<std::size_t>((k * 7919 + 13) % fp.kldpc)] ^= 1;
            bchOk += bch.decode(&e[0]) == t && e == bc ? 1 : 0;
            std::vector<std::uint8_t> f(bc);
            for (int k = 0; k < t + 2; ++k) f[static_cast<std::size_t>((k * 7919 + 13) % fp.kldpc)] ^= 1;
            bchLimit += bch.decode(&f[0]) < 0 || f != bc ? 1 : 0;
            // No signal at all (a frame broken by lost samples): the decoder
            // gives up once its unsatisfied checks stop falling, not after 50
            // iterations (a broken frame cost as much as fifteen good ones).
            std::normal_distribution<double> junk(0.0, 1.0);
            for (std::size_t i = 0; i < cw.size(); ++i) llr[i] = static_cast<float>(4 * junk(rng));
            const int gi = code.decode(&llr[0], &hard[0], 50, w);
            garbageIts += std::abs(gi);
            quick += gi < 0 && gi >= -12 ? 1 : 0;
        }
        char b[200];
        std::snprintf(b, sizeof b, "T2 FEC %s: %d rates encode to codewords (%d), decode bit-exact through noise (%d, %.1f iterations avg)",
                      sz ? "16K" : "64K", count, ok, exact, itSum / static_cast<double>(count));
        check(ok == count && exact == count, b);
        std::snprintf(b, sizeof b, "T2 BCH %s: t errors fixed at every rate (%d of %d), t + 2 never passed off as the original (%d)",
                      sz ? "16K" : "64K", bchOk, count, bchLimit);
        check(bchOk == count && bchLimit == count, b);
        std::snprintf(b, sizeof b, "T2 LDPC %s: noise for a block given up early at every rate (%d of %d, %.1f iterations avg, of 50)",
                      sz ? "16K" : "64K", quick, count, garbageIts / static_cast<double>(count));
        check(quick == count, b);
    }
}

void testT2Frame() {
    using namespace dtv::t2;
    // The frequency interleaver: a bijection for every FFT size, even and odd symbols.
    int good = 0, all = 0;
    const int ffts[] = {1024, 2048, 4096, 8192, 16384, 32768};
    for (int i = 0; i < 6; ++i) {
        FrameShape f;
        f.fft = ffts[i];
        f.guard = G1_8;
        f.pp = 2;
        f.dataSymbols = 10;
        if (!derive(f)) continue;
        for (int odd = 0; odd < 2; ++odd) {
            std::vector<int> h;
            freqPermutation(f.fft, f.cdata, odd != 0, h);
            ++all;
            good += isPermutation(h, static_cast<std::size_t>(f.cdata)) ? 1 : 0;
        }
    }
    check(all == 12 && good == 12, "T2 frequency interleaver: a permutation of the data cells, 1K to 32K, even and odd symbols");
    // Cell and bit interleavers.
    good = all = 0;
    for (int sz = 0; sz < 2; ++sz)
        for (int mod = 0; mod < 4; ++mod) {
            const FecSize size = sz ? FecSize::Short : FecSize::Normal;
            const FecParams fp = fecParams(size, CodeRate::R3_5);
            std::vector<int> l0, perm;
            cellPermutation(size, mod, l0);
            bitPermutation(size, CodeRate::R3_5, mod, perm);
            all += 2;
            good += isPermutation(l0, static_cast<std::size_t>(fp.nldpc / bitsPerCell(mod))) ? 1 : 0;
            good += isPermutation(perm, static_cast<std::size_t>(fp.nldpc)) ? 1 : 0;
        }
    check(good == all, "T2 cell and bit interleavers: permutations (64K and 16K, QPSK to 256QAM)");
    // L1-pre round trip through its coding (BPSK cells, a little noise).
    L1Pre p;
    p.s1 = 0;
    p.s2 = 7;
    p.guard = G1_8;
    p.l1Mod = 3;
    p.l1PostSize = 250 * 6;
    p.l1PostInfoSize = 318;
    p.pilotPattern = 1;
    p.cellId = 0x1234;
    p.networkId = 0x3001;
    p.t2SystemId = 0x8001;
    p.numT2Frames = 2;
    p.numDataSymbols = 59;
    p.numRf = 1;
    p.t2Version = 2;
    std::vector<std::uint8_t> bits, back;
    l1PreBits(p, bits);
    std::vector<Cf> cells;
    encodeL1Pre(bits, cells);
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0.f, 0.5f);
    std::vector<float> llr(cells.size());
    for (std::size_t i = 0; i < cells.size(); ++i) llr[i] = 4 * (cells[i].real() + g(rng));
    L1Pre q;
    const bool ok = decodeL1Pre(&llr[0], back) && parseL1Pre(&back[0], q);
    check(ok && cells.size() == 1840 && q.guard == p.guard && q.l1PostSize == p.l1PostSize && q.cellId == p.cellId &&
              q.networkId == p.networkId && q.numDataSymbols == 59 && q.pilotPattern == 1,
          "T2 L1-pre: 200 bits -> 1840 BPSK cells -> noise -> back, CRC good, fields equal");
    // BB header: CRC-8 and the mode
    BbHeader h;
    h.dfl = 38688;
    h.syncd = 1234;
    h.hem = true;
    h.upl = 0;
    h.sync = 0;
    std::uint8_t hb[80];
    bbHeaderBits(h, hb);
    BbHeader h2;
    const bool hOk = parseBbHeader(hb, h2) && h2.dfl == 38688 && h2.syncd == 1234 && h2.hem;
    hb[17] ^= 1;
    check(hOk && !parseBbHeader(hb, h2), "T2 BBHEADER: round trip (high-efficiency mode), a flipped bit refused by its CRC-8");
}

// A NIT: the network name, one transport stream with LCNs (EICTA 0x83).
std::vector<std::uint8_t> nitWithLcns(const std::string& name, std::uint16_t tsid, std::uint16_t onid,
                                      const std::vector<std::pair<int, int> >& lcns) {
    std::vector<std::uint8_t> b;
    b.push_back(0xf0);
    b.push_back(static_cast<std::uint8_t>(2 + name.size()));
    b.push_back(0x40);
    b.push_back(static_cast<std::uint8_t>(name.size()));
    b.insert(b.end(), name.begin(), name.end());
    std::vector<std::uint8_t> d;
    d.push_back(0x83);
    d.push_back(static_cast<std::uint8_t>(4 * lcns.size()));
    for (std::size_t i = 0; i < lcns.size(); ++i) {
        d.push_back(static_cast<std::uint8_t>(lcns[i].first >> 8));
        d.push_back(static_cast<std::uint8_t>(lcns[i].first));
        d.push_back(static_cast<std::uint8_t>(0xfc | ((lcns[i].second >> 8) & 3)));
        d.push_back(static_cast<std::uint8_t>(lcns[i].second));
    }
    const std::size_t loop = 6 + d.size();
    b.push_back(static_cast<std::uint8_t>(0xf0 | (loop >> 8)));
    b.push_back(static_cast<std::uint8_t>(loop));
    b.push_back(static_cast<std::uint8_t>(tsid >> 8));
    b.push_back(static_cast<std::uint8_t>(tsid));
    b.push_back(static_cast<std::uint8_t>(onid >> 8));
    b.push_back(static_cast<std::uint8_t>(onid));
    b.push_back(static_cast<std::uint8_t>(0xf0 | (d.size() >> 8)));
    b.push_back(static_cast<std::uint8_t>(d.size()));
    b.insert(b.end(), d.begin(), d.end());
    return dtv::TsMux::section(0x40, 0x3001, 0, 0, 0, b);
}

// Annex A text, logical channel numbers, CA and the DVB stream kinds.
void testT2Si() {
    using namespace dtv;
    const std::uint8_t cafe[] = {'C', 'a', 'f', 0xc2, 'e', ' ', 0xc8, 'u', 'b', 'e', 'r', ' ', 0xa4, '5'};
    const std::uint8_t utf[] = {0x15, 0xc3, 0xa9, 0xc3, 0xa9, 'n'};
    const std::uint8_t tr[] = {0x05, 'D', 0xf0, 'a'};  // 8859-9: g with breve
    check(siText(cafe, sizeof cafe, kTextIso6937) == "Caf\xc3\xa9 \xc3\xbc" "ber \xe2\x82\xac" "5" && siText(utf, sizeof utf, kTextIso6937) == "\xc3\xa9\xc3\xa9n" &&
              siText(tr, sizeof tr, kTextIso6937) == "D\xc4\x9f" "a",
          "SI text (DVB): ISO 6937 by default (diacritics on the next letter, the euro sign), UTF-8 and 8859-9 by selector");
    // A multiplex: a free service with an LCN, a scrambled one (CA in its PMT,
    // free_CA_mode, scrambled packets), AC-3 and subtitles by descriptor.
    TsMux mux;
    std::vector<std::uint8_t> ts;
    std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
    progs.push_back(std::make_pair(std::uint16_t(1), std::uint16_t(0x100)));
    progs.push_back(std::make_pair(std::uint16_t(2), std::uint16_t(0x200)));
    mux.putSection(0x0000, TsMux::pat(0x0905, progs), ts);
    std::vector<EsInfo> s1(1);
    s1[0].pid = 0x101;
    s1[0].type = StreamAacLatm;
    mux.putSection(0x100, TsMux::pmt(1, 0x101, s1), ts);
    // PMT 2 by hand: a CA descriptor on the programme, HEVC, AC-3 (0x06 + 0x6a), subtitles (0x06 + 0x59)
    {
        std::vector<std::uint8_t> b = {0xe2, 0x01, 0xf0, 0x06, 0x09, 0x04, 0x01, 0x00, 0xe3, 0x00,
                                       0x24, 0xe2, 0x01, 0xf0, 0x00,
                                       0x06, 0xe2, 0x02, 0xf0, 0x03, 0x6a, 0x01, 0x00,
                                       0x06, 0xe2, 0x03, 0xf0, 0x0a, 0x59, 0x08, 'd', 'u', 't', 0x10, 0x00, 0x01, 0x00, 0x01};
        mux.putSection(0x200, TsMux::section(0x02, 2, 0, 0, 0, b), ts);
    }
    std::vector<TsMux::SdtEntry> sv(2);
    sv[0].id = 1;
    sv[0].type = 0x02;
    sv[0].provider = "KPN";
    sv[0].name = "NPO Radio 1";
    sv[1].id = 2;
    sv[1].type = 0x1f;
    sv[1].provider = "KPN";
    sv[1].name = "Betaal TV";
    sv[1].freeCa = true;
    mux.putSection(0x0011, TsMux::sdt(0x0905, 0x2210, sv), ts);
    {
        std::vector<std::pair<int, int> > l;
        l.push_back(std::make_pair(1, 1));
        l.push_back(std::make_pair(2, 7));
        mux.putSection(0x0010, nitWithLcns("Digitenne", 0x0905, 0x2210, l), ts);
    }
    // a scrambled packet of service 2's video
    std::uint8_t pk[188] = {0x47, 0x02, 0x01, 0x90};
    ts.insert(ts.end(), pk, pk + 188);
    TsDemux d;
    d.setDvb(true);
    d.feed(&ts[0], ts.size());
    const Service* a = d.service(1);
    const Service* b = d.service(2);
    check(a && b && d.networkName() == "Digitenne" && a->lcn == 1 && b->lcn == 7 && a->name == "NPO Radio 1" && !a->scrambled() &&
              b->freeCa && b->caPmt && b->scrambledSeen && b->scrambled(),
          "SI (DVB): network name, logical channel numbers 1 and 7 (NIT 0x83), the scrambled service by SDT, PMT and packets");
    check(b && b->streams.size() == 3 && std::string(streamName(b->streams[0])) == "HEVC" && std::string(streamName(b->streams[1])) == "AC-3" &&
              std::string(streamName(b->streams[2])) == "subtitles" && b->streams[2].language == "",
          "SI (DVB): HEVC, AC-3 and subtitles named from the PMT's stream types and descriptors");
}

// Tx -> impairments -> Rx: numbered packets back, byte for byte, in order.
struct T2Run {
    long good = 0, bad = 0, gaps = 0, packets = 0;
    float mer = 0;
    double ppm = 0;
    long fecBad = 0;
    long missing = 0;  // packets lost in the gaps
};

std::vector<dtv::t2::Cf> t2Channel(const std::vector<dtv::t2::Cf>& s, double snrDb, double cfoHz, double ppm, int echo, unsigned seed) {
    typedef dtv::t2::Cf C;
    const double fs = 64e6 / 7, rho = 1 + ppm * 1e-6;  // rx samples per tx sample... (the rx clock runs ppm fast)
    std::vector<C> e(s.size());
    for (std::size_t i = 0; i < s.size(); ++i) e[i] = s[i] + (echo && i >= static_cast<std::size_t>(echo) ? s[i - echo] * C(0.3f, 0.2f) : C(0, 0));
    double pw = 0;
    for (std::size_t i = 0; i < e.size(); ++i) pw += std::norm(e[i]);
    pw /= std::max<std::size_t>(1, e.size());
    const float sig = static_cast<float>(std::sqrt(pw / std::pow(10.0, snrDb / 10) / 2));
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, 1.f);
    const std::size_t n = static_cast<std::size_t>((e.size() - 40) * rho);
    std::vector<C> r(n);
    for (std::size_t k = 0; k < n; ++k) {
        const double t = k / rho;
        const long i0 = static_cast<long>(t);
        const double fr = t - i0;
        C acc(0, 0);
        for (int j = -15; j <= 16; ++j) {
            const long q = i0 + j;
            if (q < 0 || q >= static_cast<long>(e.size())) continue;
            const double x = j - fr;
            const double sn = std::fabs(x) < 1e-9 ? 1 : std::sin(3.14159265358979 * x) / (3.14159265358979 * x);
            const double w = 0.42 + 0.5 * std::cos(3.14159265358979 * x / 17) + 0.08 * std::cos(2 * 3.14159265358979 * x / 17);
            acc += e[static_cast<std::size_t>(q)] * static_cast<float>(sn * w);
        }
        const double ph = std::fmod(2 * 3.14159265358979 * cfoHz * k / fs, 2 * 3.14159265358979);
        r[k] = acc * C(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) + C(sig * nd(rng), sig * nd(rng));
    }
    return r;
}

// cutAt >= 0: cutLen received samples from there are lost (a receiver's
// dropped block), or with blank only the signal goes (noise left).
T2Run t2Chain(const dtv::t2::TxConfig& c, int frames, double snrDb, double cfoHz, double ppm, int echo, double rfHz, int workers,
              long cutAt = -1, long cutLen = 0, bool blank = false) {
    using namespace dtv::t2;
    T2Run out;
    Dvbt2Tx tx(c);
    if (!tx.valid()) return out;
    std::vector<Cf> s(20000, Cf(0, 0));
    std::uint32_t seq = 0;
    for (int i = 0; i < frames; ++i) {
        std::vector<std::uint8_t> ts;
        for (int k = 0; k < 6000; ++k) {
            std::uint8_t pk[188];
            pk[0] = 0x47;
            pk[1] = 0x01;
            pk[2] = 0x00;
            pk[3] = static_cast<std::uint8_t>(0x10 | (seq & 15));
            for (int j = 4; j < 188; ++j) pk[j] = static_cast<std::uint8_t>(seq * 7 + j);
            pk[4] = static_cast<std::uint8_t>(seq >> 24);
            pk[5] = static_cast<std::uint8_t>(seq >> 16);
            pk[6] = static_cast<std::uint8_t>(seq >> 8);
            pk[7] = static_cast<std::uint8_t>(seq);
            ++seq;
            ts.insert(ts.end(), pk, pk + 188);
        }
        tx.push(0, &ts[0], ts.size());
        tx.frame(s);
    }
    s.resize(s.size() + 300000, Cf(0, 0));
    if (blank && cutAt >= 0) {
        const std::size_t a = std::min(s.size(), static_cast<std::size_t>(cutAt)), e = std::min(s.size(), a + static_cast<std::size_t>(cutLen));
        std::fill(s.begin() + static_cast<std::ptrdiff_t>(a), s.begin() + static_cast<std::ptrdiff_t>(e), Cf(0, 0));
    }
    std::vector<Cf> r = t2Channel(s, snrDb, cfoHz, ppm, echo, 9);
    if (!blank && cutAt >= 0) {
        const std::size_t a = std::min(r.size(), static_cast<std::size_t>(cutAt)), e = std::min(r.size(), a + static_cast<std::size_t>(cutLen));
        r.erase(r.begin() + static_cast<std::ptrdiff_t>(a), r.begin() + static_cast<std::ptrdiff_t>(e));
    }
    Dvbt2Rx rx;
    rx.setRfHz(rfHz);
    rx.setWorkers(workers);
    std::vector<std::uint8_t> got;
    for (std::size_t i = 0; i < r.size(); i += 50000) {
        rx.process(&r[i], std::min<std::size_t>(50000, r.size() - i));
        rx.takeTs(got);
    }
    rx.flush();
    rx.takeTs(got);
    long last = -1;
    for (std::size_t i = 0; i + 188 <= got.size(); i += 188) {
        const std::uint8_t* p = &got[i];
        const std::uint32_t n = static_cast<std::uint32_t>(p[4]) << 24 | static_cast<std::uint32_t>(p[5]) << 16 | static_cast<std::uint32_t>(p[6]) << 8 | p[7];
        bool ok = p[0] == 0x47 && p[1] == 0x01 && p[2] == 0x00;
        for (int j = 8; j < 188 && ok; ++j) ok = p[j] == static_cast<std::uint8_t>(n * 7 + j);
        if (!ok) {
            if (!(p[1] == 0x1f && p[2] == 0xff)) ++out.bad;  // (null packets: the transmitter's filler)
            continue;
        }
        ++out.good;
        if (last >= 0 && static_cast<long>(n) != last + 1) {
            ++out.gaps;
            out.missing += static_cast<long>(n) - last - 1;
        }
        last = static_cast<long>(n);
    }
    const Dvbt2Status st = rx.status();
    out.packets = st.packets;
    out.mer = st.mer;
    out.ppm = st.clockPpm;
    out.fecBad = st.fecBad;
    return out;
}

void testT2Chain() {
    using namespace dtv::t2;
    struct Case {
        const char* name;
        int fft, guard, pp, symbols, mod;
        CodeRate rate;
        FecSize size;
        bool rotated, hem;
        int blocks, ti, frames;
        double snr, cfo, ppm;
        int echo;
        double rf;
    };
    const Case cases[] = {
        {"8K 1/16 PP7, 64QAM 2/3 64K rotated, HEM, 2 TI blocks: 25 dB, +23.4 kHz (21 carriers), 5 ppm, echo", 8192, G1_16, 7, 30,
         Qam64, CodeRate::R2_3, FecSize::Normal, true, true, 10, 2, 4, 25, 23400, 5, 120, 0},
        {"2K 1/4 PP1, QPSK 1/2 16K, normal mode: 8 dB, -3.1 kHz", 2048, G1_4, 1, 60, Qpsk, CodeRate::R1_2, FecSize::Short, false, false,
         8, 1, 6, 8, -3100, 0, 0, 0},
        {"16K 19/128 PP2, 16QAM 3/4 16K: 20 dB, -12 ppm from one crystal (the HackRF's), +7.7 kHz", 16384, G19_128, 2, 40, Qam16,
         CodeRate::R3_4, FecSize::Short, true, true, 40, 1, 4, 20, 7703, -12, 0, 642e6},
        {"32K 1/8 PP2, 256QAM 3/5 64K rotated, HEM, 3 TI blocks (Digitenne): 24 dB, +7.7 kHz, -12 ppm, echo", 32768, G1_8, 2, 59,
         Qam256, CodeRate::R3_5, FecSize::Normal, true, true, 183, 3, 3, 24, 7703, -12, 274, 642e6},
        // The same 0.5 dB from its cliff: with raw (unsmoothed) pilots for the
        // channel this lost about 1 block in 5 (the live bursts at 570 MHz).
        {"32K 1/8 PP2, 256QAM 3/5 64K rotated, HEM, 3 TI blocks (Digitenne): 19.5 dB, the pilots' noise smoothed out", 32768, G1_8, 2,
         59, Qam256, CodeRate::R3_5, FecSize::Normal, true, true, 183, 3, 3, 19.5, 7703, -12, 274, 642e6},
    };
    for (std::size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const Case& k = cases[i];
        TxConfig c;
        c.shape.fft = k.fft;
        c.shape.guard = k.guard;
        c.shape.pp = k.pp;
        c.shape.dataSymbols = k.symbols;
        c.l1Mod = k.mod == Qpsk ? 1 : 3;  // (a robust multiplex signals robustly: QPSK L1-post)
        TxPlp p;
        p.mod = k.mod;
        p.rate = k.rate;
        p.size = k.size;
        p.rotated = k.rotated;
        p.hem = k.hem;
        p.blocks = k.blocks;
        p.tiBlocks = k.ti;
        c.plps.push_back(p);
        const T2Run r = t2Chain(c, k.frames, k.snr, k.cfo, k.ppm, k.echo, k.rf, 4);
        const FecParams fp = fecParams(k.size, k.rate);
        const long perFrame = static_cast<long>(k.blocks) * (fp.kbch - 80) / 8 / (k.hem ? 187 : 188);
        const long minGood = (k.frames - 1) * perFrame * 9 / 10;
        char b[400];
        std::snprintf(b, sizeof b, "T2 chain %s: %ld packets good, %ld bad, %ld gaps, %ld FEC blocks lost, MER %.1f dB, clock %+.1f ppm", k.name,
                      r.good, r.bad, r.gaps, r.fecBad, r.mer, r.ppm);
        check(r.good >= minGood && r.bad == 0 && r.gaps == 0 && r.fecBad == 0, b);
    }
}

// A moment without the signal, or without samples (the radio dropped a
// block: the frame's timing jumps): the receiver finds the next P1 and is
// back at the next frame, whatever the frame it was in.
void testT2Recovery() {
    using namespace dtv::t2;
    TxConfig c;
    c.shape.fft = 8192;
    c.shape.guard = G1_16;
    c.shape.pp = 7;
    c.shape.dataSymbols = 30;
    c.l1Mod = 3;
    TxPlp p;
    p.mod = Qam64;
    p.rate = CodeRate::R2_3;
    p.blocks = 10;
    p.tiBlocks = 2;
    c.plps.push_back(p);
    const FecParams fp = fecParams(p.size, p.rate);
    const long perFrame = static_cast<long>(p.blocks) * (fp.kbch - 80) / 8 / 187;
    const long frameLen = 2048 + 31L * (8192 + 512);  // P1, P2 and 30 data symbols
    struct Case {
        const char* what;
        long at, len;
        bool blank;
    };
    const Case cases[] = {
        {"16384 samples lost mid-frame (a dropped block)", 20000 + 3 * frameLen + frameLen / 3, 16384, false},
        {"a frame and a half of samples lost", 20000 + 3 * frameLen + 5000, frameLen * 3 / 2, false},
        {"the signal gone for 40 ms (noise only)", 20000 + 3 * frameLen + frameLen / 2, 366000, true},
    };
    const int frames = 10;
    for (std::size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const Case& k = cases[i];
        const T2Run r = t2Chain(c, frames, 25, 2000, 3, 0, 642e6, 4, k.at, k.len, k.blank);
        const long lostFrames = (r.missing + perFrame - 1) / perFrame;
        const long hit = (k.len + frameLen - 1) / frameLen;
        char b[300];
        std::snprintf(b, sizeof b, "T2 recovery, %s: %ld packets good, %ld bad, %ld gaps, %ld missing (%ld frames' worth; %ld frames hit)",
                      k.what, r.good, r.bad, r.gaps, r.missing, lostFrames, hit);
        // only the frames the cut touched (a dropped block searched from
        // where the next P1 was due, which it then came before: one more)
        check(r.bad == 0 && r.gaps <= 1 && r.missing <= hit * perFrame + perFrame / 2 && r.good >= (frames - 2 - hit) * perFrame, b);
    }
}

// DVB-T2 TV end to end: two services through Dvbt2Tx into the decoder.
void testT2Tv() {
    using namespace dtv;
    using namespace dtv::t2;
    std::vector<std::uint8_t> loas;
    if (!readFile("tests/data/dtv/aac_hev2.latm", loas)) {
        check(false, "tests/data/dtv found (run from the repository root)");
        return;
    }
    const std::vector<std::vector<std::uint8_t> > afr = loasFrames(loas);
    TxConfig c;
    c.shape.fft = 8192;
    c.shape.guard = G1_8;
    c.shape.pp = 7;
    c.shape.dataSymbols = 30;
    TxPlp p;
    p.mod = Qam64;
    p.rate = dtv::t2::CodeRate::R2_3;
    p.blocks = 10;
    p.tiBlocks = 2;
    c.plps.push_back(p);
    Dvbt2Tx tx(c);
    check(tx.valid(), "T2 TV: the test modulator's configuration (" + tx.why() + ")");
    if (!tx.valid()) return;
    const double frameSec = (2048 + static_cast<double>(tx.shape().symbols()) * tx.shape().symbolSamples()) / (64e6 / 7);
    const std::uint16_t tsid = 0x0906, onid = 0x2210, apid = 0x101, vpid = 0x100, apid2 = 0x201;
    Event now, next;
    now.valid = next.valid = true;
    now.id = 1;
    now.start = 1796558400;
    now.duration = 3600;
    now.name = "NOS Journaal";
    next.id = 2;
    next.start = now.start + 3600;
    next.duration = 1800;
    next.name = "Nieuwsuur";
    TsMux mux;
    std::vector<Cf> sig(30000, Cf(0, 0));
    const long long P0 = 1000000;
    std::size_t nextAudio = 0;
    // The picture: an HEVC test clip (176x144, 25 a second), its access
    // units sent over and over.
    std::vector<std::vector<std::uint8_t> > aus;
    {
        std::vector<std::uint8_t> es;
        readFile("tests/data/dtv/hevc-default.265", es);
        std::vector<std::size_t> starts;
        bool inSlices = false;
        for (std::size_t i = 0; i + 5 < es.size(); ++i) {
            if (!(es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1)) continue;
            const std::size_t at = i > 0 && es[i - 1] == 0 ? i - 1 : i;
            const int type = (es[i + 3] >> 1) & 63;
            if (type < 32) {
                if (es[i + 5] & 0x80) {  // first_slice_segment_in_pic_flag
                    if (!inSlices) {
                        if (starts.empty()) starts.push_back(0);
                    } else {
                        starts.push_back(at);
                    }
                }
                inSlices = true;
            } else if (inSlices && (type <= 34 || type == 39)) {
                starts.push_back(at);
                inSlices = false;
            }
        }
        for (std::size_t k = 0; k < starts.size(); ++k)
            aus.push_back(std::vector<std::uint8_t>(es.begin() + static_cast<std::ptrdiff_t>(starts[k]),
                                                    k + 1 < starts.size() ? es.begin() + static_cast<std::ptrdiff_t>(starts[k + 1]) : es.end()));
    }
    std::size_t nextVideo = 0;
    double nextSi = 0;
    const double t0 = 0.5;
    for (int f = 0; f * frameSec < t0 + 2.6; ++f) {
        const double t = f * frameSec;
        std::vector<std::uint8_t> ts;
        if (t >= nextSi) {
            nextSi += 0.1;
            std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
            progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
            progs.push_back(std::make_pair(std::uint16_t(710), std::uint16_t(0x1000)));
            progs.push_back(std::make_pair(std::uint16_t(720), std::uint16_t(0x1001)));
            mux.putSection(0x0000, TsMux::pat(tsid, progs), ts);
            std::vector<EsInfo> s1(2);
            s1[0].pid = vpid;
            s1[0].type = StreamHevc;
            s1[1].pid = apid;
            s1[1].type = StreamAacLatm;
            s1[1].language = "dut";
            mux.putSection(0x1000, TsMux::pmt(710, vpid, s1), ts);
            std::vector<EsInfo> s2(1);
            s2[0].pid = apid2;
            s2[0].type = StreamAacLatm;
            mux.putSection(0x1001, TsMux::pmt(720, apid2, s2), ts);
            std::vector<TsMux::SdtEntry> sv(2);
            sv[0].id = 710;
            sv[0].type = 0x1f;
            sv[0].provider = "KPN";
            sv[0].name = "NPO 1";
            sv[1].id = 720;
            sv[1].type = 0x02;
            sv[1].provider = "KPN";
            sv[1].name = "Betaal Radio";
            sv[1].freeCa = true;
            mux.putSection(0x0011, TsMux::sdt(tsid, onid, sv), ts);
            std::vector<std::pair<int, int> > l;
            l.push_back(std::make_pair(710, 1));
            l.push_back(std::make_pair(720, 42));
            mux.putSection(0x0010, nitWithLcns("Digitenne", tsid, onid, l), ts);
            mux.putSection(0x0012, TsMux::eitPf(710, tsid, onid, 0, now), ts);
            mux.putSection(0x0012, TsMux::eitPf(710, tsid, onid, 1, next), ts);
            mux.putSection(0x0014, TsMux::tot(now.start + 125 + static_cast<long long>(t), 60), ts);
        }
        // The sound 0.3 s ahead of its time; service 2's, scrambled.
        while (nextAudio < afr.size() && t0 + nextAudio * 2048 / 48000.0 <= t + 0.3) {
            const long long pts = P0 + 3840LL * static_cast<long long>(nextAudio);
            mux.putPes(apid, 0xc0, &afr[nextAudio][0], afr[nextAudio].size(), pts, -1, -1, ts);
            std::vector<std::uint8_t> s2;
            mux.putPes(apid2, 0xc0, &afr[nextAudio][0], afr[nextAudio].size(), pts, -1, -1, s2);
            for (std::size_t q = 0; q + 188 <= s2.size(); q += 188) s2[q + 3] = static_cast<std::uint8_t>(s2[q + 3] | 0x80);
            ts.insert(ts.end(), s2.begin(), s2.end());
            ++nextAudio;
        }
        // The picture 0.3 s ahead of its time too.  (The clip's pictures
        // are in decoding order: their PTS follow display order per group,
        // which x265's 12-picture clip keeps for the decoder to sort.)
        while (!aus.empty() && t0 + nextVideo * 0.04 <= t + 0.3) {
            const std::vector<std::uint8_t>& au = aus[nextVideo % aus.size()];
            mux.putPes(vpid, 0xe0, &au[0], au.size(), P0 + 3600LL * static_cast<long long>(nextVideo), -1, -1, ts);
            ++nextVideo;
        }
        if (!ts.empty()) tx.push(0, &ts[0], ts.size());
        tx.frame(sig);
    }
    sig.resize(sig.size() + 200000, Cf(0, 0));
    const double rf = 570e6;
    const std::vector<Cf> iq = t2Channel(sig, 24, 6884, -6884 / 570.0, 0, 21);
    std::unique_ptr<dec::Decoder> d = dec::makeDecoder(dec::Kind::Dvbt2);
    check(d && d->kind() == dec::Kind::Dvbt2 && d->wantsIq() && d->hasAudio() && d->hasVideo() &&
              std::string(dec::kindName(dec::Kind::Dvbt2)) == "DVBT2",
          "T2 TV: makeDecoder(Kind::Dvbt2)");
    if (!d) return;
    dec::Dvbt2Decoder* tv = dynamic_cast<dec::Dvbt2Decoder*>(d.get());
    tv->setWorkers(1);  // (inline: everything out by the end)
    std::string text;
    std::vector<float> sound;
    dec::Status st;  // (the status while the signal is there, not after it)
    dec::TvInfo live;
    int frames = 0, frameW = 0, frameH = 0;
    dec::Decoder::VideoFrame frame;
    for (std::size_t at = 0; at < iq.size(); at += 40000) {
        d->processIq(&iq[at], std::min<std::size_t>(40000, iq.size() - at), 64e6 / 7, rf, rf);
        d->takeAudio(sound);
        d->takeText(text);
        while (d->takeVideoFrame(frame, 0.1)) {
            ++frames;
            frameW = frame.width, frameH = frame.height;
            if (frame.rgb.size() != static_cast<std::size_t>(frame.width * frame.height * 3)) frameW = -1;
        }
        if (at + 400000 < iq.size()) {
            st = d->status();
            live = tv->tv();
        }
    }
    const dec::TvInfo info = tv->tv();
    char b[600];
    std::snprintf(b, sizeof b, "T2 TV: locked, %s (MER %.1f dB)", st.info.c_str(), st.snrDb);
    check(st.locked && st.snrDb > 18 && live.standard == "DVB-T2" && !live.signal.empty(), b);
    const std::vector<dec::Service> sv = d->services();
    check(sv.size() == 2 && sv[0].label == "1 NPO 1" && sv[0].selected && sv[1].label == "42 Betaal Radio" &&
              sv[1].detail.find("encrypted") != std::string::npos && info.serviceName == "NPO 1" && info.lcn == 1 && !info.encrypted &&
              info.network == "Digitenne",
          "T2 TV: services by channel number (" + (sv.empty() ? std::string() : sv[0].label + ", " + sv.back().label + ": " + sv.back().detail) +
              "), the free one chosen, network \"" + info.network + "\"");
    check(info.present.name == "NOS Journaal" && info.following.name == "Nieuwsuur" &&
              text.find("Now: NOS Journaal (12:00-13:00 UTC); next: Nieuwsuur at 13:00") != std::string::npos,
          "T2 TV: now / next from the EIT, and announced");
    check(info.clockValid && info.stationTime >= now.start + 125 && info.stationTime <= now.start + 130 + 4 && info.localOffsetMinutes == 60 &&
              st.timeValid,
          "T2 TV: the station's clock (TOT, UTC, local time 1 h ahead)");
    double e = 0;
    for (std::size_t i = 0; i < sound.size(); ++i) e += sound[i] * sound[i];
    const double secs = sound.size() / 2.0 / d->audioRate(), rms = sound.empty() ? 0 : std::sqrt(e / sound.size());
    std::snprintf(b, sizeof b, "T2 TV: %.2f s of sound (%s), RMS %.4f, %llu units, %llu errors", secs, info.audioFormat.c_str(), rms, info.audioUnits,
                  info.audioErrors);
    check(secs > 2.0 && secs < 2.2 && std::fabs(rms - 0.0607) < 0.003 && info.audioFormat == "HE-AAC v2 48 kHz" && info.audioErrors == 0, b);
    check(text.find("Playing NPO 1 (channel 1); picture HEVC") != std::string::npos && text.find("Service 42 Betaal Radio (radio), encrypted") != std::string::npos,
          "T2 TV: the log says what it plays and which service is encrypted");
    std::snprintf(b, sizeof b, "T2 TV: the HEVC picture: %d frames shown of %llu decoded (%dx%d, %s, %llu sent)", frames, info.pictures,
                  frameW, frameH, info.videoFormat.c_str(), static_cast<unsigned long long>(nextVideo));
    check(frames >= 20 && info.pictures >= 40 && frameW == 176 && frameH == 144 && info.videoFormat == "HEVC 176x144" &&
              info.concealedMbs == 0 && info.videoRefusal.empty(),
          b);
    check(d->selectService(720) && tv->tv().encrypted && !d->selectService(0x4321), "T2 TV: choosing the encrypted service says so; an unknown one refused");
    // A HackRF at 20 MS/s, the channel 5 MHz above the centre: the same
    // signal upsampled (windowed sinc, made in blocks) must lock and play.
    {
        const double fs = 64e6 / 7, hi = 20e6, off = 5e6 + 6884, center = rf - 5e6;
        const std::size_t total = static_cast<std::size_t>(std::min<double>(sig.size(), 2.3 * fs) * hi / fs);
        std::unique_ptr<dec::Decoder> d2 = dec::makeDecoder(dec::Kind::Dvbt2);
        dec::Dvbt2Decoder* tv2 = dynamic_cast<dec::Dvbt2Decoder*>(d2.get());
        tv2->setWorkers(1);
        std::mt19937 rng(23);
        std::normal_distribution<float> nd(0.f, 0.01f);
        std::vector<Cf> blk;
        std::vector<float> sound2;
        std::string text2;
        dec::Status st2;
        for (std::size_t at = 0; at < total; at += 50000) {
            const std::size_t n = std::min<std::size_t>(50000, total - at);
            blk.assign(n, Cf(0, 0));
            for (std::size_t m = 0; m < n; ++m) {
                const double t = (at + m) * fs / hi;
                const long i0 = static_cast<long>(t);
                const double fr = t - i0;
                Cf acc(0, 0);
                for (int j = -15; j <= 16; ++j) {
                    const long q = i0 + j;
                    if (q < 0 || q >= static_cast<long>(sig.size())) continue;
                    const double x = j - fr;
                    const double sn = std::fabs(x) < 1e-9 ? 1 : std::sin(3.14159265358979 * x) / (3.14159265358979 * x);
                    const double w = 0.42 + 0.5 * std::cos(3.14159265358979 * x / 17) + 0.08 * std::cos(2 * 3.14159265358979 * x / 17);
                    acc += sig[static_cast<std::size_t>(q)] * static_cast<float>(sn * w);
                }
                const double ph = std::fmod(2 * 3.14159265358979 * off * static_cast<double>(at + m) / hi, 2 * 3.14159265358979);
                blk[m] = acc * Cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) + Cf(nd(rng), nd(rng));
            }
            d2->processIq(&blk[0], n, hi, center, rf);
            d2->takeAudio(sound2);
            d2->takeText(text2);
            if (d2->status().locked) st2 = d2->status();
        }
        const double secs2 = sound2.size() / 2.0 / d2->audioRate();
        std::snprintf(b, sizeof b, "T2 TV at 20 MS/s (5 MHz off the centre): locked (MER %.1f dB), %s, %.2f s of sound", st2.snrDb,
                      tv2->tv().serviceName.c_str(), secs2);
        check(st2.locked && st2.snrDb > 18 && tv2->tv().serviceName == "NPO 1" && secs2 > 0.8, b);
    }
    // A computer too busy: the blocks come 1.5 s late (their timestamps,
    // as the radio's queue gives them).  The decoder throws blocks away
    // rather than falling further behind, says so, and once caught up is
    // back within two frames (the receiver restarts at the next P1).
    {
        std::unique_ptr<dec::Decoder> d4 = dec::makeDecoder(dec::Kind::Dvbt2);
        dec::Dvbt2Decoder* tv4 = dynamic_cast<dec::Dvbt2Decoder*>(d4.get());
        tv4->setWorkers(1);
        const double fs = 64e6 / 7, lateFrom = 1.0, lateTo = 1.4;
        std::string text4, busyRow;
        unsigned long long before = 0, during = 0;
        double back = -1, slowest = 0;
        for (std::size_t at = 0; at < iq.size(); at += 40000) {
            const std::size_t n = std::min<std::size_t>(40000, iq.size() - at);
            const double t = at / fs, secs = n / fs;
            const bool late = t >= lateFrom && t < lateTo;
            const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            d4->setTimestamp(now - secs - (late ? 1.5 : 0.0));
            const std::chrono::steady_clock::time_point c0 = std::chrono::steady_clock::now();
            d4->processIq(&iq[at], n, fs, rf, rf);
            if (late) slowest = std::max(slowest, std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count());
            d4->takeText(text4);
            const dec::TvInfo i4 = tv4->tv();
            if (t < lateFrom) before = i4.ts.packets;
            if (late) {
                during = i4.ts.packets;
                for (std::size_t i = 0; i < i4.signal.size(); ++i)
                    if (i4.signal[i].first == "Computer") busyRow = i4.signal[i].second;
            }
            if (t >= lateTo && back < 0 && i4.ts.packets > during) back = t + secs - lateTo;
        }
        // Caught up for long enough: one stage down per 3 s, back to none
        // (the picture again).  (Quiet blocks on time stand in for the signal.)
        std::vector<Cf> quiet(40000, Cf(0, 0));
        for (int k = 0; k < static_cast<int>(13 * fs / 40000); ++k) {
            const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            d4->setTimestamp(now - 40000 / fs);
            d4->processIq(&quiet[0], quiet.size(), fs, rf, rf);
            d4->takeText(text4);
        }
        bool stillBusy = false;
        const dec::TvInfo after = tv4->tv();
        for (std::size_t i = 0; i < after.signal.size(); ++i) stillBusy = stillBusy || after.signal[i].first == "Computer";
        std::snprintf(b, sizeof b,
                      "T2 TV: 1.5 s behind: blocks thrown away (%.1f ms the slowest, packets %llu -> %llu), said (\"%s\"), back %.0f ms after "
                      "(frames of %.0f ms), then all stages undone (%s)",
                      1000 * slowest, before, during, busyRow.c_str(), 1000 * back, 1000 * frameSec,
                      !stillBusy && text4.find("caught up") != std::string::npos ? "caught up" : "still shedding");
        check(before > 0 && busyRow.find("skipped") != std::string::npos && text4.find("too busy") != std::string::npos && back >= 0 &&
                  back <= 2 * frameSec + 0.03 && slowest < 0.004 && !stillBusy && text4.find("caught up") != std::string::npos,
              b);
    }
    // Too much gain (an antenna amplifier): the converter clips; the TV
    // says so and what to do.  The clean signal above said nothing.
    {
        bool cleanQuiet = true;
        for (std::size_t i = 0; i < live.signal.size(); ++i) cleanQuiet = cleanQuiet && live.signal[i].first != "Gain";
        std::unique_ptr<dec::Decoder> d3 = dec::makeDecoder(dec::Kind::Dvbt2);
        dec::Dvbt2Decoder* tv3 = dynamic_cast<dec::Dvbt2Decoder*>(d3.get());
        tv3->setWorkers(1);
        double pw = 0;
        for (std::size_t i = 0; i < sig.size(); ++i) pw += std::norm(sig[i]);
        const float gain = static_cast<float>(0.5 / std::sqrt(pw / std::max<std::size_t>(1, sig.size())));  // RMS half of full scale
        const std::size_t total = std::min<std::size_t>(sig.size(), static_cast<std::size_t>(1.3 * 64e6 / 7));
        std::vector<Cf> blk;
        std::string text3;
        for (std::size_t at = 0; at < total; at += 50000) {
            const std::size_t n = std::min<std::size_t>(50000, total - at);
            blk.resize(n);
            for (std::size_t m = 0; m < n; ++m) {
                const Cf v = sig[at + m] * gain;
                blk[m] = Cf(std::max(-1.f, std::min(127.f / 128, v.real())), std::max(-1.f, std::min(127.f / 128, v.imag())));
            }
            d3->processIq(&blk[0], n, 64e6 / 7, rf, rf);
            d3->takeText(text3);
        }
        const dec::TvInfo i3 = tv3->tv();
        std::string row;
        for (std::size_t i = 0; i < i3.signal.size(); ++i)
            if (i3.signal[i].first == "Gain") row = i3.signal[i].second;
        check(cleanQuiet && !row.empty() && text3.find("too strong") != std::string::npos,
              "T2 TV: a clipping converter said (Gain: \"" + row + "\"), the clean signal not");
    }
    std::vector<Cf> slow(10000);
    d->processIq(&slow[0], slow.size(), 2.4e6, rf, rf);
    check(d->status().info.find("about 9 MS/s") != std::string::npos, "T2 TV: 2.4 MS/s refused: \"" + d->status().info + "\"");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) {  // one part
        if (std::strcmp(argv[1], "h264") == 0) testH264();
        if (std::strcmp(argv[1], "hevc") == 0) testHevc();
        if (std::strcmp(argv[1], "latm") == 0) {
            testLatm();
            testLatmCut();
        }
        if (std::strcmp(argv[1], "tv") == 0) testTv();
        if (std::strcmp(argv[1], "t2") == 0) {
            testT2Fec();
            testT2Frame();
            testT2Si();
            testT2Chain();
            testT2Recovery();
            testT2Tv();
        }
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
    testHevc();
    testLatm();
    testLatmCut();
    testTv();
    testT2Fec();
    testT2Frame();
    testT2Si();
    testT2Chain();
    testT2Recovery();
    testT2Tv();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
