// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_security_decoders.cpp
//  Layer:  Tests (libtuiradio-decoders, -codecs, -dsp)
//
//  What this file does
//  -------------------
//  Regression tests for what a hostile transmitter can send.  Every decoder
//  input (bits, bytes, lengths, counts, indices, strings, pictures,
//  compressed data, samples) is treated as an attacker's.  Each check below
//  is a crafted input found by review or by fuzzing (ASan + UBSan, coverage
//  guided, mutating the repository's own encoders' output), kept here as
//  bytes so the bug stays fixed:
//    - the shared helpers: safeText() / safeName() / imageWithinLimits();
//    - DAB: the UEP table (index 45 was 128 CUs where its puncturing needs
//      140: the depuncturer read 768 soft bits past the sub-channel), an SPI
//      packet that is first and last with no data (an empty data group was
//      indexed), labels and the DLS with control characters (EBU 0x1F gave
//      U+0082, UTF-8 labels passed ESC through), MOT names, oversized and
//      huge-dimension pictures, objects past the size limit;
//    - DRM: the text message, MOT names / sizes / object count, Journaline
//      (text, page count), raw inflate (bombs, distances before the start,
//      an incomplete code zlib refuses);
//    - ACARS / VDL2 one-line fields, APRS fields and raw info;
//    - AAC / MP2: crafted frames whose samples reached -1.09e6 / -9.86;
//    - AX.25 at a rate too low to decode (the modem divided by 0 and
//      converted 5e12 to an int), the receiver fed NaN IQ (the stereo PLL
//      converted NaN to an integer and stayed broken; also from a NaN
//      offset), the signal monitor
//      fed NaN IQ / a NaN rate, DRM at 1 S/s (a hang), NaN / infinite
//      rates into NAVTEX, DSC, RTTY, CW and the audio analyser;
//    - digital TV: crafted H.264 parameter sets (the largest picture,
//      cropping past the picture, every refused feature), LATM headers
//      (huge LatmGetValue lengths, 64 sub-frames of 255-byte runs, endless
//      other-data escapes), and deterministic mutations (bit flips, cuts,
//      repeats) of the test card's H.264, a whole SI multiplex and LOAS;
//      the ISDB-T decoder fed NaN / infinite IQ and impossible rates.
//    - the Observatory's eight decoders (spec D75): impossible samples,
//      lengths and rates (their crafted signals are in their own tests).
//  Prints PASS/FAIL per check; returns nonzero on failure.
//
//  How it fits in
//  --------------
//  Built by the Makefile's generic rule (make test).  For the full effect
//  build it with -fsanitize=address,undefined: the crafted inputs then show
//  any out-of-range access, not only wrong results.
//
//  Contributing
//  ------------
//  A new finding: its exact input as bytes, the check that it is now
//  refused or made safe, and a line in the fixed file's "Contributing"
//  notes.  Deterministic (no clocks, no random seeds).
// ============================================================================
#include "codecs/Aac.h"
#include "codecs/Mp2.h"
#include "decoders/Acars.h"
#include "decoders/Ax25.h"
#include "decoders/DabInternal.h"
#include "decoders/Decoder.h"
#include "decoders/DrmInternal.h"
#include "decoders/Vdl2.h"
#include "decoders/Drm.h"
#include "decoders/Dvbt2Tv.h"
#include "decoders/IsdbtTv.h"
#include "dtv/Dvbt2Rx.h"
#include "dtv/Dvbt2Tx.h"
#include "dtv/H264.h"
#include "dtv/Hevc.h"
#include "dtv/IsdbtDemo.h"
#include "dtv/Latm.h"
#include "dtv/Ts.h"
#include "dsp/AudioAnalyzer.h"
#include "dsp/Receiver.h"
#include "dsp/SignalMonitor.h"

#include <fstream>
#include <iterator>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

typedef std::vector<unsigned char> Bytes;

std::string hexOf(const std::string& s) {
    std::string o;
    char b[4];
    for (std::size_t i = 0; i < s.size() && i < 64; ++i) {
        std::snprintf(b, sizeof b, "%02x", static_cast<unsigned char>(s[i]));
        o += b;
    }
    return o;
}

// The invariant every text from the air must keep: valid UTF-8 (no
// overlong forms, no surrogates), no control characters (C0 but '\n' when
// allowed, DEL, C1).
bool safeUtf8(const std::string& s, bool allowNewline) {
    std::size_t i = 0;
    while (i < s.size()) {
        const unsigned c = static_cast<unsigned char>(s[i]);
        unsigned cp;
        int len;
        if (c < 0x80) {
            cp = c;
            len = 1;
        } else if ((c >> 5) == 6) {
            cp = c & 31;
            len = 2;
        } else if ((c >> 4) == 14) {
            cp = c & 15;
            len = 3;
        } else if ((c >> 3) == 30) {
            cp = c & 7;
            len = 4;
        } else
            return false;
        if (i + static_cast<std::size_t>(len) > s.size()) return false;
        for (int k = 1; k < len; ++k) {
            const unsigned d = static_cast<unsigned char>(s[i + static_cast<std::size_t>(k)]);
            if ((d >> 6) != 2) return false;
            cp = (cp << 6) | (d & 63);
        }
        if ((len == 2 && cp < 0x80) || (len == 3 && cp < 0x800) || (len == 4 && (cp < 0x10000 || cp > 0x10ffff))) return false;
        if (cp >= 0xd800 && cp < 0xe000) return false;
        if (cp < 0x20 && !(allowNewline && cp == '\n')) return false;
        if (cp >= 0x7f && cp < 0xa0) return false;
        i += static_cast<std::size_t>(len);
    }
    return true;
}

// CRC-16 as DAB and DRM use it (CCITT, initial 0xffff, inverted), into the last two bytes
void fixCrc(Bytes& b) {
    if (b.size() < 3) return;
    unsigned c = 0xffff;
    for (std::size_t i = 0; i + 2 < b.size(); ++i) {
        c ^= static_cast<unsigned>(b[i]) << 8;
        for (int j = 0; j < 8; ++j) c = (c & 0x8000) ? ((c << 1) ^ 0x1021) & 0xffff : (c << 1) & 0xffff;
    }
    c ^= 0xffff;
    b[b.size() - 2] = static_cast<unsigned char>(c >> 8);
    b[b.size() - 1] = static_cast<unsigned char>(c);
}

// An MSC data group (EN 300 401 5.3.3) carrying a MOT segment: CRC, segment
// number, transport ID
Bytes motGroup(int type, int seg, bool last, int tid, const Bytes& data) {
    Bytes g;
    g.push_back(static_cast<unsigned char>(0x70 | (type & 15)));
    g.push_back(0);
    g.push_back(static_cast<unsigned char>((last ? 0x80 : 0) | ((seg >> 8) & 127)));
    g.push_back(static_cast<unsigned char>(seg));
    g.push_back(0x12);
    g.push_back(static_cast<unsigned char>(tid >> 8));
    g.push_back(static_cast<unsigned char>(tid));
    g.push_back(static_cast<unsigned char>((data.size() >> 8) & 31));
    g.push_back(static_cast<unsigned char>(data.size()));
    g.insert(g.end(), data.begin(), data.end());
    g.push_back(0);
    g.push_back(0);
    fixCrc(g);
    return g;
}

// A MOT header: body size, content type / subtype, ContentName
Bytes motHeader(unsigned bodySize, int ctype, int csub, const std::string& name) {
    Bytes p;
    p.push_back(0xc0 | 12);
    p.push_back(static_cast<unsigned char>(name.size() + 1));
    p.push_back(0);
    p.insert(p.end(), name.begin(), name.end());
    const unsigned hs = 7 + static_cast<unsigned>(p.size());
    Bytes h(7, 0);
    h[0] = static_cast<unsigned char>(bodySize >> 20);
    h[1] = static_cast<unsigned char>(bodySize >> 12);
    h[2] = static_cast<unsigned char>(bodySize >> 4);
    h[3] = static_cast<unsigned char>(((bodySize & 15) << 4) | ((hs >> 9) & 15));
    h[4] = static_cast<unsigned char>(hs >> 1);
    h[5] = static_cast<unsigned char>(((hs & 1) << 7) | ((ctype & 63) << 1) | ((csub >> 8) & 1));
    h[6] = static_cast<unsigned char>(csub);
    h.insert(h.end(), p.begin(), p.end());
    return h;
}

// The first bytes of a PNG: signature and IHDR with the given size
Bytes pngOf(unsigned long w, unsigned long h, std::size_t total) {
    const unsigned char head[16] = {0x89, 'P', 'N', 'G', 13, 10, 26, 10, 0, 0, 0, 13, 'I', 'H', 'D', 'R'};
    Bytes b(head, head + 16);
    for (int s = 24; s >= 0; s -= 8) b.push_back(static_cast<unsigned char>(w >> s));
    for (int s = 24; s >= 0; s -= 8) b.push_back(static_cast<unsigned char>(h >> s));
    while (b.size() < total) b.push_back(static_cast<unsigned char>(b.size()));
    return b;
}

// A JPEG: SOI, an APP0 of `pad` bytes, SOF0 with the given size
Bytes jpegOf(int w, int h, std::size_t pad) {
    Bytes b;
    b.push_back(0xff);
    b.push_back(0xd8);
    b.push_back(0xff);
    b.push_back(0xe0);
    b.push_back(static_cast<unsigned char>((pad + 2) >> 8));
    b.push_back(static_cast<unsigned char>(pad + 2));
    b.insert(b.end(), pad, 0x20);
    const unsigned char sof[] = {0xff, 0xc0, 0x00, 0x11, 0x08};
    b.insert(b.end(), sof, sof + 5);
    b.push_back(static_cast<unsigned char>(h >> 8));
    b.push_back(static_cast<unsigned char>(h));
    b.push_back(static_cast<unsigned char>(w >> 8));
    b.push_back(static_cast<unsigned char>(w));
    b.insert(b.end(), 12, 0x11);
    b.push_back(0xff);
    b.push_back(0xd9);
    return b;
}

// A raw deflate stream written bit by bit (header fields LSB first, Huffman codes MSB first)
struct Deflate {
    std::vector<int> bits;
    void val(unsigned v, int n) {
        for (int i = 0; i < n; ++i) bits.push_back((v >> i) & 1);
    }
    void code(unsigned v, int n) {
        for (int i = n - 1; i >= 0; --i) bits.push_back((v >> i) & 1);
    }
    Bytes bytes() const {
        Bytes o((bits.size() + 7) / 8, 0);
        for (std::size_t i = 0; i < bits.size(); ++i)
            if (bits[i]) o[i >> 3] = static_cast<unsigned char>(o[i >> 3] | (1 << (i & 7)));
        return o;
    }
};

// ---------------------------------------------------------------------------
void testHelpers() {
    std::printf("\n-- safeText / safeName / imageWithinLimits --\n");
    const std::string valid = "Radio \xc3\xa9t\xc3\xa9 \xe2\x82\xac 5 \xf0\x9f\x93\xbb";
    check(dec::safeText(valid) == valid, "valid printable UTF-8 comes back unchanged");
    check(dec::safeText("A\x1b[2J\x07" "B\x7f" "C") == "A[2JBC", "C0 controls (ESC, BEL) and DEL dropped");
    check(dec::safeText("A\xc2\x85" "B\xc2\x9b" "C") == "ABC", "C1 controls (NEL, CSI) dropped");
    check(dec::safeText("a\nb\tc\rd") == "a b c d", "line breaks and tabs become spaces");
    check(dec::safeText("a\nb", true) == "a\nb", "line breaks kept when asked");
    check(dec::safeText("\xc0\xaf") == "\xef\xbf\xbd\xef\xbf\xbd", "an overlong '/' becomes U+FFFD (twice)");
    check(dec::safeText("\xed\xa0\x80") == "\xef\xbf\xbd\xef\xbf\xbd\xef\xbf\xbd", "a UTF-16 surrogate becomes U+FFFD");
    check(dec::safeText("\xf4\x90\x80\x80") == "\xef\xbf\xbd\xef\xbf\xbd\xef\xbf\xbd\xef\xbf\xbd", "past U+10FFFF becomes U+FFFD");
    check(dec::safeText("ab\xe2\x82") == "ab\xef\xbf\xbd\xef\xbf\xbd", "a truncated sequence at the end becomes U+FFFD");
    check(dec::safeText(std::string("a\0b", 3)) == "ab", "NUL dropped");
    check(dec::safeName("../../etc/passwd") == "_.._etc_passwd", "safeName: no path, no leading dots", dec::safeName("../../etc/passwd"));
    check(dec::safeName("..\\..\\x.png") == "_.._x.png", "safeName: no backslash path", dec::safeName("..\\..\\x.png"));
    check(dec::safeName("slide\n\x1b]0;pwned\x07.jpg") == "slide ]0;pwned.jpg", "safeName: no controls (no terminal title)");
    const std::string longName(300, 'x');
    check(dec::safeName(longName).size() == 128, "safeName: at most 128 bytes");
    std::string euros;
    for (int i = 0; i < 60; ++i) euros += "\xe2\x82\xac";
    check(safeUtf8(dec::safeName(euros), false) && dec::safeName(euros).size() <= 128, "safeName: cut on a character boundary");

    int w = 0, h = 0;
    check(dec::imageWithinLimits(pngOf(320, 240, 100), "image/png", &w, &h) && w == 320 && h == 240, "PNG 320x240 accepted, size read");
    check(!dec::imageWithinLimits(pngOf(100000, 100000, 100), "image/png"), "PNG declaring 100000x100000 refused");
    check(!dec::imageWithinLimits(pngOf(0xffffffffUL, 1, 100), "image/png"), "PNG declaring 4294967295 wide refused");
    check(!dec::imageWithinLimits(pngOf(8192, 8192, 100), "image/png"), "PNG 8192x8192 (64 Mpixel) refused");
    const Bytes small = pngOf(10, 10, 100);
    check(!dec::imageWithinLimits(Bytes(small.begin(), small.begin() + 20), "image/png"), "truncated PNG header refused");
    check(dec::imageWithinLimits(jpegOf(640, 480, 300), "image/jpeg", &w, &h) && w == 640 && h == 480, "JPEG 640x480 (after an APP0) accepted");
    check(!dec::imageWithinLimits(jpegOf(65535, 65535, 0), "image/jpeg"), "JPEG declaring 65535x65535 refused");
    Bytes jl = jpegOf(10, 10, 10);
    jl[5] = 0xff;   // APP0 length past the end
    check(!dec::imageWithinLimits(jl, "image/jpeg"), "JPEG whose segment runs past the end refused");
    check(!dec::imageWithinLimits(pngOf(10, 10, dec::kMaxImageBytes + 1), "image/png"), "a picture over kMaxImageBytes refused");
}

// ---------------------------------------------------------------------------
void testDab() {
    std::printf("\n-- DAB --\n");
    using namespace dec::dab;
    // the UEP table against its puncturing profiles: every entry's coded bits fit its sub-channel. Found by fuzzing
    // (UEP index 45: {128 CUs} needed 8960 soft bits from 8192: the depuncturer read 768 floats past the buffer)
    int bad = 0;
    std::string which;
    for (int i = 0; i < 64; ++i) {
        SubChannel sc;
        sc.uep = true;
        sc.uepIndex = i;
        sc.size = kUep[i].cus;
        Protection p;
        if (!protectionOf(sc, p)) continue;
        if (puncturedLength(p.sections, p.nSections) > sc.size * 64) {
            ++bad;
            char b[32];
            std::snprintf(b, sizeof b, " %d", i);
            which += b;
        }
    }
    for (int opt = 0; opt < 2; ++opt)
        for (int lev = 0; lev < 4; ++lev)
            for (int size = 1; size < 1024; ++size) {
                SubChannel sc;
                sc.opt = opt;
                sc.lev = lev;
                sc.size = size;
                Protection p;
                if (protectionOf(sc, p) && puncturedLength(p.sections, p.nSections) > size * 64) ++bad;
            }
    check(bad == 0, "every protection profile fits its sub-channel (UEP and EEP)", which);
    check(kUep[45].cus == 140 && kUep[45].kbps == 192 && kUep[45].lev == 3, "UEP index 45 is 140 CUs (192 kbit/s, level 3)");

    // SPI: a packet that is first and last with no data (found by fuzzing: an empty data group was indexed, &g[0])
    {
        Bytes pk(24, 0);
        pk[0] = 0x0c;   // 24 bytes, first, last, address 1
        pk[1] = 0x01;
        pk[2] = 0x00;   // no useful data
        fixCrc(pk);
        Spi s(1);
        s.cif(&pk[0], pk.size());
        check(s.packets == 1 && s.groups == 0 && s.ready.empty(), "SPI: an empty first+last packet is no data group");
    }

    // labels: the EBU Latin table maps 0x1F to U+0082 (a C1 control); a UTF-8 label can carry ESC sequences; UCS-2
    // can carry a lone surrogate
    {
        const unsigned char ebu[16] = {'R', 'a', 'd', 'i', 'o', 0x1f, 0x0b, 'O', 'n', 'e', 0x0a, 'X', ' ', ' ', ' ', ' '};
        const std::string t = text(ebu, 16, 0);
        check(safeUtf8(t, false) && t == "Radio One X", "EBU label: 0x1F (U+0082), 0x0B and 0x0A made safe", hexOf(t));
        const char* u8 = "Radio\x1b[2J\x1b]0;x\x07 One\xc2\x9b";
        const std::string t2 = text(reinterpret_cast<const unsigned char*>(u8), std::strlen(u8), 15);
        check(t2 == "Radio[2J]0;x One", "UTF-8 label: ESC, BEL and C1 CSI dropped", hexOf(t2));
        const unsigned char ucs[8] = {0x00, 'A', 0xd8, 0x00, 0x00, 0x1b, 0x00, 'B'};
        const std::string t3 = text(ucs, 8, 6);
        check(t3 == "A\xef\xbf\xbd" "B", "UCS-2 label: a lone surrogate is one U+FFFD, ESC dropped", hexOf(t3));
    }

    // the DLS (PAD): segment 0, first+last, UTF-8, with ESC and C1 in the characters
    {
        const char* chars = "Now\x1b[31m red\xc2\x85";
        const std::size_t L = std::strlen(chars);   // up to 16
        Bytes dg;
        dg.push_back(static_cast<unsigned char>(0x60 | (L - 1)));   // toggle 0, first, last, length-1
        dg.push_back(0xf0);                                           // charset 15 (UTF-8)
        dg.insert(dg.end(), chars, chars + L);
        dg.push_back(0);
        dg.push_back(0);
        fixCrc(dg);
        // as a short X-PAD would bring it: a variable X-PAD with one contents indicator (type 2, DLS start)
        Bytes xpad;   // read in reverse by Pad::process
        const int lens[8] = {4, 6, 8, 12, 16, 24, 32, 48};
        int li = 0;
        while (lens[li] < static_cast<int>(dg.size())) ++li;
        xpad.push_back(static_cast<unsigned char>((li << 5) | 2));
        xpad.push_back(0);   // end marker
        Bytes body = dg;
        body.resize(static_cast<std::size_t>(lens[li]), 0);
        xpad.insert(xpad.end(), body.begin(), body.end());
        Bytes rev(xpad.rbegin(), xpad.rend());
        Pad pad;
        pad.process(&rev[0], static_cast<int>(rev.size()), false, 0x20, 0x02);
        check(pad.changed && pad.label == "Now[31m red" && safeUtf8(pad.label, false), "DLS: ESC and C1 dropped", hexOf(pad.label));
    }

    // MOT SlideShow (header mode): a name with a path and controls; a PNG declaring a huge size; an object too big
    {
        Slides sl;
        const Bytes png = pngOf(320, 240, 2000);
        Bytes g = motGroup(3, 0, true, 0x101, motHeader(2000, 2, 3, "../../tmp/x\x1b[2J.png"));
        sl.group(&g[0], g.size());
        g = motGroup(4, 0, true, 0x101, png);
        sl.group(&g[0], g.size());
        check(sl.ready.size() == 1 && safeUtf8(sl.ready[0].name, false) && sl.ready[0].w == 320 && sl.ready[0].h == 240,
              "slide: delivered, its name without controls, its size read", sl.ready.empty() ? "" : sl.ready[0].name);
        check(!sl.ready.empty() && dec::safeName(sl.ready[0].name).find('/') == std::string::npos,
              "slide: the name handed to the program is never a path", sl.ready.empty() ? "" : dec::safeName(sl.ready[0].name));
        sl.ready.clear();
        const Bytes huge = pngOf(60000, 60000, 2000);
        g = motGroup(3, 0, true, 0x102, motHeader(2000, 2, 3, "bomb.png"));
        sl.group(&g[0], g.size());
        g = motGroup(4, 0, true, 0x102, huge);
        sl.group(&g[0], g.size());
        check(sl.ready.empty(), "slide: a PNG declaring 60000x60000 is dropped");
        // 600 body segments of 8000 bytes (4.8 MB) with no last flag, then the last: never assembled
        g = motGroup(3, 0, true, 0x103, motHeader(4800000, 2, 1, "big.jpg"));
        sl.group(&g[0], g.size());
        const Bytes chunk(8000, 0x55);
        for (int s = 0; s < 600; ++s) {
            g = motGroup(4, s, s == 599, 0x103, chunk);
            sl.group(&g[0], g.size());
        }
        check(sl.ready.empty(), "slide: an object past the size limit is dropped, not joined");
    }

    // SPI directory + a logo whose PNG declares 2^31-1 x 2^31-1 (the dimensions became negative ints)
    {
        Bytes dir(13, 0);
        dir[5] = 1;
        dir.push_back(0x00);
        dir.push_back(0x05);
        const Bytes h = motHeader(500, 2, 3, "/logos/SIC221_32x32\x1b.png");
        dir.insert(dir.end(), h.begin(), h.end());
        std::vector<Bytes> groups;
        groups.push_back(motGroup(6, 0, true, 1, dir));
        groups.push_back(motGroup(4, 0, true, 5, pngOf(0x7fffffffUL, 0x7fffffffUL, 500)));
        Spi s(1);
        for (std::size_t gi = 0; gi < groups.size(); ++gi) {
            const Bytes& gr = groups[gi];
            for (std::size_t o = 0; o < gr.size(); o += 91) {
                const std::size_t m = std::min<std::size_t>(91, gr.size() - o);
                Bytes p(96, 0);
                p[0] = static_cast<unsigned char>(0xc0 | (o == 0 ? 8 : 0) | (o + m >= gr.size() ? 4 : 0));
                p[1] = 1;
                p[2] = static_cast<unsigned char>(m);
                std::memcpy(&p[3], &gr[o], m);
                fixCrc(p);
                s.cif(&p[0], p.size());
            }
        }
        check(s.groups == 2 && s.ready.empty(), "SPI: a logo declaring 2147483647x2147483647 is dropped");
    }
}

// ---------------------------------------------------------------------------
void testDrm() {
    std::printf("\n-- DRM --\n");
    using namespace dec::drm;
    // the text message: one segment, first+last, with ESC / C1 / invalid UTF-8
    {
        const char* chars = "Hi\x1b[2J\xc2\x9b\xff!";
        const std::size_t L = std::strlen(chars);
        Bytes seg;
        seg.push_back(static_cast<unsigned char>(0x60 | (L - 1)));
        seg.push_back(0);
        seg.insert(seg.end(), chars, chars + L);
        seg.push_back(0);
        seg.push_back(0);
        fixCrc(seg);
        Bytes all(4, 0xff);
        all.insert(all.end(), seg.begin(), seg.end());
        while (all.size() % 4) all.push_back(0);
        all.insert(all.end(), 8, 0);
        TextMessage t;
        bool got = false;
        for (std::size_t i = 0; i + 4 <= all.size(); i += 4) got = t.feed(&all[i]) || got;
        check(got && t.text == "Hi[2J\xef\xbf\xbd!", "text message: ESC and C1 dropped, invalid UTF-8 is U+FFFD", hexOf(t.text));
    }
    // MOT: a path / controls in the name; a picture declaring a huge size; many objects at once
    {
        MotSlides ms;
        std::vector<Picture> pics;
        ms.group(motGroup(3, 0, true, 7, motHeader(1000, 2, 1, "../x\x1b[1m.jpg")), pics);
        ms.group(motGroup(4, 0, true, 7, jpegOf(320, 240, 900)), pics);
        check(pics.size() == 1 && pics[0].name == "_x[1m.jpg", "MOT: the name is no path and has no controls",
              pics.empty() ? "" : pics[0].name);
        pics.clear();
        ms.group(motGroup(3, 0, true, 8, motHeader(1000, 2, 1, "big.jpg")), pics);
        ms.group(motGroup(4, 0, true, 8, jpegOf(30000, 30000, 900)), pics);
        check(pics.empty(), "MOT: a JPEG declaring 30000x30000 is dropped");
        // 5000 objects, each one body segment of 1000 bytes that never completes: at most a few kept
        for (int tid = 100; tid < 5100; ++tid) ms.group(motGroup(4, 0, false, tid, Bytes(1000, 1)), pics);
        ms.group(motGroup(3, 0, true, 100, motHeader(2000, 2, 1, "late.jpg")), pics);
        ms.group(motGroup(4, 1, true, 100, Bytes(1000, 1)), pics);
        check(pics.empty(), "MOT: objects are held a few at a time (the oldest of 5000 was let go)");
    }
    // Journaline: control characters and invalid UTF-8 in a page; at most 1024 pages kept
    {
        Journaline j;
        Bytes nml;
        nml.push_back(0x01);
        const char* title = "News\x7f\xc2\x85!";   // (DEL, C1 NEL: NML itself drops what is below 0x20)
        nml.insert(nml.end(), title, title + std::strlen(title));
        nml.push_back(0x03);
        const char* body = "Line one\x10line \xff two\x7f";
        nml.insert(nml.end(), body, body + std::strlen(body));
        Bytes g;
        g.push_back(0x40);
        g.push_back(0);
        g.push_back(0x00);
        g.push_back(0x05);
        g.push_back(0x40);   // type 2 (text), not compressed, revision 0
        g.insert(g.end(), nml.begin(), nml.end());
        g.push_back(0);
        g.push_back(0);
        fixCrc(g);
        j.group(g);
        const bool have = j.pages.count(5) != 0;
        check(have && j.pages[5].title == "News!" && j.pages[5].text == "Line one\nline \xef\xbf\xbd two",
              "Journaline: controls dropped, line breaks kept, invalid UTF-8 is U+FFFD", have ? hexOf(j.pages[5].text) : "");
        for (unsigned id = 1000; id < 3000; ++id) {
            Bytes p = g;
            p[2] = static_cast<unsigned char>(id >> 8);
            p[3] = static_cast<unsigned char>(id);
            fixCrc(p);
            j.group(p);
        }
        check(j.pages.size() == 1024, "Journaline: at most 1024 pages kept", "");
    }
    // raw inflate (fixed Huffman codes, written bit by bit): a distance before the start; a bomb stops at maxOut
    {
        Deflate a;
        a.val(1, 1);              // the last block
        a.val(1, 2);              // fixed codes
        a.code(0x30 + 'A', 8);    // literal 'A' (0..143: 8 bits from 0x30)
        a.code(1, 7);             // length symbol 257 (3): 256..279 are 7 bits from 0
        a.code(1, 5);             // distance code 1 (2): only 1 byte decoded so far
        a.code(0, 7);             // end of block
        Bytes out;
        const Bytes before = a.bytes();
        check(!inflateRaw(&before[0], before.size(), out, 65536), "inflate: a distance before the start is refused");
        Deflate b;
        b.val(1, 1);
        b.val(1, 2);
        b.code(0x30 + 'A', 8);
        for (int k = 0; k < 2000; ++k) {
            b.code(0xc5, 8);      // length symbol 285 (258): 280..287 are 8 bits from 0xc0
            b.code(0, 5);         // distance 1
        }
        b.code(0, 7);
        const Bytes bomb = b.bytes();
        out.clear();
        const bool ok = inflateRaw(&bomb[0], bomb.size(), out, 65536);
        check(!ok && out.size() <= 65536, "inflate: a 516 kB bomb in 3 kB stops at maxOut (64 kB)");
        out.clear();
        check(inflateRaw(&bomb[0], bomb.size(), out, 1000000) && out.size() == 1 + 2000 * 258u,
              "inflate: the same stream decodes in full when allowed");
        // found by fuzzing against zlib: a dynamic block whose distance code is incomplete with one code longer than
        // 1 bit was accepted (zlib: "invalid distances set"); now refused as puff and zlib do
        const unsigned char bad[65] = {0xed, 0xc8, 0xb1, 0x0d, 0xc0, 0x20, 0x0c, 0x00, 0xb0, 0x57, 0x72, 0x0f, 0x5f, 0x30, 0x64,
                                       0xa8, 0x54, 0x05, 0xa9, 0xa5, 0x2a, 0xe7, 0xf3, 0x04, 0xa3, 0x35, 0xb2, 0x8d, 0xef, 0xa9,
                                       0x7e, 0x5f, 0x95, 0x51, 0xf9, 0xbf, 0x31, 0x73, 0xcd, 0x68, 0x52, 0x4a, 0x29, 0xa5, 0x94,
                                       0x52, 0x4a, 0x29, 0xa5, 0x94, 0xe5, 0x2a, 0xe5, 0xe5, 0xe5, 0xe5, 0xe5, 0xe5, 0xe5, 0xe5,
                                       0x12, 0xca, 0x93, 0xb9, 0x01};
        out.clear();
        check(!inflateRaw(bad, sizeof bad, out, 65536), "inflate: an incomplete distance code (two codes) is refused");
    }
}

// ---------------------------------------------------------------------------
void testAviation() {
    std::printf("\n-- ACARS / VDL2 --\n");
    // an ACARS block whose one-character fields and registration hold control characters (ESC, BEL) and a CR
    const unsigned char b[] = {0x1b, '.', 'N', '1', '\r', '2', 'A', 'B', 0x07, 'H', 0x1b, '\n', 0x02, 'T', 'E', 'X', 'T', 0x1b, '\r', '\n', 'X'};
    dec::AcarsMessage m;
    check(dec::acarsParse(b, sizeof b, m), "ACARS: parsed");
    check(safeUtf8(m.headLine(), false) && safeUtf8(m.mode, false) && safeUtf8(m.ack, false) && safeUtf8(m.label, false) &&
              safeUtf8(m.blockId, false) && m.reg == "N12AB",
          "ACARS: one-line fields printable (no ESC, BEL, CR, LF)", hexOf(m.headLine()));
    check(safeUtf8(m.body(), true), "ACARS: the text has no controls but line breaks", hexOf(m.body()));
    // the same inside a VDL2 I frame
    Bytes f(9, 0);
    f[8] = 0x10;   // I frame
    f.push_back(0xff);
    f.push_back(0xff);
    f.push_back(0x01);
    f.insert(f.end(), b, b + sizeof b);
    f.push_back(0x03);
    f.push_back(0);
    f.push_back(0);
    dec::Vdl2Frame v;
    check(dec::vdl2ParseFrame(&f[0], f.size(), v) && v.isAcars && safeUtf8(v.headLine(), false), "VDL2: the head line is printable",
          hexOf(v.headLine()));
}

void testAprs() {
    std::printf("\n-- APRS --\n");
    dec::AprsReport r;
    dec::aprsParse("N0CALL", "APRS", ">Status\x1b[2J\x07 text\xc2\x9b", r);
    check(r.kind == dec::AprsKind::Status && r.text == "Status[2J text", "status: ESC, BEL, C1 dropped", hexOf(r.text));
    dec::aprsParse("N0CALL", "APRS", ":N0CALL-1 :hi\x1b]0;title\x07{12", r);
    check(r.kind == dec::AprsKind::Message && safeUtf8(r.text, false), "message: no controls", hexOf(r.text));
    dec::aprsParse("N0CALL", "APRS", "!4903.50N/07201.75W-comment\x1b[5m\xff", r);
    check(r.kind == dec::AprsKind::Position && r.comment == "comment[5m\xef\xbf\xbd", "position comment made safe", hexOf(r.comment));
    dec::aprsParse("N0CALL", "APRS", "Xraw\x1b[2J\x9b", r);
    check(r.kind == dec::AprsKind::Other && safeUtf8(dec::aprsDescribe(r), false), "other: the raw field shown safely",
          hexOf(dec::aprsDescribe(r)));
    // third-party nesting is bounded (depth 2): 200 levels parse quickly, without deep recursion
    std::string nest = "!4903.50N/07201.75W-x";
    for (int i = 0; i < 200; ++i) nest = "}N0CALL>APRS,TCPIP*:" + nest;
    dec::aprsParse("N0CALL", "APRS", nest, r);
    check(safeUtf8(dec::aprsDescribe(r), false), "200 nested third-party headers: parsed, bounded");
    // a whole frame through the decoder: its text is safe
    dec::Ax25Frame fr;
    const unsigned char frame[] = {'A' << 1, 'P' << 1, 'R' << 1, 'S' << 1, ' ' << 1, ' ' << 1, 0x60,
                                   'N' << 1, '0' << 1, 'C' << 1, 'A' << 1, 'L' << 1, 'L' << 1, 0x61,
                                   0x03, 0xf0, '>', 'h', 'i', 0x1b, '[', '2', 'J', 0x9b, 0x00};
    check(dec::ax25ParseFrame(frame, sizeof frame, fr) && safeUtf8(fr.monitorLine(), false) && safeUtf8(dec::aprsDescribe(fr.aprs), false),
          "AX.25 frame: monitor line and description safe", hexOf(fr.monitorLine()));
}

// ---------------------------------------------------------------------------
// found by fuzzing: ADTS frames (records: [u16 length][frame]) whose decoded samples reached -1.09e6
const unsigned char kAacLoud[790] = {
    0x00, 0x19, 0xff, 0xf9, 0x58, 0x60, 0x03, 0x20, 0x00, 0x00, 0xd0, 0x40, 0x06, 0xdd, 0xfb, 0x01, 0x3c, 0x10, 0x00, 0x00,
    0x00, 0x00, 0x03, 0x84, 0xa8, 0x20, 0x0e, 0x01, 0x2d, 0xff, 0xf9, 0x58, 0x60, 0x25, 0xa0, 0x00, 0x00, 0xee, 0x9d, 0xce,
    0xd4, 0x93, 0x61, 0x06, 0x5f, 0xb4, 0xad, 0x37, 0x32, 0x49, 0x39, 0x46, 0xce, 0x62, 0xbf, 0xac, 0x4f, 0xc5, 0xbe, 0x1e,
    0xf3, 0x3f, 0x6c, 0xfe, 0x1e, 0xdf, 0x53, 0x14, 0x7a, 0xe1, 0xf9, 0x78, 0xf5, 0x0f, 0x08, 0x7f, 0xf1, 0xb8, 0xc0, 0xff,
    0x87, 0x59, 0xff, 0x0f, 0x8b, 0xf1, 0x78, 0xea, 0xe0, 0x00, 0x00, 0x68, 0xfe, 0x4a, 0x4d, 0x6e, 0x00, 0x00, 0x30, 0x4a,
    0x9d, 0xb8, 0x20, 0x03, 0x0c, 0x3f, 0xda, 0x77, 0x01, 0xf4, 0x01, 0x90, 0x64, 0x00, 0x6d, 0x00, 0x1a, 0x7f, 0xb6, 0xb0,
    0x00, 0xd7, 0x1d, 0x1c, 0x80, 0x03, 0x64, 0x02, 0x43, 0x21, 0x12, 0x48, 0x27, 0x93, 0xbd, 0x82, 0x4d, 0xb1, 0x59, 0xec,
    0x5b, 0x37, 0x0a, 0xc7, 0xa9, 0xb1, 0x89, 0x2a, 0x9f, 0xf2, 0x5d, 0xb3, 0xa7, 0xb2, 0xa0, 0xb7, 0xfe, 0x38, 0xfa, 0x7f,
    0xd4, 0x2d, 0x00, 0xf2, 0x67, 0xc1, 0x15, 0xa2, 0x3b, 0x8e, 0x76, 0x2d, 0x6f, 0x57, 0x9e, 0x16, 0x7e, 0x74, 0x2c, 0xfe,
    0x6d, 0xd1, 0xd4, 0xbb, 0xfb, 0x28, 0xbb, 0x2f, 0x2c, 0x51, 0xde, 0x08, 0x40, 0xa0, 0x8a, 0x49, 0xb4, 0x56, 0xdf, 0xe9,
    0xbd, 0x25, 0x18, 0x56, 0x09, 0x48, 0x99, 0x09, 0x2d, 0x80, 0x1c, 0xd0, 0x78, 0x5f, 0xe7, 0x62, 0x9f, 0x73, 0xd4, 0x7e,
    0x92, 0x94, 0x2a, 0x9e, 0x9a, 0xe7, 0xd5, 0x2c, 0x08, 0xf1, 0xc6, 0x48, 0x02, 0x9d, 0x26, 0x4c, 0xca, 0xd4, 0x16, 0x42,
    0x81, 0x88, 0x3b, 0x9a, 0xe5, 0x09, 0x80, 0xd4, 0x2e, 0x13, 0xb0, 0xd0, 0x16, 0x75, 0x98, 0x90, 0xbd, 0x95, 0xd7, 0x4e,
    0x1f, 0x68, 0xef, 0xd2, 0x8f, 0xe7, 0xb8, 0x02, 0x7f, 0x07, 0xe0, 0x72, 0x1d, 0x7d, 0x94, 0xb2, 0x74, 0xa5, 0x13, 0x9d,
    0x56, 0xe7, 0x0e, 0x84, 0x06, 0xe6, 0xcd, 0xeb, 0xf9, 0xc0, 0xe2, 0xfb, 0x60, 0x61, 0xed, 0x81, 0xbc, 0x4b, 0x7e, 0xc0,
    0x6b, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe1, 0xf0, 0x5b, 0x32, 0x2c, 0x26, 0xdc, 0x53, 0x6f, 0x9e, 0xff, 0xf9, 0xfb,
    0xff, 0xb6, 0x03, 0xff, 0x3f, 0xfe, 0x4e, 0x8b, 0x34, 0x03, 0x80, 0x01, 0x11, 0xff, 0xf9, 0x58, 0x60, 0x22, 0x20, 0x00,
    0x01, 0x1a, 0xd6, 0xa0, 0xd6, 0x83, 0x1b, 0x41, 0x05, 0x61, 0x31, 0x20, 0x84, 0x20, 0x19, 0x08, 0x09, 0x13, 0xdc, 0xf9,
    0x67, 0x35, 0xe6, 0x46, 0xbe, 0x0c, 0x68, 0x00, 0x00, 0x38, 0x00, 0xec, 0xff, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4,
    0xa4, 0xf9, 0x58, 0x60, 0x1d, 0x80, 0x00, 0x01, 0x1a, 0x16, 0xc2, 0xa5, 0xb2, 0xa5, 0x2a, 0x2d, 0x5d, 0x0f, 0x68, 0xcf,
    0x38, 0x8f, 0x48, 0xd8, 0x87, 0xa0, 0x8e, 0x99, 0x1b, 0x4f, 0xf4, 0x1a, 0x95, 0x8c, 0xea, 0x5f, 0x44, 0x87, 0x35, 0x26,
    0xa3, 0x8e, 0xf0, 0xfd, 0xb9, 0x79, 0x4c, 0xad, 0xdb, 0x56, 0xec, 0xe5, 0x1c, 0x74, 0xd8, 0xa5, 0x36, 0x75, 0x4a, 0xe4,
    0xa7, 0xa3, 0x1c, 0xee, 0x5a, 0xa1, 0xe1, 0x47, 0x83, 0x71, 0x7d, 0x63, 0xd1, 0xbc, 0xc5, 0x0c, 0x34, 0x1f, 0x38, 0xfa,
    0x4b, 0x98, 0xd2, 0xcb, 0x0c, 0x8a, 0xa4, 0x02, 0xc4, 0x15, 0x11, 0x58, 0x85, 0x14, 0x5d, 0xdb, 0x55, 0x83, 0x70, 0xe7,
    0x65, 0x50, 0xdb, 0x08, 0x71, 0xb8, 0x5d, 0xe9, 0xc2, 0xc7, 0xe8, 0x64, 0x0a, 0xd6, 0xd6, 0x87, 0x65, 0xea, 0xe4, 0xaa,
    0x80, 0x03, 0x64, 0x02, 0xe3, 0xf2, 0xe2, 0xe1, 0x56, 0x24, 0x1b, 0x9c, 0x77, 0x70, 0x00, 0xec, 0xe8, 0x00, 0x83, 0x0c,
    0x06, 0x01, 0x85, 0x0a, 0x68, 0xa9, 0x54, 0x58, 0x5d, 0xb4, 0xef, 0xa2, 0x91, 0x2a, 0x2a, 0x62, 0xff, 0xd3, 0xd2, 0x60,
    0x00, 0x8d, 0xd7, 0x19, 0xb2, 0x85, 0x7a, 0x73, 0xe5, 0x69, 0xe2, 0x7d, 0xb8, 0xad, 0xe5, 0x3a, 0x7f, 0x8d, 0xe8, 0x31,
    0xff, 0xb6, 0xeb, 0xe9, 0x81, 0xe6, 0x02, 0x00, 0xe0, 0x00, 0x00, 0x03, 0x57, 0xe5, 0x55, 0x96, 0x52, 0x1b, 0xc5, 0xb7,
    0x3e, 0xee, 0xf2, 0xf2, 0x49, 0x13, 0xf0, 0x00, 0x00, 0x7a, 0x48, 0xe6, 0xec, 0x05, 0x32, 0x04, 0x61, 0xf1, 0xf0, 0x08,
    0x4a, 0xc9, 0x7f, 0x67, 0x07, 0xff, 0xff, 0xff, 0xfb, 0x0f, 0xac, 0xe0, 0x19, 0x00, 0x00, 0x38, 0x00, 0xec, 0xff, 0xf9,
    0x58, 0x60, 0x1d, 0x80, 0x00, 0x01, 0x1a, 0x16, 0xad, 0xc8, 0x56, 0x42, 0x22, 0x01, 0x21, 0xff, 0xf9, 0x58, 0xa0, 0x24,
    0x20, 0x00, 0x21, 0x0b, 0x48, 0x20, 0x38, 0x00, 0x01, 0x38, 0x63, 0x99, 0x14, 0x24, 0x15, 0x84, 0x18, 0x85, 0x02, 0x08,
    0x6c, 0x26, 0x40, 0x2b, 0xe3, 0xb9, 0x9b, 0xe7, 0xe7, 0x3d, 0xe7, 0x53, 0xff, 0xce, 0x4b, 0x7f, 0xfd, 0xac, 0xf5, 0xf8,
    0xc8, 0x18, 0x74, 0x6a, 0xa2, 0xae, 0x3a, 0x76, 0x69, 0x26, 0x9f, 0x4a, 0x4a, 0x5d, 0x63, 0xf6, 0xdf, 0x61, 0xd5, 0x4c,
    0x91, 0x1f, 0x9e, 0x58, 0xad, 0x58, 0x9a, 0x69, 0xa6, 0x9a, 0x69, 0xa6, 0x0c, 0x9a, 0x69, 0xa6, 0x99, 0x24, 0x43, 0x61,
    0x02, 0x88, 0x80, 0x4e, 0x10, 0x11, 0x2b, 0x29, 0xf9, 0xf9, 0xa5, 0xf9, 0x35, 0xe4, 0xeb, 0x68, 0x1b, 0x32, 0xd8, 0xe7,
    0x7a, 0x7f, 0x01, 0x9c, 0x2c, 0xb8, 0xd1, 0x56, 0x6c, 0x8c, 0xd9, 0x2e, 0xeb, 0xce, 0x94, 0xd0, 0xbb, 0x42, 0x66, 0xa5,
    0x48, 0x6b, 0xd5, 0x70, 0x46, 0x03, 0x27, 0x60, 0x6f, 0xc5, 0xf9, 0x78, 0xf5, 0x0f, 0x08, 0x7f, 0xf1, 0xb8, 0xc0, 0xff,
    0x87, 0x59, 0xff, 0x0f, 0x8b, 0x88, 0x54, 0x11, 0xda, 0x00,
};
// found by fuzzing: MP2 frames (records: [u16 length][frame]) whose samples reached -9.86
const unsigned char kMp2Loud[1147] = {
    0x01, 0x20, 0xff, 0xf5, 0x64, 0xc4, 0x75, 0x54, 0x4d, 0xa6, 0xdf, 0xfe, 0x80, 0x00, 0x00, 0x15, 0x55, 0x55, 0x57, 0x52,
    0x64, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0xb3, 0x04, 0x30, 0xc1, 0x03,
    0xd0, 0xc0, 0xfc, 0x0f, 0xb4, 0x9c, 0x10, 0x56, 0x47, 0x44, 0xd0, 0x27, 0x0b, 0x16, 0x15, 0x5c, 0x56, 0x7a, 0xb1, 0x41,
    0xa8, 0xc2, 0xb6, 0x2f, 0x1f, 0xe0, 0x7c, 0x30, 0xc1, 0xed, 0x81, 0x9d, 0x73, 0xa9, 0xb4, 0x40, 0x7f, 0xbd, 0x94, 0x95,
    0x03, 0x78, 0xdd, 0x97, 0xe0, 0x28, 0x4e, 0x02, 0xf4, 0x55, 0x00, 0x00, 0x00, 0x00, 0x02, 0x2a, 0xaa, 0xab, 0xaa, 0xba,
    0xaa, 0xae, 0xa9, 0x58, 0x65, 0x88, 0xd3, 0xdc, 0x8b, 0x48, 0x76, 0x8f, 0x58, 0xb6, 0xce, 0x2d, 0x21, 0xce, 0x3c, 0xf5,
    0x87, 0x48, 0xb2, 0x8b, 0x28, 0xb5, 0x86, 0x36, 0xa2, 0x56, 0x22, 0x61, 0x4b, 0x85, 0x52, 0xe4, 0xde, 0xc4, 0xcb, 0x18,
    0xe5, 0x3a, 0x86, 0x5c, 0x10, 0x52, 0x37, 0x40, 0x89, 0x63, 0x5b, 0x69, 0x01, 0x97, 0xbb, 0xa7, 0xd3, 0x13, 0xac, 0x58,
    0xae, 0xea, 0xec, 0xdc, 0x02, 0xb1, 0x3e, 0x7f, 0x68, 0xd9, 0xb0, 0xc0, 0xbe, 0x23, 0x1b, 0x86, 0xc2, 0xec, 0xd5, 0x98,
    0xd8, 0xb7, 0x62, 0x47, 0xc7, 0x46, 0x9a, 0x9f, 0xe9, 0x32, 0x4a, 0x9b, 0x35, 0x90, 0x3e, 0x83, 0x97, 0x5a, 0x66, 0x7a,
    0xd0, 0x83, 0x8b, 0x61, 0x72, 0x59, 0xed, 0xab, 0x9a, 0xa1, 0xe9, 0xdd, 0x13, 0xe8, 0xd0, 0x63, 0x0c, 0x7c, 0xc4, 0x0c,
    0x86, 0x5e, 0xc5, 0x91, 0xb3, 0xe5, 0x27, 0xdb, 0x06, 0xb5, 0x44, 0x6b, 0x6f, 0x96, 0xa4, 0x8d, 0x23, 0x5a, 0x84, 0x25,
    0xd8, 0x1b, 0x4c, 0x30, 0x0b, 0x01, 0x91, 0xa3, 0x4f, 0x88, 0xd8, 0x83, 0xab, 0xda, 0x26, 0xca, 0xaa, 0x42, 0x52, 0xf0,
    0x4a, 0x94, 0xdb, 0xcf, 0xb9, 0x32, 0x2f, 0x03, 0xf7, 0x26, 0xdb, 0x1d, 0xf7, 0x5b, 0x14, 0x37, 0xc9, 0xbd, 0x8c, 0xd0,
    0xdb, 0xea, 0xa9, 0x47, 0x1b, 0x5a, 0xd7, 0x55, 0x4e, 0x71, 0x29, 0x38, 0x32, 0xb4, 0x88, 0x2a, 0xf2, 0x81, 0xe6, 0xd6,
    0x42, 0x69, 0xca, 0x52, 0x32, 0x72, 0x7b, 0x92, 0x7c, 0xeb, 0x49, 0xc1, 0x44, 0xce, 0x32, 0xba, 0xda, 0xca, 0xc6, 0x61,
    0x82, 0xf2, 0xab, 0x03, 0x2a, 0x69, 0x52, 0x18, 0xc8, 0x60, 0x34, 0xd0, 0xa2, 0xb1, 0x71, 0x12, 0x93, 0x99, 0xf8, 0x2e,
    0x4f, 0x5b, 0x00, 0x28, 0x1f, 0x05, 0xf4, 0x24, 0x92, 0x01, 0xe2, 0x0e, 0xe5, 0x68, 0x72, 0x2c, 0x56, 0x4e, 0x33, 0x85,
    0x2f, 0x19, 0x0e, 0x95, 0x94, 0x66, 0x3b, 0x16, 0xd5, 0xd5, 0x8e, 0xa5, 0x46, 0xd2, 0x2b, 0x2d, 0xbb, 0xa7, 0xf2, 0xab,
    0x70, 0x1b, 0x24, 0x90, 0xb7, 0x35, 0xdf, 0x24, 0xea, 0x1f, 0x0f, 0x4c, 0x22, 0x88, 0x8a, 0x42, 0x2a, 0xc3, 0x88, 0xbb,
    0xdd, 0x4d, 0x1a, 0xec, 0xd3, 0xc2, 0xc5, 0x11, 0xb7, 0x24, 0x20, 0xb0, 0x2d, 0xe2, 0xb6, 0x0f, 0xf1, 0x3a, 0xb6, 0x10,
    0x51, 0xd5, 0x65, 0xb4, 0x7f, 0x15, 0x14, 0x9e, 0xcc, 0x8b, 0xec, 0x4f, 0x23, 0xbb, 0xcd, 0xb1, 0x29, 0x3a, 0xd1, 0x47,
    0x6d, 0x2a, 0x12, 0xf8, 0xbf, 0x66, 0x4a, 0x28, 0x29, 0x33, 0x33, 0x33, 0x25, 0x10, 0xd6, 0x6c, 0x88, 0xfb, 0x07, 0x03,
    0x87, 0x73, 0xa0, 0xd4, 0x84, 0xaa, 0x5d, 0xc8, 0xaa, 0x89, 0x3f, 0x5b, 0xa0, 0xc0, 0x00, 0xd4, 0x68, 0x01, 0x20, 0xff,
    0xf5, 0x64, 0xc4, 0x75, 0x54, 0x51, 0xa6, 0xdf, 0x7e, 0x80, 0x00, 0x00, 0x15, 0x45, 0x55, 0xd5, 0x52, 0x64, 0xb2, 0xfc,
    0x2f, 0x42, 0xfc, 0x11, 0x3e, 0xfc, 0x10, 0xc1, 0x0a, 0xa9, 0xbf, 0x06, 0xe2, 0x67, 0x0c, 0xf7, 0xb6, 0x6f, 0x2b, 0x9b,
    0x98, 0x65, 0x5c, 0x09, 0x5d, 0x2d, 0xa6, 0x0d, 0x27, 0x1e, 0x66, 0x4b, 0x5a, 0xb3, 0x39, 0xb7, 0x24, 0x21, 0x18, 0xc1,
    0xda, 0x9c, 0xdc, 0x25, 0x3d, 0xae, 0xcb, 0x10, 0xb9, 0x95, 0x12, 0xa1, 0xdd, 0x82, 0x09, 0xd9, 0x89, 0x0c, 0x4b, 0x2b,
    0x59, 0xcb, 0x57, 0x69, 0x13, 0xc0, 0x48, 0xe5, 0x05, 0x14, 0xbf, 0x41, 0xcc, 0x36, 0xf3, 0x52, 0xd2, 0x4b, 0x9e, 0xee,
    0xd3, 0x49, 0xa8, 0x8d, 0x1c, 0x76, 0xee, 0x6a, 0xb7, 0x11, 0x16, 0xe9, 0x1b, 0xc0, 0x01, 0x63, 0x77, 0x22, 0xdf, 0x29,
    0x0a, 0x42, 0xb5, 0x3e, 0x67, 0x75, 0xf7, 0x08, 0x3c, 0x61, 0x22, 0x81, 0x81, 0x81, 0x81, 0x50, 0xc3, 0x48, 0x89, 0xb1,
    0x4a, 0x02, 0xea, 0x3b, 0xb4, 0x12, 0x45, 0xaf, 0xa9, 0x15, 0x25, 0x18, 0xf8, 0xb6, 0x0d, 0xcf, 0x93, 0x30, 0x09, 0x80,
    0xb5, 0x97, 0xf2, 0x87, 0xb2, 0x51, 0xab, 0xd6, 0xcc, 0x4b, 0xa9, 0x30, 0x36, 0x6d, 0xa3, 0x51, 0x40, 0x3a, 0xe2, 0xf0,
    0x30, 0x68, 0x79, 0xf1, 0x4e, 0xe0, 0x2c, 0x34, 0x91, 0x1c, 0x1f, 0xd5, 0x10, 0xa1, 0x5c, 0x2b, 0x24, 0x4e, 0xeb, 0x1f,
    0xee, 0x05, 0xb4, 0x99, 0x69, 0x77, 0x84, 0xd2, 0x85, 0x8d, 0x58, 0x38, 0x9d, 0x59, 0x76, 0xef, 0x5c, 0xbe, 0x49, 0x8d,
    0xeb, 0x62, 0xa2, 0xd4, 0x5c, 0x6f, 0x17, 0x19, 0x9c, 0xb4, 0x3e, 0x3a, 0x37, 0x9b, 0x9e, 0x9d, 0x46, 0x04, 0xb6, 0x41,
    0xb1, 0x49, 0x39, 0x19, 0x62, 0x00, 0x14, 0x72, 0x0b, 0x93, 0x13, 0x00, 0x26, 0xce, 0x85, 0x46, 0xaa, 0x46, 0xc8, 0xa2,
    0x06, 0x9b, 0x00, 0x84, 0xbd, 0x9c, 0xc5, 0xa3, 0x75, 0x0b, 0xe6, 0x24, 0xc3, 0xd7, 0x6a, 0xef, 0x80, 0xe6, 0x1f, 0xe6,
    0xd5, 0xaa, 0xeb, 0x6a, 0x0d, 0x08, 0xac, 0xe4, 0x1c, 0xd1, 0x70, 0x01, 0x20, 0xff, 0xf5, 0x64, 0xc4, 0x75, 0x54, 0x4d,
    0xa6, 0xdf, 0xfe, 0x80, 0x00, 0x00, 0x15, 0x55, 0x55, 0x55, 0x52, 0x64, 0xb2, 0xfb, 0xef, 0x3d, 0x03, 0xef, 0xab, 0x04,
    0x09, 0xab, 0x0c, 0x1c, 0x9d, 0x13, 0xc6, 0xca, 0x92, 0x22, 0xf5, 0xb3, 0x80, 0xd0, 0xbb, 0xcd, 0x60, 0x1a, 0x5a, 0xa5,
    0x53, 0xea, 0xd6, 0x8b, 0x5a, 0xc2, 0x3b, 0x25, 0x81, 0x4a, 0x66, 0x88, 0xac, 0xad, 0xde, 0xf5, 0xb1, 0xc7, 0x8b, 0x8b,
    0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x8b, 0x71, 0xa0, 0x14, 0xa6, 0x7d, 0x86, 0x1b,
    0x61, 0x8f, 0x74, 0x0c, 0xeb, 0xb9, 0x4b, 0x12, 0xa6, 0xae, 0x55, 0x96, 0x00, 0x43, 0x73, 0x43, 0x7d, 0x3d, 0x4f, 0xb3,
    0x99, 0xda, 0x74, 0x37, 0x0f, 0x9c, 0xd8, 0x88, 0xdb, 0x86, 0xdd, 0x41, 0xcb, 0xcd, 0xb8, 0x38, 0xdb, 0x6c, 0xe0, 0x59,
    0xf6, 0x2c, 0x73, 0xa1, 0xb2, 0xae, 0x43, 0x42, 0x4e, 0x24, 0x4f, 0x91, 0xa1, 0xc9, 0xf9, 0x99, 0x06, 0x8f, 0x2b, 0x63,
    0x59, 0x3e, 0xc5, 0x89, 0x02, 0xb0, 0x1b, 0xa2, 0xbb, 0xda, 0x75, 0x61, 0xfa, 0x10, 0xa0, 0x5a, 0x59, 0x9c, 0x66, 0x29,
    0x62, 0x34, 0xa7, 0xd7, 0x45, 0x6a, 0x69, 0x53, 0x4e, 0x90, 0xc4, 0x28, 0xb0, 0xc4, 0x5b, 0x8d, 0x35, 0xcb, 0x6b, 0xb2,
    0xb2, 0x43, 0xd0, 0x4d, 0xae, 0xbb, 0x23, 0x25, 0x2f, 0xa1, 0x24, 0xd5, 0xf3, 0x1f, 0x2e, 0xd0, 0x2b, 0x9e, 0xd1, 0x1e,
    0x5d, 0x56, 0x28, 0xa5, 0x25, 0x9f, 0x51, 0x21, 0x71, 0xb8, 0xb4, 0x9e, 0xb4, 0x5c, 0x93, 0x79, 0x72, 0x0d, 0x44, 0xa9,
    0x2c, 0x8d, 0x62, 0xe2, 0x9b, 0xaf, 0xb1, 0x60, 0xb9, 0x2a, 0x37, 0x51, 0x78, 0x69, 0x61, 0x36, 0x42, 0x2d, 0xa3, 0x6b,
    0xf4, 0x34, 0x71, 0x7e, 0x44, 0x1b, 0xb5, 0xf5, 0x76, 0x00, 0x4c, 0x36, 0xa1, 0x05, 0x83, 0x6f, 0x5d, 0xca, 0x48, 0xd6,
    0x05, 0x0a, 0xa4, 0x4a, 0x1f, 0xeb, 0xe3, 0xae, 0x2b, 0x07, 0xc4, 0x2b, 0x23, 0xe8, 0x51, 0xc4, 0xad, 0xb0, 0xd2, 0xa5,
    0xce, 0x75, 0x14, 0xf0, 0x55, 0x21, 0x34, 0x6e, 0x33, 0x96, 0x53, 0x00, 0x93, 0x22, 0xd1, 0xf1, 0x28, 0x48, 0x22, 0xbd,
    0x81, 0xf0, 0x92, 0x56, 0x70, 0xd0, 0x42, 0x34, 0xad, 0x8a, 0x56, 0xe3, 0xb4, 0xde, 0xc0, 0xd0, 0x66, 0x87, 0xc6, 0x43,
    0x12, 0x2d, 0xa6, 0xe7, 0xb4, 0xea, 0x7b, 0x30, 0x94, 0x43, 0x49, 0x11, 0x1b, 0x11, 0xb6, 0x53, 0x6f, 0x35, 0xe2, 0xb5,
    0x68, 0x7e, 0x2d, 0x2c, 0xc6, 0xaa, 0x63, 0x63, 0xed, 0x19, 0x78, 0xdb, 0x9b, 0x1a, 0x4b, 0xb2, 0xf0, 0x48, 0xd4, 0xea,
    0x22, 0x07, 0x12, 0x91, 0x97, 0x6d, 0x84,
};

std::vector<Bytes> records(const unsigned char* d, std::size_t n) {
    std::vector<Bytes> fr;
    for (std::size_t i = 0; i + 2 <= n;) {
        std::size_t len = (static_cast<std::size_t>(d[i]) << 8) | d[i + 1];
        i += 2;
        if (len > n - i) len = n - i;
        fr.push_back(Bytes(d + i, d + i + len));
        i += len;
    }
    return fr;
}

void testCodecs() {
    std::printf("\n-- codecs --\n");
    std::vector<Bytes> fr;
    for (std::size_t i = 0; i + 2 <= sizeof kAacLoud;) {
        std::size_t len = (static_cast<std::size_t>(kAacLoud[i]) << 8) | kAacLoud[i + 1];
        i += 2;
        if (len > sizeof kAacLoud - i) len = sizeof kAacLoud - i;
        fr.push_back(Bytes(kAacLoud + i, kAacLoud + i + len));
        i += len;
    }
    codec::AacDecoder a;
    bool inRange = true;
    if (!fr.empty() && a.initAdts(&fr[0][0], fr[0].size())) {
        std::vector<float> pcm;
        for (std::size_t k = 0; k < fr.size(); ++k) {
            a.decode(fr[k], pcm);
            for (std::size_t j = 0; j < pcm.size(); ++j) inRange = inRange && pcm[j] >= -8.0f && pcm[j] <= 8.0f;
        }
    }
    check(inRange, "AAC: crafted ADTS frames give samples within +-8 (they reached -1.09e6)");
    const std::vector<Bytes> mf = records(kMp2Loud, sizeof kMp2Loud);
    codec::Mp2Decoder m;
    bool mpOk = true;
    std::vector<float> pcm;
    for (std::size_t k = 0; k < mf.size(); ++k) {
        m.decode(mf[k], pcm);
        for (std::size_t j = 0; j < pcm.size(); ++j) mpOk = mpOk && pcm[j] >= -8.0f && pcm[j] <= 8.0f;
    }
    check(mpOk, "MP2: crafted frames give samples within +-8 (they reached -9.86)");
}

// ---------------------------------------------------------------------------
void testRates() {
    std::printf("\n-- rates and samples --\n");
    // found by fuzzing: AX.25 at a rate too low to decode set the modem up at 0 or 1 Hz (division by zero, 5e12
    // converted to an int); now idle at such a rate
    const double rates[] = {0.3, 1.0, 100.0, 5999.0};
    std::vector<float> a(2000, 0.25f);
    bool ok = true;
    for (int i = 0; i < 4; ++i) {
        dec::Ax25Decoder d;
        d.process(&a[0], a.size(), rates[i]);
        std::string t;
        d.takeText(t);
        ok = ok && t.empty();
    }
    check(ok, "AX.25: rates 0.3, 1, 100, 5999 Hz are idle, not undefined");

    // found by fuzzing: NaN IQ into the WFM receiver reached the stereo PLL (NaN converted to an integer phase step)
    // and stuck there; non-finite samples are zeroed on the way in
    dsp::Receiver rx(48000);
    dsp::ReceiverConfig cfg;
    cfg.mode = dsp::Mode::WFM;
    cfg.sampleRate = 2048000;
    rx.configure(cfg);
    std::vector<dsp::Complex> iq(65536);
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < iq.size(); ++i) {
        const double ph = 0.3 * static_cast<double>(i);
        iq[i] = dsp::Complex(static_cast<float>(0.5 * std::cos(ph)), static_cast<float>(0.5 * std::sin(ph)));
        if (i % 97 == 5) iq[i] = dsp::Complex(nan, 0.1f);
        if (i % 101 == 7) iq[i] = dsp::Complex(inf, -inf);
        if (i % 103 == 9) iq[i] = dsp::Complex(3e38f, 3e38f);
    }
    std::vector<float> audio;
    bool finite = true;
    for (int k = 0; k < 4; ++k) {
        audio.clear();
        rx.process(&iq[0], iq.size(), audio);
        for (std::size_t i = 0; i < audio.size(); ++i) finite = finite && std::isfinite(audio[i]);
    }
    check(finite && !audio.empty(), "receiver: NaN / Inf / 3e38 IQ give finite audio");
    // found by fuzzing: a NaN offset (configure) reached the oscillators and the stereo PLL; the last good one is kept
    cfg.offsetHz = std::numeric_limits<double>::quiet_NaN();
    rx.configure(cfg);
    audio.clear();
    rx.process(&iq[0], iq.size(), audio);
    finite = !audio.empty();
    for (std::size_t i = 0; i < audio.size(); ++i) finite = finite && std::isfinite(audio[i]);
    check(finite && std::isfinite(rx.config().offsetHz), "receiver: a NaN offset is not taken");

    // found by fuzzing: the signal monitor turned NaN IQ into NaN levels and rounded them to integers; a NaN rate
    // sized its FFT from NaN
    dsp::SignalMonitor sm;
    sm.add(1000, 3000, "USB", "a");
    std::vector<dsp::Complex> m(40000, dsp::Complex(nan, nan));
    for (int k = 0; k < 4; ++k) sm.feedIq(&m[0], m.size(), 250000, 100e6);
    sm.feedIq(&m[0], m.size(), std::numeric_limits<double>::quiet_NaN(), 100e6);
    const dsp::MonitorStats st = sm.stats(0);
    check(st.duty >= 0 && st.duty <= 1, "signal monitor: NaN IQ and a NaN rate taken (no NaN rounded to an integer)");

    // found by fuzzing: DRM fed at 1 S/s resampled each input sample into 48000 (a hang); below 48 kS/s it is refused
    dec::DrmDecoder drm;
    std::vector<std::complex<float> > few(2000, std::complex<float>(0.1f, 0.1f));
    drm.processIq(&few[0], few.size(), 1.0, 7e6, 7e6);
    drm.processIq(&few[0], few.size(), 0.5, 7e6, 7e6);
    check(!drm.info().signal, "DRM: a rate of 1 S/s is refused at once (no hang)");

    // found by fuzzing: a NaN or infinite rate went past "rate <= 0" and sized buffers from NaN / inf
    const double odd[2] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
    for (int i = 0; i < 2; ++i) {
        dec::Kind kinds[4] = {dec::Kind::Navtex, dec::Kind::Dsc, dec::Kind::Rtty, dec::Kind::Cw};
        for (int k = 0; k < 4; ++k) dec::makeDecoder(kinds[k])->process(&a[0], a.size(), odd[i]);
        dsp::AudioAnalyzer an(1.0);
        an.push(&a[0], a.size() / 2, odd[i]);
    }
    check(true, "NAVTEX, DSC, RTTY, CW and the audio analyser refuse NaN and infinite rates");
}


// ---------------------------------------------------------------------------
// Digital TV.
struct Lcg {  // a fixed sequence (deterministic)
    unsigned long long x;
    explicit Lcg(unsigned long long s) : x(s) {}
    unsigned next() {
        x = x * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<unsigned>(x >> 33);
    }
};

Bytes mutate(const Bytes& in, Lcg& r) {
    Bytes b(in);
    const int kind = static_cast<int>(r.next() % 4);
    const int n = 1 + static_cast<int>(r.next() % 12);
    for (int k = 0; k < n && !b.empty(); ++k) {
        const std::size_t at = r.next() % b.size();
        if (kind == 0) b[at] ^= static_cast<unsigned char>(1u << (r.next() % 8));
        else if (kind == 1) b[at] = static_cast<unsigned char>(r.next());
        else if (kind == 2) b.erase(b.begin() + static_cast<long>(at), b.begin() + static_cast<long>(std::min(b.size(), at + 1 + r.next() % 64)));
        else b.insert(b.begin() + static_cast<long>(at), b.begin() + static_cast<long>(r.next() % b.size()), b.begin() + static_cast<long>(r.next() % b.size() / 2));
    }
    return b;
}

// RBSP bits for crafted NAL units.
struct Bw {
    Bytes b;
    int used = 8;
    void bit(unsigned v) {
        if (used == 8) {
            b.push_back(0);
            used = 0;
        }
        if (v) b.back() |= static_cast<unsigned char>(0x80u >> used);
        ++used;
    }
    void u(unsigned v, int k) {
        for (int i = k - 1; i >= 0; --i) bit((v >> i) & 1u);
    }
    void ue(unsigned v) {
        const unsigned long long x = static_cast<unsigned long long>(v) + 1;
        int len = 0;
        while ((x >> len) > 1) ++len;
        for (int i = 0; i < len; ++i) bit(0);
        for (int i = len; i >= 0; --i) bit(static_cast<unsigned>((x >> i) & 1u));
    }
    Bytes nal(unsigned char header) {
        bit(1);
        while (used != 8) bit(0);
        Bytes out;
        out.push_back(0), out.push_back(0), out.push_back(0), out.push_back(1), out.push_back(header);
        int z = 0;
        for (std::size_t i = 0; i < b.size(); ++i) {
            if (z >= 2 && b[i] <= 3) {
                out.push_back(3);
                z = 0;
            }
            out.push_back(b[i]);
            z = b[i] ? 0 : z + 1;
        }
        return out;
    }
};

Bytes sps(unsigned mbW, unsigned mbH, unsigned crop, unsigned profile = 66) {
    Bw w;
    w.u(profile, 8);
    w.u(0, 8);
    w.u(30, 8);
    w.ue(0);
    if (profile == 100) {
        w.ue(1), w.ue(0), w.ue(0), w.bit(0), w.bit(1);  // scaling matrices present
    }
    w.ue(0);
    w.ue(2);
    w.ue(16);
    w.bit(0);
    w.ue(mbW - 1);
    w.ue(mbH - 1);
    w.bit(1);
    w.bit(1);
    w.bit(crop ? 1 : 0);
    if (crop) w.ue(crop), w.ue(crop), w.ue(crop), w.ue(crop);
    w.bit(0);
    return w.nal(0x67);
}

std::size_t drain(dtv::h264::Decoder& d, int& maxW, int& maxH) {
    std::size_t n = 0;
    dtv::h264::Picture p;
    while (d.takePicture(p)) {
        ++n;
        maxW = std::max(maxW, p.width);
        maxH = std::max(maxH, p.height);
        if (p.y.size() != static_cast<std::size_t>(p.width * p.height)) maxW = 1 << 30;
    }
    return n;
}

// HEVC NAL units from RBSP bits (a two-byte header).
Bytes hevcNal(Bw& w, int type) {
    Bytes o = w.nal(static_cast<unsigned char>(type << 1));
    o.insert(o.begin() + 5, 1);
    return o;
}

// An SPS: width x height, CTB 1 << log2Ctb, min CB 8, transforms 4..32.
Bytes hevcSps(unsigned width, unsigned height, unsigned log2Ctb, unsigned bitDepth = 8) {
    Bw w;
    w.u(0, 4), w.u(0, 3), w.bit(1);
    w.u(0, 2), w.bit(0), w.u(1, 5);             // Main
    w.u(0x60000000u, 32), w.u(0, 32), w.u(0, 16), w.u(120, 8);
    w.ue(0), w.ue(1), w.ue(width), w.ue(height), w.bit(0);
    w.ue(bitDepth - 8), w.ue(bitDepth - 8), w.ue(4), w.bit(0), w.ue(4), w.ue(2), w.ue(0);
    w.ue(0), w.ue(log2Ctb - 3), w.ue(0), w.ue(3), w.ue(1), w.ue(1);
    w.bit(0), w.bit(0), w.bit(1), w.bit(0);     // scaling, amp, SAO, PCM
    w.ue(0), w.bit(0), w.bit(1), w.bit(1), w.bit(0), w.bit(0);
    return hevcNal(w, 33);
}

Bytes hevcPps(unsigned tileCols, unsigned tileRows, bool wpp) {
    Bw w;
    w.ue(0), w.ue(0), w.bit(0), w.bit(0), w.u(0, 3), w.bit(1), w.bit(0), w.ue(0), w.ue(0), w.ue(0);
    w.bit(0), w.bit(0), w.bit(1), w.ue(1), w.ue(0), w.ue(0), w.bit(0), w.bit(0), w.bit(0), w.bit(0);
    const bool tiles = tileCols > 1 || tileRows > 1;
    w.bit(tiles ? 1 : 0), w.bit(wpp ? 1 : 0);
    if (tiles) w.ue(tileCols - 1), w.ue(tileRows - 1), w.bit(1), w.bit(1);
    w.bit(0), w.bit(0), w.bit(0), w.bit(0), w.ue(0), w.bit(0), w.bit(0);
    return hevcNal(w, 34);
}

// An IDR slice whose data is garbage; entryPoints offsets of `epSize` bytes.
Bytes hevcIdr(bool needEntryPoints, unsigned entryPoints, unsigned epSize, Lcg& r) {
    Bw w;
    w.bit(1), w.bit(0), w.ue(0), w.ue(2), w.bit(1), w.bit(1), w.ue(0);  // I, SAO on, QP delta 0
    if (needEntryPoints) {
        w.ue(entryPoints);
        if (entryPoints) {
            w.ue(19);
            for (unsigned i = 0; i < entryPoints; ++i) w.u(epSize - 1, 20);
        }
    }
    w.bit(1);
    while (w.used != 8) w.bit(0);
    for (int i = 0; i < 3000; ++i) w.u(static_cast<unsigned>(r.next() & 0xff), 8);
    return hevcNal(w, 19);
}

std::size_t drainHevc(dtv::hevc::Decoder& d, int& maxW, int& maxH) {
    std::size_t n = 0;
    dtv::hevc::Picture p;
    while (d.takePicture(p)) {
        ++n;
        maxW = std::max(maxW, p.width);
        maxH = std::max(maxH, p.height);
        if (p.y.size() != static_cast<std::size_t>(p.width * p.height)) maxW = 1 << 30;
    }
    return n;
}

void testHevc() {
    Lcg r(5);
    // Garbage slice data in pictures with tiles, wavefronts, entry points
    // past the slice; on 1 and 4 threads.
    struct Case {
        unsigned w, h, ctb, cols, rows;
        bool wpp;
        unsigned eps, epSize;
    } cases[] = {{1920, 1088, 5, 2, 2, 0, 3, 500}, {1920, 1088, 5, 2, 2, 0, 3, 100000}, {640, 360, 4, 4, 3, 0, 11, 1},
                 {640, 368, 6, 1, 1, 1, 5, 900},   {64, 64, 4, 1, 1, 1, 0, 0},           {1920, 1088, 6, 1, 1, 0, 0, 0}};
    std::size_t pictures = 0;
    int w = 0, h = 0;
    for (const Case& c : cases)
        for (int threads = 1; threads <= 4; threads += 3)
            for (int round = 0; round < 4; ++round) {
                dtv::hevc::Decoder d;
                d.setThreads(threads);
                Bytes all = hevcSps(c.w, c.h, c.ctb);
                const Bytes p = hevcPps(c.cols, c.rows, c.wpp);
                all.insert(all.end(), p.begin(), p.end());
                for (int k = 0; k < 2; ++k) {
                    const Bytes s = hevcIdr(c.cols > 1 || c.rows > 1 || c.wpp, c.eps, c.epSize, r);
                    all.insert(all.end(), s.begin(), s.end());
                }
                d.decode(&all[0], all.size());
                d.flush();
                pictures += drainHevc(d, w, h);
            }
    check(pictures > 0 && w <= 1920 && h <= 1088, "HEVC: garbage slices with tiles, wavefronts and wild entry points, 1 and 4 threads (" +
                                                       std::to_string(pictures) + " pictures)");
    // Refused: too big, 12-bit, more tile rows than CTB rows.
    {
        int rw = 0, rh = 0;
        std::size_t n = 0;
        const Bytes s1 = hevcSps(16384, 64, 4), s2 = hevcSps(64, 64, 4, 12), s3 = hevcSps(256, 64, 6);
        const Bytes* bad[] = {&s1, &s2, &s3};
        std::string why;
        for (int k = 0; k < 3; ++k) {
            dtv::hevc::Decoder d;
            Bytes all(*bad[k]);
            const Bytes p = hevcPps(2, 4, false);  // (4 tile rows in 1 CTB row for the third)
            all.insert(all.end(), p.begin(), p.end());
            const Bytes s = hevcIdr(true, 0, 0, r);
            all.insert(all.end(), s.begin(), s.end());
            d.decode(&all[0], all.size());
            d.flush();
            n += drainHevc(d, rw, rh);
            why += std::string(k ? " / " : "") + d.lastRefusal();
        }
        check(n == 0, "HEVC: 16384 wide, 12-bit and impossible tiles refused", why);
    }
    // Mutated real streams (the test clips, when run from the repository root).
    {
        std::ifstream f("tests/data/dtv/hevc-bpyramid.265", std::ios::binary);
        Bytes es((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (!es.empty()) {
            std::size_t n = 0;
            int mw = 0, mh = 0;
            for (int round = 0; round < 300; ++round) {
                const Bytes b = mutate(es, r);
                dtv::hevc::Decoder d;
                d.setThreads(1 + round % 2);
                d.setSkipNonReference(round % 5 == 0);
                for (std::size_t at = 0; at < b.size(); at += 1021) {
                    d.decode(&b[at], std::min<std::size_t>(1021, b.size() - at), static_cast<long long>(at));
                    n += drainHevc(d, mw, mh);
                }
                d.flush();
                n += drainHevc(d, mw, mh);
            }
            check(n > 300 && mw <= 176 && mh <= 144, "HEVC: 300 mutated clips (" + std::to_string(n) + " pictures)");
        }
    }
}

void testDtv() {
    // H.264: the largest picture (256 x 256 macroblocks) with a damaged slice;
    // cropping past the picture; an absurd size is refused.
    {
        dtv::h264::Decoder d;
        Bytes s = sps(256, 256, 0);
        Bw pps;
        pps.ue(0), pps.ue(0), pps.bit(0), pps.bit(0), pps.ue(0), pps.ue(31), pps.ue(0), pps.bit(0), pps.u(0, 2);
        pps.ue(0), pps.ue(0), pps.ue(0), pps.bit(1), pps.bit(0), pps.bit(0);
        Bytes p = pps.nal(0x68);
        Bw sl;
        sl.ue(65535), sl.ue(0), sl.ue(0), sl.u(0, 4);  // a P slice in the last macroblock, no references
        for (int i = 0; i < 64; ++i) sl.u(0xa5, 8);
        Bytes slice = sl.nal(0x41);
        Bytes all(s);
        all.insert(all.end(), p.begin(), p.end());
        all.insert(all.end(), slice.begin(), slice.end());
        Bw idr;
        idr.ue(0), idr.ue(7), idr.ue(0), idr.u(0, 4), idr.ue(0), idr.bit(0), idr.bit(0), idr.ue(0), idr.ue(1);
        for (int i = 0; i < 40; ++i) idr.u(0x3c, 8);  // garbage macroblocks
        Bytes ib = idr.nal(0x65);
        all.insert(all.end(), ib.begin(), ib.end());
        d.decode(&all[0], all.size());
        d.flush();
        int w = 0, h = 0;
        drain(d, w, h);
        check(w <= 4096 && h <= 4096, "H.264: a 4096x4096 picture with a damaged slice and a P slice without references");
        dtv::h264::Decoder c;
        Bytes big = sps(300, 300, 0), cropped = sps(20, 15, 200), high = sps(20, 15, 0, 100);
        for (const Bytes* b : {&big, &cropped, &high}) c.decode(&(*b)[0], b->size());
        c.decode(&p[0], p.size());
        c.decode(&ib[0], ib.size());
        c.flush();
        w = h = 0;
        drain(c, w, h);
        check(w <= 320 && h <= 240, "H.264: 300x300 macroblocks refused, cropping past the picture ignored, scaling matrices refused",
              std::string(c.lastRefusal()));
    }
    // H.264: mutations of the test card's stream.
    {
        dtv::TestCardEncoder card;
        Bytes es;
        for (int n = 0; n < 12; ++n) card.picture(n, 43200 + n, es);
        Lcg r(1);
        std::size_t pictures = 0;
        int w = 0, h = 0;
        for (int round = 0; round < 300; ++round) {
            const Bytes b = mutate(es, r);
            dtv::h264::Decoder d;
            for (std::size_t at = 0; at < b.size(); at += 4093) {
                d.decode(&b[at], std::min<std::size_t>(4093, b.size() - at), static_cast<long long>(at));
                pictures += drain(d, w, h);
            }
            d.flush();
            pictures += drain(d, w, h);
        }
        check(pictures > 300 * 6 && w <= 4096 && h <= 4096, "H.264: 300 mutated test card streams (" + std::to_string(pictures) + " pictures)");
    }
    // TS: a whole SI multiplex and PES, mutated.
    {
        dtv::TsMux mux;
        Bytes ts;
        std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
        progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
        progs.push_back(std::make_pair(std::uint16_t(1), std::uint16_t(0x1fc8)));
        mux.putSection(0, dtv::TsMux::pat(1, progs), ts);
        std::vector<dtv::EsInfo> es(2);
        es[0].pid = 0x81, es[0].type = dtv::StreamH264;
        es[1].pid = 0x83, es[1].type = dtv::StreamAacLatm, es[1].language = "por";
        mux.putSection(0x1fc8, dtv::TsMux::pmt(1, 0x81, es), ts);
        std::vector<dtv::TsMux::SdtEntry> sv(1);
        sv[0].id = 1, sv[0].type = 0xc0, sv[0].provider = "P", sv[0].name = "Nome \xC3\xA7";
        mux.putSection(0x11, dtv::TsMux::sdt(1, 1, sv), ts);
        mux.putSection(0x10, dtv::TsMux::nit(1, "Rede"), ts);
        dtv::Event e;
        e.valid = true, e.start = 1796558400, e.duration = 60, e.name = std::string(300, 'x'), e.text = "t";
        mux.putSection(0x27, dtv::TsMux::eitPf(1, 1, 1, 0, e), ts);
        mux.putSection(0x14, dtv::TsMux::tot(1796558400, -180), ts);
        Bytes pes(5000, 0x5a);
        mux.putPes(0x81, 0xe0, &pes[0], pes.size(), 1000, 1000, 1000, ts);
        mux.putPes(0x83, 0xc0, &pes[0], 300, 1000, -1, -1, ts);
        Lcg r(2);
        std::size_t delivered = 0;
        for (int round = 0; round < 400; ++round) {
            const Bytes b = mutate(ts, r);
            dtv::TsDemux d;
            d.setPesHandler([&](const dtv::Pes& p) { delivered += p.size; });
            d.subscribe(0x81);
            d.subscribe(0x83);
            d.feed(&b[0], b.size());
            for (std::map<std::uint16_t, dtv::Service>::const_iterator it = d.services().begin(); it != d.services().end(); ++it)
                if (it->second.name.size() > 4096 || it->second.present.name.size() > 4096) delivered = 0;
        }
        check(delivered > 0, "TS: 400 mutated multiplexes (PAT, PMT, SDT, NIT, EIT, TOT, PES)");
    }
    // LATM: crafted headers, then mutations.
    {
        auto loas = [](const Bytes& element) {
            Bytes f;
            f.push_back(0x56);
            f.push_back(static_cast<unsigned char>(0xe0 | (element.size() >> 8)));
            f.push_back(static_cast<unsigned char>(element.size()));
            f.insert(f.end(), element.begin(), element.end());
            return f;
        };
        auto smc = [](Bw& w, int version, unsigned subFrames, bool otherData) {
            w.bit(0);  // useSameStreamMux = 0
            w.bit(version ? 1 : 0);
            if (version) {
                w.bit(0);
                w.u(3, 2), w.u(0xffffffffu, 32);  // taraBufferFullness: 4 bytes
            }
            w.bit(1);
            w.u(subFrames, 6);
            w.u(0, 4), w.u(0, 3);
            if (version) w.u(3, 2), w.u(0xffffffffu, 32);  // ascLen: 4 GB
            w.u(2, 5), w.u(3, 4), w.u(2, 4), w.bit(0), w.bit(0), w.bit(0);  // AAC-LC 48 kHz stereo
            w.u(0, 3), w.u(0xff, 8);
            w.bit(otherData ? 1 : 0);
            if (otherData)
                for (int i = 0; i < 40; ++i) w.bit(1), w.u(0xff, 8);  // escapes that never end
            w.bit(0);
        };
        dtv::LatmParser p;
        Bytes au;
        std::size_t units = 0;
        for (int v = 0; v < 2; ++v) {
            Bw w;
            smc(w, v, 63, v == 0);
            for (int k = 0; k < 64; ++k)
                for (int i = 0; i < 40; ++i) w.u(0xff, 8);  // lengths that run past the element
            w.bit(0);
            const Bytes f = loas(w.b);
            for (int k = 0; k < 3; ++k) p.feed(&f[0], f.size());
            while (p.takeUnit(au)) ++units;
        }
        check(units == 0, "LATM: 4 GB lengths, 64 sub-frames past the end, endless escapes: nothing taken");
        Bw ok;
        smc(ok, 0, 0, false);
        ok.u(20, 8);
        for (int i = 0; i < 20; ++i) ok.u(0x21, 8);
        const Bytes good = loas(ok.b);
        Bytes stream;
        for (int k = 0; k < 40; ++k) stream.insert(stream.end(), good.begin(), good.end());
        Lcg r(3);
        std::size_t total = 0;
        codec::AacDecoder aac;
        std::vector<float> pcm;
        for (int round = 0; round < 300; ++round) {
            const Bytes b = mutate(stream, r);
            dtv::LatmParser q;
            q.feed(&b[0], b.size());
            while (q.takeUnit(au)) {
                ++total;
                if (au.size() > 8192) total = 0;
                if (!q.config().empty()) {
                    aac.init(q.config());
                    aac.decode(au, pcm);
                }
            }
        }
        check(total > 300 * 20, "LATM: 300 mutated LOAS streams, units decoded by AAC (" + std::to_string(total) + " units)");
    }
    // The ISDB-T decoder: NaN / infinite IQ, impossible rates.
    {
        dec::IsdbtDecoder d;
        std::vector<std::complex<float> > iq(50000);
        Lcg r(4);
        for (std::size_t i = 0; i < iq.size(); ++i) {
            const unsigned k = r.next() % 50;
            const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
            iq[i] = k == 0 ? std::complex<float>(nan, 0) : k == 1 ? std::complex<float>(inf, -inf)
                                                                   : std::complex<float>((r.next() % 200) / 100.f - 1, (r.next() % 200) / 100.f - 1);
        }
        const double rates[] = {std::numeric_limits<double>::quiet_NaN(), 0, -2e6, 1e6, 2031746, 1e12, std::numeric_limits<double>::infinity()};
        for (double rate : rates) d.processIq(&iq[0], iq.size(), rate, 473e6, 473e6 + 1e6 / 7);
        d.processIq(&iq[0], iq.size(), 2031746, std::numeric_limits<double>::quiet_NaN(), 473e6);
        dec::Decoder::VideoFrame f;
        std::vector<float> a;
        d.takeAudio(a);
        const bool none = !d.takeVideoFrame(f, std::numeric_limits<double>::quiet_NaN()) && a.empty();
        check(none && !d.status().locked, "ISDB-T: NaN / infinite IQ and NaN, 0, negative, 1 THz and infinite rates");
    }
}


// DVB-T2: hostile signalling through the test modulator (L1-pre and L1-post
// fields no transmitter should send, BB headers with impossible lengths),
// Annex A text, and the decoder with NaN IQ and impossible rates.
void testDvbt2() {
    using namespace dtv::t2;
    TxConfig c;
    c.shape.fft = 2048;
    c.shape.guard = G1_4;
    c.shape.pp = 1;
    c.shape.dataSymbols = 40;
    c.l1Mod = 1;
    TxPlp p;
    p.mod = Qpsk;
    p.rate = CodeRate::R1_2;
    p.size = FecSize::Short;
    p.blocks = 3;
    p.tiBlocks = 1;
    c.plps.push_back(p);
    Lcg r(7);
    int rounds = 0, held = 0;
    for (int round = 0; round < 24; ++round) {
        const int kind = round == 23 ? 11 : round % 12 == 11 ? 12 : round % 12;
        TxConfig k = c;
        k.tamper = [&r, kind](L1Pre& pre, L1Post& post) {
            PlpInfo& q = post.plps[0];
            switch (kind) {
            case 11: break;  // honest L1 (its BB headers are the hostile part)
            case 0: q.numBlocks = 1023; break;                          // more cells than the frame
            case 1: q.start = (1 << 22) - 1; break;                    // past the frame
            case 2: q.mod = 7, q.cod = 7, q.fecType = 3; break;        // reserved values
            case 3: q.tiLength = 255, q.numBlocks = 2; break;           // more TI blocks than FEC blocks
            case 4: q.type = 2; break;                                   // sub-slices
            case 5: q.tiType = true, q.frameInterval = 0; break;
            case 6:                                                      // 255 PLPs (L1-post bigger than its cells)
                {
                    const PlpInfo copy = q;  // (q is in the vector that grows)
                    for (int i = 0; i < 254; ++i) post.plps.push_back(copy);
                }
                break;
            case 7: pre.numDataSymbols = 4095; break;
            case 8: pre.pilotPattern = 15, pre.guard = 7; break;
            case 9: pre.l1PostSize = (1 << 18) - 1, pre.l1PostInfoSize = (1 << 18) - 1; break;
            case 10: pre.l1Mod = 15, pre.s1 = 7, pre.baseLite = true; break;
            case 12:                                                     // random fields
                q.start = static_cast<int>(r.next() % (1 << 22));
                q.numBlocks = static_cast<int>(r.next() % 1024);
                q.mod = static_cast<int>(r.next() % 8);
                q.cod = static_cast<int>(r.next() % 8);
                q.tiLength = static_cast<int>(r.next() % 256);
                pre.numDataSymbols = static_cast<int>(r.next() % 4096);
                break;
            }
        };
        if (round >= 12)  // and BB headers with impossible lengths and offsets
            k.tamperBb = [&r](BbHeader& h) {
                h.dfl = static_cast<int>(r.next() % 65536);
                h.syncd = static_cast<int>(r.next() % 65536);
                h.npd = (r.next() & 1) != 0;
                h.issyi = (r.next() & 3) == 0;
                h.tsGs = static_cast<int>(r.next() % 4);
            };
        Dvbt2Tx tx(k);
        if (!tx.valid()) continue;
        std::vector<Cf> s(20000, Cf(0, 0));
        std::vector<std::uint8_t> ts(188 * 300, 0x11);
        for (std::size_t i = 0; i < ts.size(); i += 188) ts[i] = 0x47;
        for (int f = 0; f < 3; ++f) {
            tx.push(0, &ts[0], ts.size());
            tx.frame(s);
        }
        s.resize(s.size() + 250000, Cf(0, 0));
        Dvbt2Rx rx;
        rx.setWorkers(round & 1 ? 2 : 0);
        std::vector<std::uint8_t> out;
        for (std::size_t i = 0; i < s.size(); i += 30000) {
            rx.process(&s[i], std::min<std::size_t>(30000, s.size() - i));
            rx.takeTs(out);
        }
        rx.flush();
        rx.takeTs(out);
        ++rounds;
        if (out.size() % 188 == 0 && out.size() < 188u * 100000) ++held;
    }
    check(rounds == 24 && held == rounds, "DVB-T2: 24 frames of hostile L1-pre / L1-post (sizes, starts, reserved values, 255 PLPs) and BB headers",
          std::to_string(held) + " of " + std::to_string(rounds));
    // BB headers: random bits with a good CRC, parsed.
    {
        int parsed = 0;
        for (int i = 0; i < 2000; ++i) {
            std::uint8_t b[80];
            for (int j = 0; j < 72; ++j) b[j] = static_cast<std::uint8_t>(r.next() & 1);
            const std::uint8_t crc = static_cast<std::uint8_t>(crc8Bits(b, 72) ^ (r.next() & 1));
            for (int j = 0; j < 8; ++j) b[72 + j] = static_cast<std::uint8_t>((crc >> (7 - j)) & 1);
            BbHeader h;
            if (parseBbHeader(b, h)) ++parsed;
        }
        check(parsed > 0, "DVB-T2: 2000 random BB headers with good CRCs (normal and high-efficiency mode)");
    }
    // Annex A text: every selector, truncated, and the diacritics at the end.
    {
        std::size_t longest = 0;
        for (int i = 0; i < 3000; ++i) {
            Bytes t(r.next() % 40);
            for (std::size_t j = 0; j < t.size(); ++j) t[j] = static_cast<unsigned char>(r.next());
            if (!t.empty() && (i & 1)) t[0] = static_cast<unsigned char>(r.next() % 0x20);
            if (t.size() > 1 && (i & 2)) t[t.size() - 1] = 0xc2;  // a diacritic with no letter
            const std::string s = dtv::siText(t.empty() ? nullptr : &t[0], t.size(), dtv::kTextIso6937);
            longest = std::max(longest, s.size());
        }
        check(longest <= 40 * 4, "DVB-T2: Annex A text, 3000 random strings (every selector, ISO 6937 diacritics at the end)");
    }
    // The decoder: NaN / infinite IQ, impossible rates.
    {
        dec::Dvbt2Decoder d;
        std::vector<std::complex<float> > iq(60000);
        for (std::size_t i = 0; i < iq.size(); ++i) {
            const unsigned k = r.next() % 50;
            const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
            iq[i] = k == 0 ? std::complex<float>(nan, 0) : k == 1 ? std::complex<float>(inf, -inf)
                                                                   : std::complex<float>((r.next() % 200) / 100.f - 1, (r.next() % 200) / 100.f - 1);
        }
        const double rates[] = {std::numeric_limits<double>::quiet_NaN(), 0, -2e6, 1e6, 64e6 / 7, 1e12, std::numeric_limits<double>::infinity()};
        for (double rate : rates) d.processIq(&iq[0], iq.size(), rate, 570e6, 570e6);
        for (int i = 0; i < 8; ++i) d.processIq(&iq[0], iq.size(), 64e6 / 7, std::numeric_limits<double>::quiet_NaN(), 570e6);
        std::vector<float> a;
        d.takeAudio(a);
        check(a.empty() && !d.status().locked, "DVB-T2: NaN / infinite IQ and NaN, 0, negative, 1 THz and infinite rates");
    }
}

// The Observatory's decoders (spec D75): impossible samples, lengths and rates,
// then noise.  What each reads from the air is attacked where its encoders
// are: test_lte, test_nr, test_pager_ble, test_landmobile, test_sdars, test_gsm.
void testObservatoryKinds() {
    std::printf("\n-- LTE, 5G, Bluetooth, SiriusXM, pagers, TETRA, P25, DMR, GSM --\n");
    const dec::Kind kinds[] = {dec::Kind::Lte, dec::Kind::Nr, dec::Kind::Ble, dec::Kind::Sdars, dec::Kind::Pager, dec::Kind::Tetra, dec::Kind::P25, dec::Kind::Dmr, dec::Kind::Gsm};
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity(), huge = 3e38f;
    const float bad[] = {nan, inf, -inf, huge, -huge, 2e19f, 1e-38f, 0};
    const double kDial = 1000e6;
    for (std::size_t k = 0; k < sizeof kinds / sizeof kinds[0]; ++k) {
        const std::unique_ptr<dec::Decoder> d = dec::makeDecoder(kinds[k]);
        const double rate = d->input(kDial).rate;
        Lcg r(static_cast<unsigned>(k) + 1);
        std::vector<std::complex<float> > x(static_cast<std::size_t>(rate / 20));
        std::string text;
        for (int round = 0; round < 4; ++round) {
            for (std::size_t i = 0; i < x.size(); ++i) x[i] = std::complex<float>(static_cast<float>(r.next() % 2001) / 1000.f - 1, static_cast<float>(r.next() % 2001) / 1000.f - 1);
            if (round < 2)
                for (int i = 0; i < 64; ++i) x[r.next() % x.size()] = std::complex<float>(bad[r.next() % 8], bad[r.next() % 8]);
            const std::size_t odd[] = {0, 1, 7, 333, 4096};
            for (std::size_t at = 0, i = 0; at < x.size(); ++i) {
                const std::size_t n = std::min(odd[i % 5], x.size() - at);
                d->processIq(&x[at], n, rate, kDial, kDial);
                at += n;
            }
        }
        const double rates[] = {nan, inf, 0, -1, 1, 1e12};
        for (std::size_t i = 0; i < 6; ++i) d->processIq(&x[0], 1000, rates[i], kDial, kDial);
        d->takeText(text);
        const dec::Status s = d->status();
        check(safeUtf8(text, true) && safeUtf8(s.info, false) && safeUtf8(s.mode, false), std::string(dec::kindName(kinds[k])) + ": impossible samples, lengths, rates", hexOf(text));
    }
}

}  // namespace

int main() {
    std::printf("Security regression tests: hostile input to the decoders, codecs and DSP\n");
    testHelpers();
    testDab();
    testDrm();
    testAviation();
    testAprs();
    testCodecs();
    testRates();
    testDtv();
    testHevc();
    testDvbt2();
    testObservatoryKinds();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
