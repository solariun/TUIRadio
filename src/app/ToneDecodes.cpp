// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/ToneDecodes.cpp
//  Layer:  App (no screen)
//
//  What this file does
//  -------------------
//  Decodes classified and labelled for the tone waterfall (ToneDecodes.h).
// ============================================================================
#include "ToneDecodes.h"

#include "SafeText.h"

namespace app {

DecodeClass ftxClass(const dec::FtxDecode& d) {
    // A call to you matters most: a 73 to you is still to you.
    if (d.toMe) return DecodeClass::ToMe;
    if (d.cq || d.type == "CQ") return DecodeClass::Cq;   // (ftxInfo: CQ and QRZ)
    if (d.type == "RR73" || d.type == "73" || d.type == "RRR") return DecodeClass::Bye;
    return DecodeClass::Other;
}

std::string firstWord(const std::string& text) {
    const std::size_t a = text.find_first_not_of(' ');
    if (a == std::string::npos) return std::string();
    const std::size_t b = text.find(' ', a);
    return text.substr(a, b == std::string::npos ? std::string::npos : b - a);
}

namespace {

std::string withoutNewline(const std::string& s) {
    std::string out = s;
    while (!out.empty() && (out[out.size() - 1] == '\n' || out[out.size() - 1] == '\r')) out.erase(out.size() - 1);
    return out;
}

}  // namespace

ToneDecode ftxToneDecode(const dec::FtxDecode& d) {
    ToneDecode t;
    t.line = withoutNewline(d.line);
    t.cls = ftxClass(d);
    t.label = !d.caller.empty() ? d.caller : firstWord(d.text);
    t.hz = d.freq;
    t.slotEnd = d.slotTime + d.slotSeconds;
    return t;
}

ToneDecode js8ToneDecode(const dec::Js8Line& l) {
    ToneDecode t;
    t.line = withoutNewline(l.text);
    t.cls = l.toMe ? DecodeClass::ToMe : l.cq ? DecodeClass::Cq : DecodeClass::Other;
    if (l.frame) {
        // (a frame's text starts with its sender, "K1ABC: ...", when it has one)
        std::string word = firstWord(l.body);
        if (!word.empty() && word[word.size() - 1] == ':') word.erase(word.size() - 1);
        t.label = !l.from.empty() ? l.from : word;
        t.hz = l.offset;
        t.slotEnd = l.time + l.periodSeconds;
    }
    return t;
}

ToneDecode safeToneDecode(const ToneDecode& d) {
    ToneDecode t = d;
    t.line = printable(d.line);
    t.label = printable(d.label, false, kMaxToneLabelBytes);
    if (!(t.hz == t.hz) || !(t.slotEnd == t.slotEnd)) t.label.clear();   // (NaN: nowhere to put it)
    return t;
}

}  // namespace app
