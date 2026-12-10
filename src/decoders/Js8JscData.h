// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8JscData.h
//  Layer:  Library libtuiradio-decoders (internal header)
//
//  What this file does
//  -------------------
//  Declares JS8Call's JSC dictionary as tools/js8-jscgen.cpp writes it into
//  build/gen/Js8JscData.cpp from data/js8/jsc_words.txt and jsc_index.txt
//  (extracted from JS8Call's jsc_map.cpp / jsc_list.cpp by
//  tools/js8-jsc-extract.py; JS8Call is GPL-3.0, (C) 2018 Jordan Sherer
//  KN4CRD).  Only Js8Message.cpp reads it; the tables mirror JSC::map,
//  JSC::list and JSC::prefix (jsc.h):
//
//    kWords     every word, Latin-1, NUL-terminated, in JSC index order
//               (JSC::map[i].str); kWordCount of them.
//    kList      JSC::list as JSC indices: the order lookup() walks.
//    kPrefix    JSC::prefix: first character, entry count, start in kList.
//    kMapSize   the words whose JSC::map size is not their length (the
//               size compress() advances by); kListSize the same for
//               JSC::list (the length lookup() compares).
// ============================================================================
#ifndef TUIRADIO_DECODERS_JS8JSCDATA_H
#define TUIRADIO_DECODERS_JS8JSCDATA_H

#include <cstddef>
#include <cstdint>

namespace dec {
namespace js8 {
namespace jscdata {

struct Prefix {
    unsigned char ch;
    std::uint32_t count;
    std::uint32_t index;
};

struct SizeOverride {
    std::uint32_t index;
    std::uint32_t size;
};

extern const unsigned char kWords[];
extern const std::size_t kWordsBytes;
extern const std::uint32_t kWordCount;
extern const std::uint32_t kList[];
extern const Prefix kPrefix[];
extern const std::uint32_t kPrefixCount;
extern const SizeOverride kMapSize[];
extern const std::uint32_t kMapSizeCount;
extern const SizeOverride kListSize[];
extern const std::uint32_t kListSizeCount;

}  // namespace jscdata
}  // namespace js8
}  // namespace dec

#endif
