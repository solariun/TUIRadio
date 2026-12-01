// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraPhrases.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  VARA shortens text with a fixed list of phrases and bit codes, arranged
//  in eight "books" (a code read in one book may switch to another).  That
//  list is not drawn from a seed, so it cannot be worked out from an
//  arbitrary signal; it is learned from messages sent twice, once plain and
//  once compressed (the lesson recording, lessons.flac).  This file holds:
//
//    Phrases       the phrase list: load / save its file (phrases.bin) and
//                  expand a compressed payload with it;
//    learnPhrases  the learner: from the data frames of the lesson
//                  recording, in the order sent, the 515-entry list;
//    zlibPack / zlibUnpack / gunzip   the little of RFC 1950-1952 the
//                  phrase file and files carried in a transmission need.
//
//  The phrase file
//  ---------------
//  zlib-packed JSON (compression level 9): a list with one decoding tree
//  per book, in the order of the three bits that open a compressed payload.
//  A branch is [after a 0 bit, after a 1 bit]; a leaf is [phrase, next
//  book], where the phrase is null for a code that only changes book and
//  next book 0 means stay; a book with no entries is null.  Phrases are
//  Latin-1 text written with JSON's ASCII escapes.  save() writes exactly
//  the bytes the original's learn_phrases.py writes (its zlib.compress at
//  level 9 is reproduced bit for bit), so a list learned here and one
//  learned there are the same file.
//
//  How it fits in
//  --------------
//  A C++11 port of learn_phrases.py and of load_dictionary / decompress
//  in vara_turbo_decode.py (vara-by-ear, github.com/whatthebaud/vara-by-ear,
//  MIT).  The radio receivers stay out of here: the learner takes the
//  frames' bytes, whoever decoded them.  VaraPayload uses Phrases to expand
//  compressed frames and gunzip for carried files.
//
//  Contributing
//  ------------
//  Codes are strings of '0' and '1', the first bit sent first.  Every
//  phrase is raw bytes (Latin-1), never UTF-8: make text printable only
//  where it is shown (VaraPayload does).  The learner depends on the order
//  in which entries were learned (a book is searched in that order), so a
//  Book keeps it.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARAPHRASES_H
#define TUIRADIO_DECODERS_VARA_VARAPHRASES_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "VaraTypes.h"

namespace dec {
namespace vara {

// One entry of a book: what a code stands for.
struct PhraseEntry {
    PhraseEntry() : next(0) {}
    std::string phrase;  // Latin-1 bytes; empty for a code that only changes book
    int next;            // the book read after it (1-based), 0 to stay
};

class Phrases {
public:
    // The phrase file's bytes -> the list.  False (and why) when they are not
    // one; the list is then left empty.
    bool load(const std::string& fileBytes, std::string& error);
    // The phrase file's bytes (see above).
    std::string save() const;

    std::size_t size() const;   // entries in all books
    int books() const;          // books holding at least one entry
    bool empty() const { return size() == 0; }
    void clear() {
        books_.clear();
        longest_ = 0;
    }

    // Expands a compressed payload: the bits after the trailing run of equal
    // bits is dropped (it pads the last byte); the first three choose the
    // book.  False when the list is empty or the payload does not start as
    // a compressed one should.  Otherwise `out` holds the text and `whole`
    // says whether every code was known (else `out` is what came before the
    // first unknown one).
    bool expand(const std::uint8_t* payload, std::size_t n, std::string& out, bool& whole) const;

    // ---- for the learner (and tests) ----
    // Adds (or replaces) an entry of book 1..8; a book's entries keep the
    // order they were added in.
    void add(int book, const std::string& code, const PhraseEntry& entry);
    // The entries of a book in the order added (empty for a book not held).
    const std::vector<std::pair<std::string, PhraseEntry> >& book(int number) const;

private:
    struct Book {
        std::vector<std::pair<std::string, PhraseEntry> > entries;  // in the order added
        std::map<std::string, std::size_t> index;                    // code -> entries[i]
    };
    std::vector<Book> books_;  // books_[0] is book 1
    std::size_t longest_ = 0;  // the longest code, in bits
};

// Learns the phrase list from the data frames of a lesson recording: each
// frame's bytes (checksum included), in the order sent.  Plain frames are
// collected as text; each compressed frame is the compressed form of the
// text collected since the one before.  `say` (may be empty) receives the
// progress lines the original prints: the count of frames and text, and a
// line for each frame that could not be fully learned from.  Returns false
// when nothing could be learned (then `out` is empty).
bool learnPhrases(const std::vector<std::vector<std::uint8_t> >& lessonFrames, Phrases& out,
                  const std::function<void(const std::string&)>& say);

// The frames of a decoded lesson recording that the learner reads, as the
// original's learn_phrases.py picks them: the 2300 Hz data frames of levels
// 10 to 14, in time order.  Anything else (the lesson recording also holds
// three 500 Hz broadcasts) would be taken for lesson text and spoil it.
// The original reads them with the plain OFDM receiver only.
std::vector<std::vector<std::uint8_t> > lessonFramesOf(const std::vector<Event>& events);

// ---- deflate helpers --------------------------------------------------------
// zlib stream (RFC 1950) -> its contents; false if malformed, its checksum
// fails, or it would expand beyond maxOut bytes.
bool zlibUnpack(const std::string& in, std::string& out, std::size_t maxOut);
// Contents -> the zlib stream zlib 1.2.x's compress2(level 9) writes, byte
// for byte (the same matcher, lazy evaluation and Huffman tree building).
std::string zlibPack(const std::string& in);
// gzip data (RFC 1952, any number of members, zero padding between them) ->
// its contents, as Python's gzip.decompress reads it; false if it does not
// unpack, a member's CRC or length is wrong, or beyond maxOut bytes.
bool gunzip(const std::string& in, std::string& out, std::size_t maxOut);

}  // namespace vara
}  // namespace dec

#endif
