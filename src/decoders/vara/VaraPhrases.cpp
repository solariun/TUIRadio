// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraPhrases.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The phrase list of VaraPhrases.h: its file (zlib + JSON), expanding a
//  compressed payload, the learner, and the deflate helpers they need.
//
//  How it fits in
//  --------------
//  C++11 port of learn_phrases.py and of load_dictionary / decompress in
//  vara_turbo_decode.py (vara-by-ear, MIT).  The deflate writer follows
//  zlib 1.2.x's deflate_slow / trees.c closely, because the phrase file the
//  original writes is zlib.compress(json, 9) and a list learned here must
//  be the same file, byte for byte.
//
//  Contributing
//  ------------
//  The scratch checks compare save() with the original's phrases.bin and
//  the learner's output with its 515 entries; any change to the deflate
//  writer, the JSON writer or the learner's search order must keep them
//  identical.
// ============================================================================
#include "VaraPhrases.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace dec {
namespace vara {

namespace {

// ------------------------------------------------------------ checksums --

std::uint32_t adler32(const std::string& s) {
    std::uint32_t a = 1, b = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        a = (a + static_cast<std::uint8_t>(s[i])) % 65521;
        b = (b + a) % 65521;
    }
    return (b << 16) | a;
}

struct Crc32Table {
    std::uint32_t t[256];
    Crc32Table() {
        for (std::uint32_t n = 0; n < 256; ++n) {
            std::uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[n] = c;
        }
    }
};

std::uint32_t crc32(const std::string& s) {
    static const Crc32Table table;  // built once (thread-safe in C++11)
    std::uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < s.size(); ++i) c = table.t[(c ^ static_cast<std::uint8_t>(s[i])) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

// --------------------------------------------------------------- inflate --
// A raw deflate reader after Mark Adler's puff: canonical Huffman decoding
// one bit at a time.  It reports how many input bytes the stream used, so
// that a gzip member's trailer and the next member can be found.

struct Huffman {
    short count[16];
    short symbol[320];
};

struct Inflater {
    const std::uint8_t* in;
    std::size_t n, pos;
    std::uint32_t bitbuf;
    int bitcnt;
    std::string* out;
    std::size_t maxOut;
    bool err;

    int bits(int need) {
        std::uint32_t val = bitbuf;
        while (bitcnt < need) {
            if (pos >= n) {
                err = true;
                return 0;
            }
            val |= static_cast<std::uint32_t>(in[pos++]) << bitcnt;
            bitcnt += 8;
        }
        bitbuf = val >> need;
        bitcnt -= need;
        return static_cast<int>(val & ((1u << need) - 1));
    }
    int decode(const Huffman& h) {
        int code = 0, first = 0, index = 0;
        for (int len = 1; len < 16; ++len) {
            code |= bits(1);
            if (err) return -1;
            const int count = h.count[len];
            if (code - count < first) return h.symbol[index + (code - first)];
            index += count;
            first += count;
            first <<= 1;
            code <<= 1;
        }
        return -1;  // ran out of codes
    }
};

// Builds a decoding table; returns 0 for a complete code, > 0 for an
// incomplete one, < 0 for an over-subscribed one.
int construct(Huffman& h, const short* length, int n) {
    for (int len = 0; len < 16; ++len) h.count[len] = 0;
    for (int s = 0; s < n; ++s) h.count[length[s]]++;
    if (h.count[0] == n) return 0;
    int left = 1;
    for (int len = 1; len < 16; ++len) {
        left <<= 1;
        left -= h.count[len];
        if (left < 0) return left;
    }
    short offs[16];
    offs[1] = 0;
    for (int len = 1; len < 15; ++len) offs[len + 1] = static_cast<short>(offs[len] + h.count[len]);
    for (int s = 0; s < n; ++s)
        if (length[s] != 0) h.symbol[offs[length[s]]++] = static_cast<short>(s);
    return left;
}

bool codes(Inflater& s, const Huffman& lencode, const Huffman& distcode) {
    static const short lens[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                   31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static const short lext[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static const short dists[30] = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,   33,   49,   65,    97,    129,
                                    193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    static const short dext[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
    for (;;) {
        int symbol = s.decode(lencode);
        if (symbol < 0 || s.err) return false;
        if (symbol < 256) {
            if (s.out->size() >= s.maxOut) return false;
            s.out->push_back(static_cast<char>(symbol));
        } else if (symbol == 256) {
            return true;
        } else {
            symbol -= 257;
            if (symbol >= 29) return false;
            const int len = lens[symbol] + s.bits(lext[symbol]);
            const int ds = s.decode(distcode);
            if (ds < 0 || ds >= 30 || s.err) return false;
            const std::size_t dist = static_cast<std::size_t>(dists[ds] + s.bits(dext[ds]));
            if (s.err || dist > s.out->size() || s.out->size() + static_cast<std::size_t>(len) > s.maxOut) return false;
            for (int i = 0; i < len; ++i) s.out->push_back((*s.out)[s.out->size() - dist]);
        }
    }
}

// Raw deflate at in[0..n) -> out; `used` is the bytes the stream took.
bool inflateRaw(const std::uint8_t* in, std::size_t n, std::string& out, std::size_t maxOut, std::size_t& used) {
    Inflater s = {in, n, 0, 0, 0, &out, maxOut, false};
    int last;
    do {
        last = s.bits(1);
        const int type = s.bits(2);
        if (s.err) return false;
        if (type == 0) {  // stored: aligned to a byte, length and its complement
            s.bitbuf = 0;
            s.bitcnt = 0;
            if (s.pos + 4 > n) return false;
            const unsigned len = in[s.pos] | (in[s.pos + 1] << 8);
            const unsigned nlen = in[s.pos + 2] | (in[s.pos + 3] << 8);
            s.pos += 4;
            if (len != (~nlen & 0xffff) || s.pos + len > n || out.size() + len > maxOut) return false;
            out.append(reinterpret_cast<const char*>(in + s.pos), len);
            s.pos += len;
        } else if (type == 1) {  // the fixed codes
            Huffman lc, dc;
            short lengths[320];
            int sym = 0;
            for (; sym < 144; ++sym) lengths[sym] = 8;
            for (; sym < 256; ++sym) lengths[sym] = 9;
            for (; sym < 280; ++sym) lengths[sym] = 7;
            for (; sym < 288; ++sym) lengths[sym] = 8;
            construct(lc, lengths, 288);
            for (sym = 0; sym < 30; ++sym) lengths[sym] = 5;
            construct(dc, lengths, 30);
            if (!codes(s, lc, dc)) return false;
        } else if (type == 2) {  // codes sent with the block
            static const short order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
            short lengths[320];
            const int nlen = s.bits(5) + 257, ndist = s.bits(5) + 1, ncode = s.bits(4) + 4;
            if (s.err || nlen > 286 || ndist > 30) return false;
            int index = 0;
            for (; index < ncode; ++index) lengths[order[index]] = static_cast<short>(s.bits(3));
            for (; index < 19; ++index) lengths[order[index]] = 0;
            if (s.err) return false;
            Huffman lc, dc;
            if (construct(lc, lengths, 19) != 0) return false;  // the code-length code must be complete
            index = 0;
            while (index < nlen + ndist) {
                int symbol = s.decode(lc);
                if (symbol < 0 || s.err) return false;
                if (symbol < 16) {
                    lengths[index++] = static_cast<short>(symbol);
                } else {
                    short len = 0;
                    int times;
                    if (symbol == 16) {
                        if (index == 0) return false;
                        len = lengths[index - 1];
                        times = 3 + s.bits(2);
                    } else if (symbol == 17) {
                        times = 3 + s.bits(3);
                    } else {
                        times = 11 + s.bits(7);
                    }
                    if (s.err || index + times > nlen + ndist) return false;
                    while (times--) lengths[index++] = len;
                }
            }
            if (lengths[256] == 0) return false;  // no end-of-block code
            int e = construct(lc, lengths, nlen);
            if (e < 0 || (e > 0 && nlen != lc.count[0] + lc.count[1])) return false;
            e = construct(dc, lengths + nlen, ndist);
            if (e < 0 || (e > 0 && ndist != dc.count[0] + dc.count[1])) return false;
            if (!codes(s, lc, dc)) return false;
        } else {
            return false;
        }
    } while (!last);
    used = s.pos;
    return true;
}

// --------------------------------------------------------------- deflate --
// zlib 1.2.x at level 9 (deflate_slow: lazy matching, chains of 4096, good
// match 32, nice and lazy 258; window 32 KiB, hash 15 bits; blocks of at
// most 16383 symbols) and trees.c (heap-built Huffman trees with zlib's
// tie-breaking and its length-limiting fix-up; stored, fixed or dynamic
// block, whichever its estimate says is smallest).  Following it to the bit
// is what makes the phrase file identical to the original's.

const int kLengthCodes = 29, kLiterals = 256, kLCodes = kLiterals + 1 + kLengthCodes, kDCodes = 30, kBLCodes = 19;
const int kHeapSize = 2 * kLCodes + 1, kMaxBits = 15, kMaxBLBits = 7, kEndBlock = 256;
const int kRep3to6 = 16, kRepZ3to10 = 17, kRepZ11to138 = 18;
const unsigned kMinMatch = 3, kMaxMatch = 258, kMinLookahead = kMaxMatch + kMinMatch + 1;
const unsigned kWSize = 32768, kWMask = kWSize - 1, kMaxDist = kWSize - kMinLookahead;
const unsigned kHashBits = 15, kHashMask = (1u << kHashBits) - 1, kHashShift = (kHashBits + kMinMatch - 1) / kMinMatch;
const unsigned kGoodMatch = 32, kMaxLazy = 258, kNiceMatch = 258, kMaxChain = 4096, kTooFar = 4096;
const std::size_t kSymLimit = 16384 - 1;  // lit_bufsize - 1 symbols per block (memLevel 8)

const int kExtraLBits[kLengthCodes] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
const int kExtraDBits[kDCodes] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
const int kExtraBLBits[kBLCodes] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 3, 7};
const int kBLOrder[kBLCodes] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};

unsigned reverseBits(unsigned code, int len) {
    unsigned res = 0;
    do {
        res |= code & 1;
        code >>= 1;
        res <<= 1;
    } while (--len > 0);
    return res >> 1;
}

// A Huffman tree as trees.c keeps it: leaves first, inner nodes after.
struct Tree {
    std::vector<unsigned> freq, code, dad, len;
    explicit Tree(std::size_t size) : freq(size, 0), code(size, 0), dad(size, 0), len(size, 0) {}
};

void genCodes(Tree& tree, int maxCode, const int* blCount) {
    unsigned next[kMaxBits + 1];
    unsigned code = 0;
    for (int bits = 1; bits <= kMaxBits; ++bits) {
        code = (code + static_cast<unsigned>(blCount[bits - 1])) << 1;
        next[bits] = code;
    }
    for (int n = 0; n <= maxCode; ++n) {
        const unsigned len = tree.len[n];
        if (len == 0) continue;
        tree.code[n] = reverseBits(next[len]++, static_cast<int>(len));
    }
}

struct StaticTables {
    unsigned char lengthCode[256];
    unsigned char distCode[512];
    int baseLength[kLengthCodes];
    int baseDist[kDCodes];
    Tree ltree, dtree;
    StaticTables() : ltree(kLCodes + 2), dtree(kDCodes) {
        int length = 0, code;
        for (code = 0; code < kLengthCodes - 1; ++code) {
            baseLength[code] = length;
            for (int n = 0; n < (1 << kExtraLBits[code]); ++n) lengthCode[length++] = static_cast<unsigned char>(code);
        }
        baseLength[kLengthCodes - 1] = 0;
        lengthCode[length - 1] = static_cast<unsigned char>(code);  // length 258 has a code of its own
        int dist = 0;
        for (code = 0; code < 16; ++code) {
            baseDist[code] = dist;
            for (int n = 0; n < (1 << kExtraDBits[code]); ++n) distCode[dist++] = static_cast<unsigned char>(code);
        }
        dist >>= 7;
        for (; code < kDCodes; ++code) {
            baseDist[code] = dist << 7;
            for (int n = 0; n < (1 << (kExtraDBits[code] - 7)); ++n) distCode[256 + dist++] = static_cast<unsigned char>(code);
        }
        int blCount[kMaxBits + 1] = {0};
        int n = 0;
        while (n <= 143) ltree.len[n++] = 8, blCount[8]++;
        while (n <= 255) ltree.len[n++] = 9, blCount[9]++;
        while (n <= 279) ltree.len[n++] = 7, blCount[7]++;
        while (n <= 287) ltree.len[n++] = 8, blCount[8]++;
        genCodes(ltree, kLCodes + 1, blCount);
        for (n = 0; n < kDCodes; ++n) {
            dtree.len[n] = 5;
            dtree.code[n] = reverseBits(static_cast<unsigned>(n), 5);
        }
    }
    unsigned dCode(unsigned dist) const { return dist < 256 ? distCode[dist] : distCode[256 + (dist >> 7)]; }
};

const StaticTables& statics() {
    static const StaticTables t;
    return t;
}

struct TreeDesc {
    Tree* tree;
    int maxCode;
    const Tree* stree;   // the static tree, or null
    const int* extra;    // extra bits per code
    int extraBase;       // first code with extra bits
    int elems;
    int maxLength;
};

class Deflater {
public:
    explicit Deflater(const std::string& in)
        : n_(static_cast<unsigned>(in.size())), win_(in.size() + 2 * kMaxMatch + 8, 0), head_(1u << kHashBits, 0),
          prev_(kWSize, 0), dyn_l_(kHeapSize), dyn_d_(2 * kDCodes + 1), bl_(2 * kBLCodes + 1) {
        if (!in.empty()) std::memcpy(&win_[0], in.data(), in.size());
    }

    // The deflate stream (no zlib header or trailer).
    std::string run() {
        const StaticTables& st = statics();
        lDesc_ = TreeDesc{&dyn_l_, 0, &st.ltree, kExtraLBits, kLiterals + 1, kLCodes, kMaxBits};
        dDesc_ = TreeDesc{&dyn_d_, 0, &st.dtree, kExtraDBits, 0, kDCodes, kMaxBits};
        blDesc_ = TreeDesc{&bl_, 0, 0, kExtraBLBits, 0, kBLCodes, kMaxBLBits};
        initBlock();
        unsigned strstart = 0, lookahead = n_, matchStart = 0, prevMatch = 0, prevLength = 0, matchLength = kMinMatch - 1;
        long blockStart = 0;
        bool matchAvailable = false;
        // The rolling hash of three bytes reduces to this (the shift pushes the oldest byte out).
        while (lookahead != 0) {
            unsigned hashHead = 0;
            if (lookahead >= kMinMatch) hashHead = insert(strstart);
            prevLength = matchLength, prevMatch = matchStart;
            matchLength = kMinMatch - 1;
            if (hashHead != 0 && prevLength < kMaxLazy && strstart - hashHead <= kMaxDist) {
                matchLength = longestMatch(hashHead, strstart, lookahead, prevLength, matchStart);
                if (matchLength <= 5 && matchLength == kMinMatch && strstart - matchStart > kTooFar) matchLength = kMinMatch - 1;
            }
            if (prevLength >= kMinMatch && matchLength <= prevLength) {
                const unsigned maxInsert = strstart + lookahead - kMinMatch;
                const bool flush = tally(strstart - 1 - prevMatch, prevLength - kMinMatch);
                lookahead -= prevLength - 1;
                prevLength -= 2;
                do {
                    if (++strstart <= maxInsert) insert(strstart);
                } while (--prevLength != 0);
                matchAvailable = false;
                matchLength = kMinMatch - 1;
                ++strstart;
                if (flush) {
                    flushBlock(blockStart, strstart, false);
                    blockStart = strstart;
                }
            } else if (matchAvailable) {
                if (tally(0, win_[strstart - 1])) {
                    flushBlock(blockStart, strstart, false);
                    blockStart = strstart;
                }
                ++strstart;
                --lookahead;
            } else {
                matchAvailable = true;
                ++strstart;
                --lookahead;
            }
        }
        if (matchAvailable) tally(0, win_[strstart - 1]);
        flushBlock(blockStart, strstart, true);
        return out_;
    }

private:
    unsigned n_;
    std::vector<std::uint8_t> win_;  // the input, then zeros (zlib zeroes what lies past it)
    std::vector<unsigned> head_, prev_;
    std::vector<std::pair<unsigned, unsigned> > syms_;  // (distance or 0, literal or length - 3)
    Tree dyn_l_, dyn_d_, bl_;
    TreeDesc lDesc_, dDesc_, blDesc_;
    unsigned long optLen_ = 0, staticLen_ = 0;
    int heap_[kHeapSize];
    int heapLen_ = 0, heapMax_ = 0;
    unsigned char depth_[kHeapSize];
    int blCount_[kMaxBits + 1];
    std::string out_;
    std::uint32_t bitBuf_ = 0;
    int bitCount_ = 0;

    unsigned hashAt(unsigned p) const {
        return ((static_cast<unsigned>(win_[p]) << (2 * kHashShift)) ^ (static_cast<unsigned>(win_[p + 1]) << kHashShift) ^ win_[p + 2]) &
               kHashMask;
    }
    unsigned insert(unsigned p) {
        const unsigned h = hashAt(p);
        const unsigned was = head_[h];
        prev_[p & kWMask] = was;
        head_[h] = p;
        return was;
    }

    unsigned longestMatch(unsigned cur, unsigned strstart, unsigned lookahead, unsigned prevLength, unsigned& matchStart) {
        unsigned chain = kMaxChain;
        unsigned best = prevLength;
        unsigned nice = kNiceMatch;
        const unsigned limit = strstart > kMaxDist ? strstart - kMaxDist : 0;
        const std::uint8_t* scan = &win_[strstart];
        std::uint8_t scanEnd1 = scan[best - 1], scanEnd = scan[best];
        if (prevLength >= kGoodMatch) chain >>= 2;
        if (nice > lookahead) nice = lookahead;
        do {
            const std::uint8_t* match = &win_[cur];
            // The third byte needs no test: equal hashes and equal first two bytes imply it.
            if (match[best] != scanEnd || match[best - 1] != scanEnd1 || match[0] != scan[0] || match[1] != scan[1]) continue;
            unsigned len = 3;
            while (len < kMaxMatch && scan[len] == match[len]) ++len;
            if (len > best) {
                matchStart = cur;
                best = len;
                if (len >= nice) break;
                scanEnd1 = scan[best - 1];
                scanEnd = scan[best];
            }
        } while ((cur = prev_[cur & kWMask]) > limit && --chain != 0);
        return best <= lookahead ? best : lookahead;
    }

    bool tally(unsigned dist, unsigned lc) {
        const StaticTables& st = statics();
        syms_.push_back(std::make_pair(dist, lc));
        if (dist == 0) {
            dyn_l_.freq[lc]++;
        } else {
            dyn_l_.freq[st.lengthCode[lc] + kLiterals + 1]++;
            dyn_d_.freq[st.dCode(dist - 1)]++;
        }
        return syms_.size() == kSymLimit;
    }

    void initBlock() {
        for (int n = 0; n < kLCodes; ++n) dyn_l_.freq[n] = 0;
        for (int n = 0; n < kDCodes; ++n) dyn_d_.freq[n] = 0;
        for (int n = 0; n < kBLCodes; ++n) bl_.freq[n] = 0;
        dyn_l_.freq[kEndBlock] = 1;
        optLen_ = staticLen_ = 0;
        syms_.clear();
    }

    // ---- bits out, first bit in the low end of each byte ----
    void sendBits(unsigned value, int length) {
        bitBuf_ |= value << bitCount_;
        bitCount_ += length;
        while (bitCount_ >= 8) {
            out_.push_back(static_cast<char>(bitBuf_ & 0xFF));
            bitBuf_ >>= 8;
            bitCount_ -= 8;
        }
    }
    void sendCode(int c, const Tree& tree) { sendBits(tree.code[c], static_cast<int>(tree.len[c])); }
    void windup() {
        if (bitCount_ > 0) out_.push_back(static_cast<char>(bitBuf_ & 0xFF));
        bitBuf_ = 0;
        bitCount_ = 0;
    }

    // ---- trees.c ----
    bool smaller(const Tree& tree, int n, int m) const {
        return tree.freq[n] < tree.freq[m] || (tree.freq[n] == tree.freq[m] && depth_[n] <= depth_[m]);
    }
    void downHeap(const Tree& tree, int k) {
        const int v = heap_[k];
        int j = k << 1;
        while (j <= heapLen_) {
            if (j < heapLen_ && smaller(tree, heap_[j + 1], heap_[j])) ++j;
            if (smaller(tree, v, heap_[j])) break;
            heap_[k] = heap_[j];
            k = j;
            j <<= 1;
        }
        heap_[k] = v;
    }

    void genBitlen(TreeDesc& desc) {
        Tree& tree = *desc.tree;
        int overflow = 0;
        for (int bits = 0; bits <= kMaxBits; ++bits) blCount_[bits] = 0;
        tree.len[heap_[heapMax_]] = 0;  // the root
        int h;
        for (h = heapMax_ + 1; h < kHeapSize; ++h) {
            const int n = heap_[h];
            int bits = static_cast<int>(tree.len[tree.dad[n]]) + 1;
            if (bits > desc.maxLength) bits = desc.maxLength, ++overflow;
            tree.len[n] = static_cast<unsigned>(bits);
            if (n > desc.maxCode) continue;  // not a leaf
            blCount_[bits]++;
            int xbits = 0;
            if (n >= desc.extraBase) xbits = desc.extra[n - desc.extraBase];
            const unsigned long f = tree.freq[n];
            optLen_ += f * static_cast<unsigned>(bits + xbits);
            if (desc.stree) staticLen_ += f * (desc.stree->len[n] + static_cast<unsigned>(xbits));
        }
        if (overflow == 0) return;
        // Too long: move leaves up from the deepest level, as zlib does.
        do {
            int bits = desc.maxLength - 1;
            while (blCount_[bits] == 0) --bits;
            blCount_[bits]--;
            blCount_[bits + 1] += 2;
            blCount_[desc.maxLength]--;
            overflow -= 2;
        } while (overflow > 0);
        for (int bits = desc.maxLength; bits != 0; --bits) {
            int count = blCount_[bits];
            while (count != 0) {
                const int m = heap_[--h];
                if (m > desc.maxCode) continue;
                if (tree.len[m] != static_cast<unsigned>(bits)) {
                    optLen_ += (static_cast<unsigned long>(bits) - tree.len[m]) * tree.freq[m];
                    tree.len[m] = static_cast<unsigned>(bits);
                }
                --count;
            }
        }
    }

    void buildTree(TreeDesc& desc) {
        Tree& tree = *desc.tree;
        int maxCode = -1;
        heapLen_ = 0;
        heapMax_ = kHeapSize;
        for (int n = 0; n < desc.elems; ++n) {
            if (tree.freq[n] != 0) {
                heap_[++heapLen_] = maxCode = n;
                depth_[n] = 0;
            } else {
                tree.len[n] = 0;
            }
        }
        // At least two codes, even if fewer symbols occur.
        while (heapLen_ < 2) {
            const int node = heap_[++heapLen_] = (maxCode < 2 ? ++maxCode : 0);
            tree.freq[node] = 1;
            depth_[node] = 0;
            optLen_--;
            if (desc.stree) staticLen_ -= desc.stree->len[node];
        }
        desc.maxCode = maxCode;
        for (int n = heapLen_ / 2; n >= 1; --n) downHeap(tree, n);
        int node = desc.elems;
        do {
            const int n = heap_[1];
            heap_[1] = heap_[heapLen_--];
            downHeap(tree, 1);
            const int m = heap_[1];
            heap_[--heapMax_] = n;
            heap_[--heapMax_] = m;
            tree.freq[node] = tree.freq[n] + tree.freq[m];
            depth_[node] = static_cast<unsigned char>((depth_[n] >= depth_[m] ? depth_[n] : depth_[m]) + 1);
            tree.dad[n] = tree.dad[m] = static_cast<unsigned>(node);
            heap_[1] = node++;
            downHeap(tree, 1);
        } while (heapLen_ >= 2);
        heap_[--heapMax_] = heap_[1];
        genBitlen(desc);
        genCodes(tree, maxCode, blCount_);
    }

    void scanTree(Tree& tree, int maxCode) {
        int prevlen = -1, nextlen = static_cast<int>(tree.len[0]), count = 0, maxCount = 7, minCount = 4;
        if (nextlen == 0) maxCount = 138, minCount = 3;
        tree.len[maxCode + 1] = 0xffff;  // guard
        for (int n = 0; n <= maxCode; ++n) {
            const int curlen = nextlen;
            nextlen = static_cast<int>(tree.len[n + 1]);
            if (++count < maxCount && curlen == nextlen) continue;
            if (count < minCount) {
                bl_.freq[curlen] += static_cast<unsigned>(count);
            } else if (curlen != 0) {
                if (curlen != prevlen) bl_.freq[curlen]++;
                bl_.freq[kRep3to6]++;
            } else if (count <= 10) {
                bl_.freq[kRepZ3to10]++;
            } else {
                bl_.freq[kRepZ11to138]++;
            }
            count = 0;
            prevlen = curlen;
            if (nextlen == 0) maxCount = 138, minCount = 3;
            else if (curlen == nextlen) maxCount = 6, minCount = 3;
            else maxCount = 7, minCount = 4;
        }
    }

    void sendTree(const Tree& tree, int maxCode) {
        int prevlen = -1, nextlen = static_cast<int>(tree.len[0]), count = 0, maxCount = 7, minCount = 4;
        if (nextlen == 0) maxCount = 138, minCount = 3;
        for (int n = 0; n <= maxCode; ++n) {
            const int curlen = nextlen;
            nextlen = static_cast<int>(tree.len[n + 1]);
            if (++count < maxCount && curlen == nextlen) continue;
            if (count < minCount) {
                do sendCode(curlen, bl_);
                while (--count != 0);
            } else if (curlen != 0) {
                if (curlen != prevlen) {
                    sendCode(curlen, bl_);
                    --count;
                }
                sendCode(kRep3to6, bl_);
                sendBits(static_cast<unsigned>(count - 3), 2);
            } else if (count <= 10) {
                sendCode(kRepZ3to10, bl_);
                sendBits(static_cast<unsigned>(count - 3), 3);
            } else {
                sendCode(kRepZ11to138, bl_);
                sendBits(static_cast<unsigned>(count - 11), 7);
            }
            count = 0;
            prevlen = curlen;
            if (nextlen == 0) maxCount = 138, minCount = 3;
            else if (curlen == nextlen) maxCount = 6, minCount = 3;
            else maxCount = 7, minCount = 4;
        }
    }

    int buildBlTree() {
        scanTree(dyn_l_, lDesc_.maxCode);
        scanTree(dyn_d_, dDesc_.maxCode);
        buildTree(blDesc_);
        int maxBlIndex;
        for (maxBlIndex = kBLCodes - 1; maxBlIndex >= 3; --maxBlIndex)
            if (bl_.len[kBLOrder[maxBlIndex]] != 0) break;
        optLen_ += 3 * (static_cast<unsigned long>(maxBlIndex) + 1) + 5 + 5 + 4;
        return maxBlIndex;
    }

    void compressBlock(const Tree& ltree, const Tree& dtree) {
        const StaticTables& st = statics();
        for (std::size_t i = 0; i < syms_.size(); ++i) {
            unsigned dist = syms_[i].first, lc = syms_[i].second;
            if (dist == 0) {
                sendCode(static_cast<int>(lc), ltree);
            } else {
                unsigned code = st.lengthCode[lc];
                sendCode(static_cast<int>(code + kLiterals + 1), ltree);
                int extra = kExtraLBits[code];
                if (extra != 0) sendBits(lc - static_cast<unsigned>(st.baseLength[code]), extra);
                --dist;
                code = st.dCode(dist);
                sendCode(static_cast<int>(code), dtree);
                extra = kExtraDBits[code];
                if (extra != 0) sendBits(dist - static_cast<unsigned>(st.baseDist[code]), extra);
            }
        }
        sendCode(kEndBlock, ltree);
    }

    void flushBlock(long blockStart, unsigned strstart, bool last) {
        const unsigned long storedLen = strstart - static_cast<unsigned long>(blockStart);
        buildTree(lDesc_);
        buildTree(dDesc_);
        const int maxBlIndex = buildBlTree();
        unsigned long optLenb = (optLen_ + 3 + 7) >> 3;
        const unsigned long staticLenb = (staticLen_ + 3 + 7) >> 3;
        if (staticLenb <= optLenb) optLenb = staticLenb;
        if (storedLen + 4 <= optLenb) {
            sendBits(last ? 1u : 0u, 3);  // stored block
            windup();
            out_.push_back(static_cast<char>(storedLen & 0xFF));
            out_.push_back(static_cast<char>((storedLen >> 8) & 0xFF));
            out_.push_back(static_cast<char>(~storedLen & 0xFF));
            out_.push_back(static_cast<char>((~storedLen >> 8) & 0xFF));
            out_.append(reinterpret_cast<const char*>(&win_[0]) + blockStart, storedLen);
        } else if (staticLenb == optLenb) {
            sendBits((1u << 1) + (last ? 1u : 0u), 3);
            compressBlock(statics().ltree, statics().dtree);
        } else {
            sendBits((2u << 1) + (last ? 1u : 0u), 3);
            const int lcodes = lDesc_.maxCode + 1, dcodes = dDesc_.maxCode + 1, blcodes = maxBlIndex + 1;
            sendBits(static_cast<unsigned>(lcodes - 257), 5);
            sendBits(static_cast<unsigned>(dcodes - 1), 5);
            sendBits(static_cast<unsigned>(blcodes - 4), 4);
            for (int rank = 0; rank < blcodes; ++rank) sendBits(bl_.len[kBLOrder[rank]], 3);
            sendTree(dyn_l_, lcodes - 1);
            sendTree(dyn_d_, dcodes - 1);
            compressBlock(dyn_l_, dyn_d_);
        }
        initBlock();
        if (last) windup();
    }
};

// Plain stored blocks: what zlibPack writes for input too long for the
// exact emulation above (which keeps the whole input in one window).
std::string storedBlocks(const std::string& in) {
    std::string out;
    std::size_t at = 0;
    do {
        const std::size_t len = std::min<std::size_t>(65535, in.size() - at);
        const bool last = at + len == in.size();
        out.push_back(static_cast<char>(last ? 1 : 0));
        out.push_back(static_cast<char>(len & 0xFF));
        out.push_back(static_cast<char>((len >> 8) & 0xFF));
        out.push_back(static_cast<char>(~len & 0xFF));
        out.push_back(static_cast<char>((~len >> 8) & 0xFF));
        out.append(in, at, len);
        at += len;
    } while (at < in.size());
    return out;
}

// ------------------------------------------------------------------ JSON --
// Just what the phrase file uses: lists, null, whole numbers and strings.

struct Json {
    enum Kind { Null, Number, String, List } kind;
    long long number;
    std::string text;  // Latin-1 (a code point above 255 is refused)
    std::vector<Json> items;
    Json() : kind(Null), number(0) {}
};

class JsonReader {
public:
    explicit JsonReader(const std::string& s) : s_(s), at_(0) {}
    bool read(Json& out, std::string& error) {
        if (!value(out, 0)) {
            error = error_.empty() ? "malformed JSON" : error_;
            return false;
        }
        space();
        if (at_ != s_.size()) {
            error = "malformed JSON (text after the list)";
            return false;
        }
        return true;
    }

private:
    const std::string& s_;
    std::size_t at_;
    std::string error_;

    void space() {
        while (at_ < s_.size() && (s_[at_] == ' ' || s_[at_] == '\t' || s_[at_] == '\n' || s_[at_] == '\r')) ++at_;
    }
    bool literal(const char* word) {
        const std::size_t n = std::strlen(word);
        if (s_.compare(at_, n, word) != 0) return false;
        at_ += n;
        return true;
    }
    bool value(Json& out, int depth) {
        if (depth > 64) {
            error_ = "the phrase file nests too deeply";
            return false;
        }
        space();
        if (at_ >= s_.size()) return false;
        const char c = s_[at_];
        if (c == 'n') {
            out.kind = Json::Null;
            return literal("null");
        }
        if (c == '[') {
            ++at_;
            out.kind = Json::List;
            space();
            if (at_ < s_.size() && s_[at_] == ']') {
                ++at_;
                return true;
            }
            for (;;) {
                out.items.push_back(Json());
                if (!value(out.items.back(), depth + 1)) return false;
                space();
                if (at_ >= s_.size()) return false;
                if (s_[at_] == ',') {
                    ++at_;
                    continue;
                }
                if (s_[at_] == ']') {
                    ++at_;
                    return true;
                }
                return false;
            }
        }
        if (c == '"') return string(out);
        if (c == '-' || (c >= '0' && c <= '9')) {
            out.kind = Json::Number;
            bool negative = false;
            if (c == '-') negative = true, ++at_;
            const std::size_t first = at_;
            long long v = 0;
            while (at_ < s_.size() && s_[at_] >= '0' && s_[at_] <= '9') {
                if (v > 1000000000LL) return false;
                v = v * 10 + (s_[at_++] - '0');
            }
            if (at_ == first) return false;
            if (at_ < s_.size() && (s_[at_] == '.' || s_[at_] == 'e' || s_[at_] == 'E')) {
                error_ = "the phrase file holds a number that is not whole";
                return false;
            }
            out.number = negative ? -v : v;
            return true;
        }
        error_ = "the phrase file holds something other than lists, strings, numbers and null";
        return false;
    }
    static int hexValue(char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }
    bool string(Json& out) {
        out.kind = Json::String;
        ++at_;
        for (;;) {
            if (at_ >= s_.size()) return false;
            unsigned char c = static_cast<unsigned char>(s_[at_++]);
            if (c == '"') return true;
            unsigned long cp = c;
            if (c == '\\') {
                if (at_ >= s_.size()) return false;
                const char e = s_[at_++];
                switch (e) {
                case '"': cp = '"'; break;
                case '\\': cp = '\\'; break;
                case '/': cp = '/'; break;
                case 'b': cp = '\b'; break;
                case 'f': cp = '\f'; break;
                case 'n': cp = '\n'; break;
                case 'r': cp = '\r'; break;
                case 't': cp = '\t'; break;
                case 'u': {
                    if (at_ + 4 > s_.size()) return false;
                    cp = 0;
                    for (int i = 0; i < 4; ++i) {
                        const int h = hexValue(s_[at_++]);
                        if (h < 0) return false;
                        cp = cp * 16 + static_cast<unsigned long>(h);
                    }
                    break;
                }
                default: return false;
                }
            } else if (c >= 0x80) {  // UTF-8, as the file's JSON is read
                int more = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : -1;
                if (more < 0) return false;
                cp = c & (0x3F >> more);
                while (more--) {
                    if (at_ >= s_.size() || (static_cast<unsigned char>(s_[at_]) & 0xC0) != 0x80) return false;
                    cp = (cp << 6) | (static_cast<unsigned char>(s_[at_++]) & 0x3F);
                }
            } else if (c < 0x20) {
                return false;
            }
            if (cp > 0xFF) {
                error_ = "a phrase holds a character outside Latin-1";
                return false;
            }
            out.text.push_back(static_cast<char>(cp));
        }
    }
};

// A Latin-1 string as Python's json.dumps writes it (ensure_ascii).
void jsonString(const std::string& s, std::string& out) {
    out.push_back('"');
    for (std::size_t i = 0; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        default:
            if (c < 0x20 || c > 0x7E) {
                char buf[8];
                std::snprintf(buf, sizeof buf, "\\u%04x", c);
                out += buf;
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
    }
    out.push_back('"');
}

bool startsWith(const std::string& s, const std::string& prefix, std::size_t at) {
    return at <= s.size() && s.size() - at >= prefix.size() && s.compare(at, prefix.size(), prefix) == 0;
}

// A payload's bits, MSB first, without the trailing run of equal bits that
// pads its last byte.
std::string payloadBits(const std::uint8_t* p, std::size_t n) {
    std::string bits;
    bits.reserve(8 * n);
    for (std::size_t i = 0; i < n; ++i)
        for (int k = 7; k >= 0; --k) bits.push_back(((p[i] >> k) & 1) ? '1' : '0');
    if (!bits.empty()) {
        const char pad = bits[bits.size() - 1];
        std::size_t end = bits.size();
        while (end > 0 && bits[end - 1] == pad) --end;
        bits.resize(end);
    }
    return bits;
}

}  // namespace

// ----------------------------------------------------------- the helpers --

bool zlibUnpack(const std::string& in, std::string& out, std::size_t maxOut) {
    out.clear();
    if (in.size() < 6) return false;
    const unsigned cmf = static_cast<std::uint8_t>(in[0]), flg = static_cast<std::uint8_t>(in[1]);
    if ((cmf & 0x0F) != 8 || (cmf >> 4) > 7 || ((cmf << 8) | flg) % 31 != 0 || (flg & 0x20)) return false;
    std::size_t used = 0;
    const std::uint8_t* p = reinterpret_cast<const std::uint8_t*>(in.data());
    if (!inflateRaw(p + 2, in.size() - 2, out, maxOut, used)) return false;
    if (2 + used + 4 > in.size()) return false;
    const std::uint8_t* t = p + 2 + used;
    const std::uint32_t sum = (static_cast<std::uint32_t>(t[0]) << 24) | (t[1] << 16) | (t[2] << 8) | t[3];
    return sum == adler32(out);
}

std::string zlibPack(const std::string& in) {
    std::string out;
    out.push_back(static_cast<char>(0x78));  // deflate, 32 KiB window
    out.push_back(static_cast<char>(0xDA));  // level 9 ("maximum compression"), no preset dictionary
    // The exact emulation keeps the input in one window without sliding it,
    // which zlib does too up to here; phrase files are a few kilobytes.
    if (in.size() < 2 * kWSize - kMinLookahead) {
        Deflater d(in);
        out += d.run();
    } else {
        out += storedBlocks(in);
    }
    const std::uint32_t sum = adler32(in);
    for (int k = 24; k >= 0; k -= 8) out.push_back(static_cast<char>((sum >> k) & 0xFF));
    return out;
}

bool gunzip(const std::string& in, std::string& out, std::size_t maxOut) {
    out.clear();
    const std::uint8_t* p = reinterpret_cast<const std::uint8_t*>(in.data());
    const std::size_t n = in.size();
    std::size_t at = 0;
    while (at < n) {  // one member after another; nothing left is the end
        if (n - at < 10 || p[at] != 0x1F || p[at + 1] != 0x8B || p[at + 2] != 8) return false;
        const unsigned flags = p[at + 3];
        at += 10;
        if (flags & 4) {  // FEXTRA
            if (n - at < 2) return false;
            const std::size_t len = p[at] | (p[at + 1] << 8);
            at += 2;
            if (n - at < len) return false;
            at += len;
        }
        for (unsigned flag = 8; flag <= 16; flag <<= 1)  // FNAME, FCOMMENT: zero-terminated (or to the end)
            if (flags & flag) {
                while (at < n && p[at] != 0) ++at;
                if (at < n) ++at;
            }
        if (flags & 2) {  // FHCRC (not checked, as Python does not)
            if (n - at < 2) return false;
            at += 2;
        }
        std::string member;
        std::size_t used = 0;
        if (!inflateRaw(p + at, n - at, member, maxOut - out.size(), used)) return false;
        at += used;
        if (n - at < 8) return false;
        const std::uint32_t crc = p[at] | (p[at + 1] << 8) | (p[at + 2] << 16) | (static_cast<std::uint32_t>(p[at + 3]) << 24);
        const std::uint32_t size = p[at + 4] | (p[at + 5] << 8) | (p[at + 6] << 16) | (static_cast<std::uint32_t>(p[at + 7]) << 24);
        at += 8;
        if (crc != crc32(member) || size != static_cast<std::uint32_t>(member.size())) return false;
        out += member;
        while (at < n && p[at] == 0) ++at;  // members may be padded with zeros
    }
    return true;
}

// ----------------------------------------------------------------- Phrases --

void Phrases::add(int number, const std::string& code, const PhraseEntry& entry) {
    if (number < 1) return;
    if (books_.size() < static_cast<std::size_t>(number)) books_.resize(static_cast<std::size_t>(number));
    Book& b = books_[static_cast<std::size_t>(number - 1)];
    std::map<std::string, std::size_t>::const_iterator it = b.index.find(code);
    if (it != b.index.end()) {
        b.entries[it->second].second = entry;  // in place: a replaced entry keeps its turn
    } else {
        b.index[code] = b.entries.size();
        b.entries.push_back(std::make_pair(code, entry));
    }
    longest_ = std::max(longest_, code.size());
}

const std::vector<std::pair<std::string, PhraseEntry> >& Phrases::book(int number) const {
    static const std::vector<std::pair<std::string, PhraseEntry> > none;
    if (number < 1 || static_cast<std::size_t>(number) > books_.size()) return none;
    return books_[static_cast<std::size_t>(number - 1)].entries;
}

std::size_t Phrases::size() const {
    std::size_t n = 0;
    for (std::size_t i = 0; i < books_.size(); ++i) n += books_[i].entries.size();
    return n;
}

int Phrases::books() const {
    int n = 0;
    for (std::size_t i = 0; i < books_.size(); ++i) n += books_[i].entries.empty() ? 0 : 1;
    return n;
}

namespace {

// One book's decoding tree into `codes` (code -> entry), in the order the
// original walks it (0 before 1).
bool walk(const Json& node, const std::string& code, std::vector<std::pair<std::string, PhraseEntry> >& codes, std::string& error) {
    if (node.kind == Json::Null) return true;
    if (node.kind != Json::List || node.items.size() < 2) {
        error = "a decoding tree holds something that is neither a branch nor a leaf";
        return false;
    }
    if (node.items.size() == 2 && node.items[1].kind == Json::Number) {  // a leaf
        const Json& phrase = node.items[0];
        if (phrase.kind != Json::Null && phrase.kind != Json::String) {
            error = "a leaf's phrase is neither text nor null";
            return false;
        }
        if (node.items[1].number < 0 || node.items[1].number > 1000) {
            error = "a leaf names a book that does not exist";
            return false;
        }
        PhraseEntry e;
        e.phrase = phrase.kind == Json::String ? phrase.text : std::string();
        e.next = static_cast<int>(node.items[1].number);
        codes.push_back(std::make_pair(code, e));
        return true;
    }
    return walk(node.items[0], code + "0", codes, error) && walk(node.items[1], code + "1", codes, error);
}

}  // namespace

bool Phrases::load(const std::string& fileBytes, std::string& error) {
    clear();
    std::string json;
    if (!zlibUnpack(fileBytes, json, 16u << 20)) {
        error = "not a phrase file (it does not unpack)";
        return false;
    }
    Json root;
    if (!JsonReader(json).read(root, error)) return false;
    if (root.kind != Json::List) {
        error = "not a phrase file (no list of books)";
        return false;
    }
    std::vector<std::vector<std::pair<std::string, PhraseEntry> > > all(root.items.size());
    for (std::size_t g = 0; g < root.items.size(); ++g)
        if (!walk(root.items[g], "", all[g], error)) return false;
    books_.resize(root.items.size());
    for (std::size_t g = 0; g < all.size(); ++g)
        for (std::size_t i = 0; i < all[g].size(); ++i) {
            if (static_cast<std::size_t>(all[g][i].second.next) > all.size()) {
                // The original would stop with an error when it met this code.
                error = "a code switches to a book the file does not have";
                clear();
                return false;
            }
            add(static_cast<int>(g + 1), all[g][i].first, all[g][i].second);
        }
    return true;
}

namespace {

// The decoding tree of one book under `prefix`, as learn_phrases.py's save
// builds it: a leaf where a code ends, null where none goes on.
void writeTree(const std::vector<std::pair<std::string, PhraseEntry> >& codes, const std::map<std::string, std::size_t>& index,
               const std::string& prefix, std::string& out) {
    std::map<std::string, std::size_t>::const_iterator it = index.find(prefix);
    if (it != index.end()) {
        const PhraseEntry& e = codes[it->second].second;
        out.push_back('[');
        if (e.phrase.empty()) out += "null";
        else jsonString(e.phrase, out);
        char buf[24];
        std::snprintf(buf, sizeof buf, ",%d]", e.next);
        out += buf;
        return;
    }
    // Any code going on from here?  The codes are sorted, so look just past the prefix.
    std::map<std::string, std::size_t>::const_iterator next = index.lower_bound(prefix);
    if (next == index.end() || next->first.compare(0, prefix.size(), prefix) != 0) {
        out += "null";
        return;
    }
    out.push_back('[');
    writeTree(codes, index, prefix + "0", out);
    out.push_back(',');
    writeTree(codes, index, prefix + "1", out);
    out.push_back(']');
}

}  // namespace

std::string Phrases::save() const {
    std::string json = "[";
    const std::size_t count = std::max<std::size_t>(8, books_.size());
    for (std::size_t g = 0; g < count; ++g) {
        if (g) json.push_back(',');
        if (g >= books_.size() || books_[g].entries.empty()) json += "null";
        else writeTree(books_[g].entries, books_[g].index, "", json);
    }
    json.push_back(']');
    return zlibPack(json);
}

bool Phrases::expand(const std::uint8_t* payload, std::size_t n, std::string& out, bool& whole) const {
    out.clear();
    whole = false;
    if (n == 0 || empty()) return false;
    const std::string bits = payloadBits(payload, n);
    if (bits.size() < 3) return false;
    const int start = (bits[0] - '0') * 4 + (bits[1] - '0') * 2 + (bits[2] - '0');
    if (static_cast<std::size_t>(start) >= books_.size()) return false;  // a book the file does not have
    std::size_t book = static_cast<std::size_t>(start), at = 3;
    while (at < bits.size()) {
        const Book& b = books_[book];
        bool hit = false;
        // The codes of a book are prefix-free: the shortest that matches is the one.
        for (std::size_t width = 1; width <= longest_ && at + width <= bits.size(); ++width) {
            std::map<std::string, std::size_t>::const_iterator it = b.index.find(bits.substr(at, width));
            if (it == b.index.end()) continue;
            const PhraseEntry& e = b.entries[it->second].second;
            out += e.phrase;
            if (e.next) book = static_cast<std::size_t>(e.next - 1);
            at += width;
            hit = true;
            break;
        }
        if (!hit) return true;  // a code the phrase list does not have
    }
    whole = true;
    return true;
}

// ---------------------------------------------------------------- learner --
// How it learns (learn_phrases.py): a frame that is one piece of text
// repeated, whose bits are one pattern repeated as often, gives an entry
// outright.  Otherwise the frame is read with what is known until something
// unknown is met; every way of cutting a code and a piece of text off there
// is tried, with every book as the next; a cut is right when the next 32
// bits then read, with known entries, as exactly the text that follows.

namespace {

const std::size_t kLook = 32;        // bits that must read right after a new entry
const std::size_t kLongestCode = 16;
const std::size_t kLongestText = 48;

struct Lesson {
    int book;          // the book the frame starts in
    std::string bits;  // after the three that choose it
    std::string text;  // the plain text it carries
};

// The first entry of `book` (in the order learned) whose code starts the bits at b.
const std::pair<std::string, PhraseEntry>* knownAt(const Phrases& known, int book, const std::string& bits, std::size_t b) {
    const std::vector<std::pair<std::string, PhraseEntry> >& entries = known.book(book);
    for (std::size_t i = 0; i < entries.size(); ++i)
        if (startsWith(bits, entries[i].first, b)) return &entries[i];
    return 0;
}

// Reads on from (book, b, t) with known entries: true if at least `need`
// more bits read as the text that is there, or the frame ends cleanly first.
bool readsOn(const Phrases& known, int book, const std::string& bits, std::size_t b, const std::string& text, std::size_t t,
             std::size_t need) {
    const std::size_t stop = b + need;
    while (b < stop) {
        if (b == bits.size()) return t == text.size();
        const std::pair<std::string, PhraseEntry>* hit = knownAt(known, book, bits, b);
        if (!hit || !startsWith(text, hit->second.phrase, t)) return false;
        b += hit->first.size();
        t += hit->second.phrase.size();
        if (hit->second.next) book = hit->second.next;
    }
    return true;
}

// The unknown entry at (b, t) of a frame read in `book`.  The shortest code
// that fits is the entry, with the shortest text that fits it (longer ones
// only swallow what follows); it must then point to one book only.
bool findEntry(const Phrases& known, int book, const std::string& bits, std::size_t b, const std::string& text, std::size_t t,
               std::string& code, PhraseEntry& entry) {
    const std::vector<std::pair<std::string, PhraseEntry> >& entries = known.book(book);
    const std::size_t sizes = std::min(kLongestCode, bits.size() - b);
    for (std::size_t size = 1; size <= sizes; ++size) {
        const std::string c = bits.substr(b, size);
        bool clash = false;  // the codes of a book must stay prefix-free
        for (std::size_t i = 0; i < entries.size() && !clash; ++i)
            clash = startsWith(entries[i].first, c, 0) || startsWith(c, entries[i].first, 0);
        if (clash) continue;
        const std::size_t widths = std::min(kLongestText, text.size() - t);
        for (std::size_t width = 0; width <= widths; ++width) {
            int fits = 0, nextBook = 0;
            for (int nxt = 1; nxt <= 8; ++nxt)
                if (!known.book(nxt).empty() && (width || nxt != book) &&
                    readsOn(known, nxt, bits, b + size, text, t + width, kLook)) {
                    ++fits;
                    nextBook = nxt;
                }
            if (fits == 0) continue;
            if (fits > 1) return false;
            code = c;
            entry.phrase = text.substr(t, width);
            entry.next = nextBook;
            return true;
        }
    }
    return false;
}

std::string number(std::size_t v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%lu", static_cast<unsigned long>(v));
    return buf;
}

}  // namespace

std::vector<std::vector<std::uint8_t> > lessonFramesOf(const std::vector<Event>& events) {
    std::vector<std::pair<double, std::size_t> > picked;
    for (std::size_t i = 0; i < events.size(); ++i) {
        const Event& e = events[i];
        if (e.kind == "data" && e.bandwidth == 2300 && e.level >= 10 && e.level <= 14) picked.push_back(std::make_pair(e.when, i));
    }
    std::stable_sort(picked.begin(), picked.end());
    std::vector<std::vector<std::uint8_t> > frames;
    for (std::size_t i = 0; i < picked.size(); ++i) frames.push_back(events[picked[i].second].bytes);
    return frames;
}

bool learnPhrases(const std::vector<std::vector<std::uint8_t> >& lessonFrames, Phrases& out,
                  const std::function<void(const std::string&)>& say) {
    out.clear();
    // Frames in the order sent -> each compressed frame with the plain text
    // sent since the one before.
    std::vector<Lesson> lessons;
    std::string text;
    std::size_t textBytes = 0;
    for (std::size_t i = 0; i < lessonFrames.size(); ++i) {
        const std::vector<std::uint8_t>& frame = lessonFrames[i];
        if (frame.size() < 3) continue;
        const unsigned control = frame[frame.size() - 3];
        std::size_t len = frame.size() - 3;      // the field: the frame without control byte and checksum
        if ((control & 2) && len > 0) --len;     // the next level offered closes it
        if (!(control & 1)) {  // not full: the payload ends at its last 0x14
            std::size_t end = len;
            while (end > 0 && frame[end - 1] != 0x14) --end;
            len = end ? end - 1 : 0;
        }
        if (!(control & 0x20)) {
            text.append(reinterpret_cast<const char*>(frame.data()), len);
            continue;
        }
        const std::string bits = payloadBits(frame.data(), len);
        if (bits.empty()) continue;  // nothing but padding (the original stops here)
        Lesson l;
        l.book = 1;
        int start = 0;
        for (std::size_t k = 0; k < 3 && k < bits.size(); ++k) start = start * 2 + (bits[k] - '0');
        l.book = start + 1;
        l.bits = bits.size() > 3 ? bits.substr(3) : std::string();
        l.text = text;
        textBytes += text.size();
        lessons.push_back(l);
        text.clear();
    }
    if (say)
        say(number(lessonFrames.size()) + " data frames, " + number(lessons.size()) + " of them compressed, " + number(textBytes) +
            " bytes of text");

    Phrases known;
    for (std::size_t number_ = 0; number_ < lessons.size(); ++number_) {
        int book = lessons[number_].book;
        const std::string& bits = lessons[number_].bits;
        const std::string& txt = lessons[number_].text;
        std::size_t b = 0, t = 0;
        while (b < bits.size()) {
            const std::pair<std::string, PhraseEntry>* hit = knownAt(known, book, bits, b);
            if (hit) {
                if (!startsWith(txt, hit->second.phrase, t)) {
                    if (say)
                        say("frame " + number(number_ + 1) + ": a learned entry does not fit the text at bit " + number(b) +
                            "; the rest of the frame is skipped");
                    break;
                }
                b += hit->first.size();
                t += hit->second.phrase.size();
                book = hit->second.next ? hit->second.next : book;
                continue;
            }
            bool found = false;
            std::string code;
            PhraseEntry entry;
            if (b == 0 && !txt.empty()) {
                // The whole frame is one piece of text repeated.
                for (std::size_t width = 1; width <= txt.size() / 4; ++width) {
                    const std::size_t times = txt.size() / width;
                    if (txt.size() % width != 0 || bits.size() % times != 0) continue;
                    bool repeated = true;
                    for (std::size_t k = width; k < txt.size() && repeated; ++k) repeated = txt[k] == txt[k % width];
                    if (!repeated) continue;
                    const std::size_t size = bits.size() / times;
                    bool same = size <= kLongestCode;
                    for (std::size_t k = size; k < bits.size() && same; ++k) same = bits[k] == bits[k % size];
                    if (same) {
                        found = true;
                        code = bits.substr(0, size);
                        entry.phrase = txt.substr(0, width);
                        entry.next = book;
                    }
                    break;
                }
            }
            if (!found) found = findEntry(known, book, bits, b, txt, t, code, entry);
            if (!found) {
                if (say)
                    say("frame " + number(number_ + 1) + ": nothing certain can be learned at bit " + number(b) + " of " +
                        number(bits.size()) + "; the rest of the frame is skipped");
                break;
            }
            known.add(book, code, entry);
            b += code.size();
            t += entry.phrase.size();
            book = entry.next;
        }
    }
    if (known.empty()) return false;
    out = known;
    return true;
}

}  // namespace vara
}  // namespace dec
