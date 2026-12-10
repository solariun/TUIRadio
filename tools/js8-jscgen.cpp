// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/js8-jscgen.cpp
//  Layer:  Build tool
//
//  What this file does
//  -------------------
//  Builds JS8Call's JSC dictionary into the program:
//
//      bin/js8-jscgen data/js8/jsc_words.txt data/js8/jsc_index.txt > out.cpp
//
//  writes the tables src/decoders/Js8JscData.h declares (namespace
//  dec::js8::jscdata).  The input format is tools/js8-jsc-extract.py's
//  (data/js8/README.md): words one per line in JSC index order with \\ and
//  \xHH escapes and optional "\tM<size>" / "\tL<size>" fields; "prefix C N I"
//  and "list POS INDEX" lines.  JSC::list is rebuilt here by the rule the
//  extractor checked against JS8Call's jsc_list.cpp: every word in descending
//  byte order, then each "list" exception inserted at its position, in
//  ascending order of position.
// ============================================================================
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

bool unescape(const std::string& in, std::string& out) {
    out.clear();
    for (std::size_t i = 0; i < in.size(); ++i) {
        if (in[i] != '\\') {
            out += in[i];
            continue;
        }
        if (i + 1 < in.size() && in[i + 1] == '\\') {
            out += '\\';
            ++i;
        } else if (i + 3 < in.size() && in[i + 1] == 'x') {
            const std::string hex = in.substr(i + 2, 2);
            char* end = 0;
            const long v = std::strtol(hex.c_str(), &end, 16);
            if (*end != '\0') return false;
            out += static_cast<char>(v);
            i += 3;
        } else {
            return false;
        }
    }
    return !out.empty();
}

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    for (;;) {
        const std::size_t at = s.find(sep, start);
        parts.push_back(s.substr(start, at == std::string::npos ? std::string::npos : at - start));
        if (at == std::string::npos) break;
        start = at + 1;
    }
    return parts;
}

struct Override {
    unsigned long index, size;
};

const std::vector<std::string>* gWords = 0;

bool descending(unsigned long a, unsigned long b) {
    const std::string& x = (*gWords)[a];
    const std::string& y = (*gWords)[b];
    const int c = std::memcmp(x.data(), y.data(), std::min(x.size(), y.size()));
    if (c != 0) return c > 0;
    return x.size() > y.size();
}

int fail(const char* what) {
    std::fprintf(stderr, "js8-jscgen: %s\n", what);
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: js8-jscgen jsc_words.txt jsc_index.txt > Js8JscData.cpp\n");
        return 2;
    }
    std::ifstream wf(argv[1], std::ios::binary);
    std::ifstream xf(argv[2], std::ios::binary);
    if (!wf || !xf) return fail("cannot read the input files");

    std::vector<std::string> words;
    std::vector<Override> mapSize, listSize;
    std::string line, word;
    while (std::getline(wf, line)) {
        const std::vector<std::string> f = split(line, '\t');
        if (!unescape(f[0], word)) return fail("bad word line");
        for (std::size_t k = 1; k < f.size(); ++k) {
            if (f[k].size() < 2 || (f[k][0] != 'M' && f[k][0] != 'L')) return fail("bad size field");
            Override o = {static_cast<unsigned long>(words.size()), std::strtoul(f[k].c_str() + 1, 0, 10)};
            (f[k][0] == 'M' ? mapSize : listSize).push_back(o);
        }
        words.push_back(word);
    }
    if (words.size() != 262144) return fail("expected 262144 words");

    struct Pfx {
        std::string ch;
        unsigned long count, index;
    };
    std::vector<Pfx> prefixes;
    std::vector<std::pair<unsigned long, unsigned long> > exceptions;
    while (std::getline(xf, line)) {
        const std::vector<std::string> f = split(line, ' ');
        if (f.size() == 4 && f[0] == "prefix") {
            Pfx p;
            if (!unescape(f[1], p.ch) || p.ch.size() != 1) return fail("bad prefix line");
            p.count = std::strtoul(f[2].c_str(), 0, 10);
            p.index = std::strtoul(f[3].c_str(), 0, 10);
            if (p.index + p.count > words.size()) return fail("prefix out of range");
            prefixes.push_back(p);
        } else if (f.size() == 3 && f[0] == "list") {
            const unsigned long pos = std::strtoul(f[1].c_str(), 0, 10);
            const unsigned long idx = std::strtoul(f[2].c_str(), 0, 10);
            if (pos >= words.size() || idx >= words.size()) return fail("list exception out of range");
            exceptions.push_back(std::make_pair(pos, idx));
        } else if (!line.empty()) {
            return fail("bad index line");
        }
    }

    // JSC::list: descending byte order, then the exceptions at their places.
    std::vector<bool> placed(words.size(), false);
    for (std::size_t k = 0; k < exceptions.size(); ++k) placed[exceptions[k].second] = true;
    std::vector<unsigned long> list;
    list.reserve(words.size());
    for (unsigned long i = 0; i < words.size(); ++i)
        if (!placed[i]) list.push_back(i);
    gWords = &words;
    std::sort(list.begin(), list.end(), descending);
    std::sort(exceptions.begin(), exceptions.end());
    for (std::size_t k = 0; k < exceptions.size(); ++k) {
        if (exceptions[k].first > list.size()) return fail("list exception past the end");
        list.insert(list.begin() + static_cast<std::ptrdiff_t>(exceptions[k].first), exceptions[k].second);
    }

    std::printf("// Generated by tools/js8-jscgen.cpp from data/js8/jsc_words.txt and\n"
                "// data/js8/jsc_index.txt (JS8Call's JSC dictionary): do not edit.\n"
                "#include \"decoders/Js8JscData.h\"\n\n"
                "namespace dec {\nnamespace js8 {\nnamespace jscdata {\n\n");
    std::printf("const unsigned char kWords[] = {");
    std::size_t n = 0;
    for (std::size_t i = 0; i < words.size(); ++i) {
        const std::string& w = words[i];
        for (std::size_t k = 0; k <= w.size(); ++k) {
            if (n++ % 24 == 0) std::printf("\n   ");
            std::printf(" %u,", k < w.size() ? static_cast<unsigned>(static_cast<unsigned char>(w[k])) : 0u);
        }
    }
    std::printf("\n};\nconst std::size_t kWordsBytes = sizeof kWords;\n");
    std::printf("const std::uint32_t kWordCount = %lu;\n\n", static_cast<unsigned long>(words.size()));
    std::printf("const std::uint32_t kList[] = {");
    for (std::size_t i = 0; i < list.size(); ++i) {
        if (i % 16 == 0) std::printf("\n   ");
        std::printf(" %lu,", list[i]);
    }
    std::printf("\n};\n\nconst Prefix kPrefix[] = {\n");
    for (std::size_t i = 0; i < prefixes.size(); ++i)
        std::printf("    {%u, %lu, %lu},\n", static_cast<unsigned>(static_cast<unsigned char>(prefixes[i].ch[0])),
                    prefixes[i].count, prefixes[i].index);
    std::printf("};\nconst std::uint32_t kPrefixCount = %lu;\n\n", static_cast<unsigned long>(prefixes.size()));
    const std::vector<Override>* tables[2] = {&mapSize, &listSize};
    const char* names[2] = {"kMapSize", "kListSize"};
    for (int t = 0; t < 2; ++t) {
        std::printf("const SizeOverride %s[] = {\n", names[t]);
        for (std::size_t i = 0; i < tables[t]->size(); ++i)
            std::printf("    {%lu, %lu},\n", (*tables[t])[i].index, (*tables[t])[i].size);
        if (tables[t]->empty()) std::printf("    {0, 0},\n");
        std::printf("};\nconst std::uint32_t %sCount = %lu;\n\n", names[t], static_cast<unsigned long>(tables[t]->size()));
    }
    std::printf("}  // namespace jscdata\n}  // namespace js8\n}  // namespace dec\n");
    return 0;
}
