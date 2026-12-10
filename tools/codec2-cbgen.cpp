// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/codec2-cbgen.cpp
//  Layer:  Build tool (run by hand; its output is checked in)
//
//  What this file does
//  -------------------
//  Makes src/codecs/Codec2Codebooks.cpp, the vector-quantiser tables of the
//  Codec 2 port, from codec2's own codebook files (src/codebook/*.txt in a
//  codec2 clone; data/codec2/README.md says which commit):
//
//      c++ -std=c++11 -O2 tools/codec2-cbgen.cpp -o bin/codec2-cbgen
//      bin/codec2-cbgen path/to/codec2/src/codebook > src/codecs/Codec2Codebooks.cpp
//
//  Why it mimics generate_codebook.c instead of just reading the numbers
//  ----------------------------------------------------------------------
//  codec2 does not use the .txt values as they are: its build runs
//  src/generate_codebook.c, which reads each number into a float and prints
//  it back with printf("%g") - six significant digits - into a C array of
//  float initialised from those (double) literals.  So the values codec2
//  really uses are "%g"-rounded (2.709998 becomes 2.71).  To decode and
//  encode bit-exactly like codec2, this prints the same "%g" text the same
//  way, and leaves the literals as doubles (no f suffix: decimal -> double
//  -> float rounds exactly like codec2's compiled C, decimal -> float might
//  not).  Number scanning is generate_codebook.c's get_float(): skip to the
//  next digit, '-' or '.', strtod.  log2m is roundf(log(m) / log(2)).
//
//  Only the tables of the modes the port has are written: lsp_cb (scalar
//  LSPs, 2400/1600/1400/1300), lsp_cbd (LSP differences, 3200), ge_cb (joint
//  Wo/energy, 2400/1400), newamp1vq_cb and newamp1_energy_cb (700C).
// ============================================================================
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

struct Book {
    std::string file;
    int k, m;
    std::vector<float> v;
};

// generate_codebook.c's get_float(), over a whole file's text.
bool nextFloat(const std::string &text, std::size_t &pos, float &out) {
    while (pos < text.size()) {
        char c = text[pos];
        if (std::isdigit((unsigned char)c) || c == '-' || c == '.') {
            const char *s = text.c_str() + pos;
            char *end = 0;
            out = (float)std::strtod(s, &end);
            if (end == s) { ++pos; continue; }
            pos += (std::size_t)(end - s);
            return true;
        }
        ++pos;
    }
    return false;
}

bool load(const std::string &dir, const char *name, Book &b) {
    b.file = std::string(name) + ".txt";
    std::string path = dir + "/" + b.file;
    std::FILE *f = std::fopen(path.c_str(), "rb");
    if (!f) { std::perror(path.c_str()); return false; }
    std::string text;
    char buf[4096];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
    std::fclose(f);
    std::size_t pos = 0;
    float k = 0, m = 0;
    if (!nextFloat(text, pos, k) || !nextFloat(text, pos, m)) return false;
    b.k = (int)k;
    b.m = (int)m;
    if (b.k <= 0 || b.m <= 0) return false;
    b.v.resize((std::size_t)b.k * (std::size_t)b.m);
    for (std::size_t i = 0; i < b.v.size(); ++i)
        if (!nextFloat(text, pos, b.v[i])) {
            std::fprintf(stderr, "%s: too few numbers\n", path.c_str());
            return false;
        }
    return true;
}

struct Table {
    const char *symbol;              // the Codebook array in Codec2Dsp.h
    std::vector<const char *> files; // codec2's codebook files, in order
};

} // namespace

int main(int argc, char **argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s path/to/codec2/src/codebook > src/codecs/Codec2Codebooks.cpp\n", argv[0]);
        return 2;
    }
    const std::string dir = argv[1];
    std::vector<Table> tables(5);
    tables[0].symbol = "kLspCb";
    tables[0].files = {"lsp1", "lsp2", "lsp3", "lsp4", "lsp5", "lsp6", "lsp7", "lsp8", "lsp9", "lsp10"};
    tables[1].symbol = "kLspCbd";
    tables[1].files = {"dlsp1", "dlsp2", "dlsp3", "dlsp4", "dlsp5", "dlsp6", "dlsp7", "dlsp8", "dlsp9", "dlsp10"};
    tables[2].symbol = "kGeCb";
    tables[2].files = {"gecb"};
    tables[3].symbol = "kNewamp1VqCb";
    tables[3].files = {"train_120_1", "train_120_2"};
    tables[4].symbol = "kNewamp1EnergyCb";
    tables[4].files = {"newamp1_energy_q"};

    std::vector<std::vector<Book> > books(tables.size());
    for (std::size_t t = 0; t < tables.size(); ++t)
        for (std::size_t i = 0; i < tables[t].files.size(); ++i) {
            Book b;
            if (!load(dir, tables[t].files[i], b)) return 1;
            books[t].push_back(b);
        }

    std::printf(
        "// ============================================================================\n"
        "//  tuiradio-codecs - Codec 2's codebooks (part of TUIRadio,\n"
        "//  https://github.com/solariun/TUIRadio).\n"
        "//  SPDX-License-Identifier: GPL-3.0-or-later\n"
        "//  GENERATED by tools/codec2-cbgen.cpp from codec2's src/codebook/*.txt\n"
        "//  (LGPL-2.1, David Rowe and contributors; data/codec2/README.md gives the\n"
        "//  commit and checksums; licenses/codec2).  Do not edit: run the tool again.\n"
        "// ----------------------------------------------------------------------------\n"
        "//  File:   src/codecs/Codec2Codebooks.cpp\n"
        "//  Layer:  Library libtuiradio-codecs (internal: the Codec 2 port)\n"
        "//\n"
        "//  What this file does\n"
        "//  -------------------\n"
        "//  The vector-quantiser tables Codec2Dsp.h declares, with the values\n"
        "//  codec2's generate_codebook.c gives its build: each number printed with\n"
        "//  \"%%g\" and read back as a double literal (no f suffix, on purpose: see\n"
        "//  the tool).  Codebook = {k: vector length, log2m: index bits, m: entries}.\n"
        "// ============================================================================\n"
        "#include \"Codec2Dsp.h\"\n\n"
        "namespace codec {\n"
        "namespace c2 {\n\n"
        "namespace {\n\n");
    for (std::size_t t = 0; t < tables.size(); ++t)
        for (std::size_t i = 0; i < books[t].size(); ++i) {
            const Book &b = books[t][i];
            std::printf("// %s\nconst float %s_%u[] = {\n", b.file.c_str(), tables[t].symbol, (unsigned)i);
            for (std::size_t j = 0; j < b.v.size(); ++j) {
                if (j % (std::size_t)b.k == 0) std::printf(" ");
                std::printf(" %g%s", (double)b.v[j], j + 1 < b.v.size() ? "," : "");
                if ((j + 1) % (std::size_t)b.k == 0) std::printf("\n");
            }
            std::printf("};\n\n");
        }
    std::printf("} // namespace\n\n");
    for (std::size_t t = 0; t < tables.size(); ++t) {
        std::printf("const Codebook %s[%u] = {\n", tables[t].symbol, (unsigned)books[t].size());
        for (std::size_t i = 0; i < books[t].size(); ++i) {
            const Book &b = books[t][i];
            std::printf("    {%d, %d, %d, %s_%u}%s // %s\n", b.k, (int)std::round((float)(std::log((double)b.m) / std::log(2.0))),
                        b.m, tables[t].symbol, (unsigned)i, i + 1 < books[t].size() ? "," : " ", b.file.c_str());
        }
        std::printf("};\n\n");
    }
    std::printf("} // namespace c2\n} // namespace codec\n");
    return 0;
}
