// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/SafeText.cpp
//  Layer:  Application (text and files from untrusted sources)
//
//  What this file does
//  -------------------
//  Implementation of SafeText.h.
//
//  Contributing
//  ------------
//  printable() is a strict UTF-8 decoder: overlong forms, surrogates and
//  code points above U+10FFFF are invalid.  Keep it allocation-light: it
//  runs on every snapshot the interface takes.
// ============================================================================
#include "SafeText.h"

#include <cmath>
#include <cstdio>
#include <cerrno>
#include <cstring>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#ifndef O_NOFOLLOW
#define O_NOFOLLOW 0
#endif
#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

namespace app {

namespace {

// Decodes one UTF-8 character at s[i]; returns its length (0 = invalid).
std::size_t decodeUtf8(const std::string& s, std::size_t i, unsigned& cp) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    std::size_t n;
    unsigned min;
    if (c < 0x80) {
        cp = c;
        return 1;
    } else if (c >= 0xC2 && c <= 0xDF) {
        n = 2; cp = c & 0x1Fu; min = 0x80;
    } else if (c >= 0xE0 && c <= 0xEF) {
        n = 3; cp = c & 0x0Fu; min = 0x800;
    } else if (c >= 0xF0 && c <= 0xF4) {
        n = 4; cp = c & 0x07u; min = 0x10000;
    } else {
        return 0;
    }
    if (i + n > s.size()) return 0;
    for (std::size_t k = 1; k < n; ++k) {
        const unsigned char d = static_cast<unsigned char>(s[i + k]);
        if ((d & 0xC0) != 0x80) return 0;
        cp = (cp << 6) | (d & 0x3Fu);
    }
    if (cp < min || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return 0;
    return n;
}

// Bidirectional controls (they reorder what follows on screen).
bool isBidiControl(unsigned cp) {
    return cp == 0x061C || cp == 0x200E || cp == 0x200F || (cp >= 0x202A && cp <= 0x202E) ||
           (cp >= 0x2066 && cp <= 0x2069);
}

std::string trimSpaces(const std::string& s) {
    std::size_t a = s.find_first_not_of(' '), b = s.find_last_not_of(' ');
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

}  // namespace

std::string printable(const std::string& text, bool keepNewlines, std::size_t maxBytes) {
    std::string out;
    out.reserve(text.size());
    std::size_t i = 0;
    while (i < text.size()) {
        unsigned cp = 0;
        std::size_t n = decodeUtf8(text, i, cp);
        std::string piece;
        if (n == 0) {
            piece = "?";
            n = 1;
        } else if (cp == '\n') {
            piece = keepNewlines ? "\n" : " ";
        } else if (cp == '\t' || cp == 0x2028 || cp == 0x2029) {
            piece = " ";
        } else if (cp < 0x20 || cp == 0x7F || (cp >= 0x80 && cp <= 0x9F) || isBidiControl(cp)) {
            piece = "?";
        } else {
            piece.assign(text, i, n);
        }
        if (maxBytes && out.size() + piece.size() > maxBytes) break;
        out += piece;
        i += n;
    }
    return out;
}

std::string csvText(const std::string& text) {
    std::string s = printable(text);
    for (std::size_t i = 0; i < s.size(); ++i)
        if (s[i] == ',' || s[i] == '"' || s[i] == '|' || s[i] == ';') s[i] = ' ';
    s = trimSpaces(s);
    if (!s.empty() && (s[0] == '=' || s[0] == '+' || s[0] == '-' || s[0] == '@')) s.insert(0, "'");
    return s;
}

std::string csvUnguard(const std::string& field) {
    if (field.size() >= 2 && field[0] == '\'' &&
        (field[1] == '=' || field[1] == '+' || field[1] == '-' || field[1] == '@'))
        return field.substr(1);
    return field;
}

std::string fileNamePart(const std::string& text, std::size_t maxBytes) {
    std::string out;
    for (std::size_t i = 0; i < text.size() && out.size() < maxBytes; ++i) {
        const char c = text[i];
        const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' ||
                        c == '_' || c == '-';
        if (ok) out += c;
        else if (out.empty() || out[out.size() - 1] != '_') out += '_';
    }
    while (!out.empty() && out[0] == '.') out.erase(0, 1);  // no hidden files, never "." or ".."
    return out.empty() ? std::string("x") : out;
}

bool writeFileAtomic(const std::string& path, const std::string& content, int mode, std::string& error) {
    std::string tmpl = path + ".XXXXXX";
    std::vector<char> name(tmpl.begin(), tmpl.end());
    name.push_back('\0');
    int fd = ::mkstemp(&name[0]);  // O_CREAT | O_EXCL, mode 0600
    if (fd < 0) {
        error = "cannot write " + path + ": " + std::strerror(errno);
        return false;
    }
    const std::string tmp(&name[0]);
    ::fcntl(fd, F_SETFD, FD_CLOEXEC);
    bool ok = ::fchmod(fd, static_cast<mode_t>(mode)) == 0;
    const char* p = content.data();
    std::size_t left = content.size();
    while (ok && left > 0) {
        ssize_t w = ::write(fd, p, left);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) {
            ok = false;
            break;
        }
        p += w;
        left -= static_cast<std::size_t>(w);
    }
    if (ok && ::fsync(fd) != 0) ok = false;
    if (::close(fd) != 0) ok = false;
    if (ok && ::rename(tmp.c_str(), path.c_str()) != 0) ok = false;
    if (!ok) {
        error = "cannot write " + path + ": " + std::strerror(errno);
        ::unlink(tmp.c_str());
    }
    return ok;
}

std::string recordingName(const std::string& tmpl, const std::string& type, double frequencyHz, const std::tm& when) {
    std::string out;
    char buf[32];
    for (std::size_t i = 0; i < tmpl.size() && out.size() < 512; ++i) {
        if (tmpl[i] != '$' || i + 1 >= tmpl.size()) {
            out += tmpl[i];
            continue;
        }
        const char c = tmpl[++i];
        switch (c) {
            case 't': out += type; break;
            case 'f':
                std::snprintf(buf, sizeof buf, "%.0f", std::isfinite(frequencyHz) && frequencyHz >= 0 && frequencyHz < 1e12 ? frequencyHz : 0.0);
                out += buf;
                break;
            case 'h': std::snprintf(buf, sizeof buf, "%02d", when.tm_hour); out += buf; break;
            case 'm': std::snprintf(buf, sizeof buf, "%02d", when.tm_min); out += buf; break;
            case 's': std::snprintf(buf, sizeof buf, "%02d", when.tm_sec); out += buf; break;
            case 'd': std::snprintf(buf, sizeof buf, "%02d", when.tm_mday); out += buf; break;
            case 'M': std::snprintf(buf, sizeof buf, "%02d", when.tm_mon + 1); out += buf; break;
            case 'y': std::snprintf(buf, sizeof buf, "%04d", when.tm_year + 1900); out += buf; break;
            case '$': out += '$'; break;
            default: out += '$'; out += c; break;
        }
    }
    if (out.empty()) out = "tuiradio";
    return fileNamePart(out, 120);
}

bool isDirectory(const std::string& dir) {
    struct stat st;
    return !dir.empty() && ::stat(dir.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

std::FILE* createNewFile(const std::string& path, int mode) {
    int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, static_cast<mode_t>(mode));
    if (fd < 0) return 0;
    std::FILE* f = ::fdopen(fd, "wb");
    if (!f) ::close(fd);
    return f;
}

std::FILE* createNumberedFile(const std::string& base, const std::string& ext, std::string& path) {
    std::FILE* f = 0;
    for (int n = 1; n <= 100 && !f; ++n) {
        path = n == 1 ? base + ext : base + "-" + std::to_string(n) + ext;
        f = createNewFile(path);
        if (!f && errno != EEXIST) break;
    }
    return f;
}

bool writeNewFile(const std::string& base, const std::string& ext, const std::string& content, std::string& path,
                  std::string& error) {
    std::FILE* f = createNumberedFile(base, ext, path);
    if (!f) {
        error = "cannot create " + path + ": " + std::strerror(errno);
        return false;
    }
    bool ok = content.empty() || std::fwrite(content.data(), 1, content.size(), f) == content.size();
    ok = std::fclose(f) == 0 && ok;
    if (!ok) error = "cannot write " + path;
    return ok;
}

std::FILE* openForWriting(const std::string& path, int mode) {
    // O_NONBLOCK: a FIFO with no reader must not block the open; it, a
    // device or a directory is then refused (only regular files are
    // written).  Truncated only once it is known to be a regular file.
    int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC, static_cast<mode_t>(mode));
    if (fd < 0) return 0;
    struct stat st;
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        ::close(fd);
        errno = EINVAL;
        return 0;
    }
    const int flags = ::fcntl(fd, F_GETFL);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags & ~O_NONBLOCK) != 0 || ::ftruncate(fd, 0) != 0) {
        const int e = errno;
        ::close(fd);
        errno = e;
        return 0;
    }
    std::FILE* f = ::fdopen(fd, "wb");
    if (!f) ::close(fd);
    return f;
}

}  // namespace app
