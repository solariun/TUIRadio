#!/usr/bin/env bash
# ============================================================================
#  TUIRadio - a terminal software-defined radio receiver, in C++11.
#  SPDX-License-Identifier: GPL-3.0-or-later
# ----------------------------------------------------------------------------
#  File:   env.sh
#  Layer:  Build tool
#
#  What this file does
#  -------------------
#  Installs what `make delivery` needs for the release binaries (spec D60,
#  §1.3), then proves each compiler can link a static program:
#
#      ./env.sh                      the targets `make delivery` builds here
#      ./env.sh linux-arm64 ...      only these targets
#
#  Targets: macos-universal, macos-arm64, macos-x86_64 (Mac only),
#  linux-x86_64, linux-arm64.
#
#  macOS:          Xcode command-line tools, and the GCC 15.2 cross toolchains
#                  that messense/homebrew-macos-cross-toolchains publishes
#                  (x86_64-unknown-linux-gnu, aarch64-unknown-linux-gnu),
#                  downloaded from its GitHub release, checked against pinned
#                  SHA-256 values and unpacked into toolchains/ (gitignored).
#                  No Homebrew: it refuses them while Xcode.app is older than
#                  the macOS it runs on.
#  Debian/Ubuntu:  apt: build-essential, git, file, perl (shasum), and the
#                  other architecture's g++-<arch>-linux-gnu.
#
#  How it fits in
#  --------------
#  The Makefile's compiler names (CXX_LINUX_x86_64, CXX_LINUX_arm64) are the
#  ones installed here.  CI (.github/workflows/release.yml) runs it too, one
#  target per native runner.
#
#  Contributing
#  ------------
#  Keep the package lists and the Makefile's defaults in step; spec.md D60.
# ============================================================================
set -euo pipefail

readonly TOOLCHAIN_DIR="toolchains"
readonly TOOLCHAIN_URL="https://github.com/messense/homebrew-macos-cross-toolchains/releases/download/v15.2.0"
# SHA-256 of <triple>-<mac cpu>-darwin.tar.gz, as pinned by the project's Homebrew formulas (v15.2.0).
readonly SHA_X86_64_ON_ARM64="04746819d162f829dacf2ea6d6947b9fb4141ffbd91588f0bfbaab4c2c7e1a30"
readonly SHA_X86_64_ON_X86_64="d82e9eb461939fe079b47c0a55c9c4130310507eeb55e60f076e65f3d4c6cb1e"
readonly SHA_ARM64_ON_ARM64="0f224db36d8572489f09ed5bce39f189eee998f9ab4f8ea07f510d6c7078caa3"
readonly SHA_ARM64_ON_X86_64="7fa485313b7049d57c5de56bf876d5c4648ebfd736f86a8f4739596218523127"

cd "$(dirname "$0")"
host_os="$(uname -s)"
host_arch="$(uname -m)"

say() { printf 'env.sh: %s\n' "$*"; }
die() { printf 'env.sh: %s\n' "$*" >&2; exit 1; }

if [ "$#" -gt 0 ]; then
    targets=("$@")
elif [ "$host_os" = Darwin ]; then
    targets=(macos-universal linux-x86_64 linux-arm64)
else
    targets=(linux-x86_64 linux-arm64)
fi

for t in "${targets[@]}"; do
    case "$t" in
        macos-universal|macos-arm64|macos-x86_64)
            [ "$host_os" = Darwin ] || die "$t needs a Mac" ;;
        linux-x86_64|linux-arm64) ;;
        *) die "unknown target '$t' (macos-universal, macos-arm64, macos-x86_64, linux-x86_64, linux-arm64)" ;;
    esac
done

wants() {
    local t
    for t in "${targets[@]}"; do [ "$t" = "$1" ] && return 0; done
    return 1
}

# The compiler `make delivery` uses for a Linux target on this machine.
linux_cxx() {
    if [ "$host_os" = Darwin ]; then
        local triple
        [ "$1" = linux-x86_64 ] && triple=x86_64-unknown-linux-gnu || triple=aarch64-unknown-linux-gnu
        echo "$TOOLCHAIN_DIR/$triple/bin/$triple-g++"
    elif [ "$1" = linux-x86_64 ]; then
        [ "$host_arch" = x86_64 ] && echo g++ || echo x86_64-linux-gnu-g++
    else
        [ "$host_arch" = x86_64 ] && echo aarch64-linux-gnu-g++ || echo g++
    fi
}

install_mac() {
    if ! xcode-select -p >/dev/null 2>&1; then
        xcode-select --install || true
        die "finish the Xcode command-line tools installation, then run ./env.sh again"
    fi
    say "Xcode command-line tools: $(xcode-select -p)"

    local t triple sha mac_cpu archive
    [ "$host_arch" = arm64 ] && mac_cpu=aarch64 || mac_cpu=x86_64
    for t in linux-x86_64 linux-arm64; do
        wants "$t" || continue
        if [ "$t" = linux-x86_64 ]; then
            triple=x86_64-unknown-linux-gnu
            [ "$mac_cpu" = aarch64 ] && sha="$SHA_X86_64_ON_ARM64" || sha="$SHA_X86_64_ON_X86_64"
        else
            triple=aarch64-unknown-linux-gnu
            [ "$mac_cpu" = aarch64 ] && sha="$SHA_ARM64_ON_ARM64" || sha="$SHA_ARM64_ON_X86_64"
        fi
        if [ -x "$TOOLCHAIN_DIR/$triple/bin/$triple-g++" ]; then
            say "$triple: already in $TOOLCHAIN_DIR/"
            continue
        fi
        mkdir -p "$TOOLCHAIN_DIR/.download"
        archive="$TOOLCHAIN_DIR/.download/$triple-$mac_cpu-darwin.tar.gz"
        if [ ! -f "$archive" ] || ! echo "$sha  $archive" | shasum -a 256 -c - >/dev/null 2>&1; then
            say "$triple: downloading $TOOLCHAIN_URL/$triple-$mac_cpu-darwin.tar.gz"
            curl --proto '=https' --tlsv1.2 -fL --retry 3 -o "$archive.part" "$TOOLCHAIN_URL/$triple-$mac_cpu-darwin.tar.gz"
            mv "$archive.part" "$archive"
        fi
        echo "$sha  $archive" | shasum -a 256 -c - >/dev/null || { rm -f "$archive"; die "$triple: SHA-256 mismatch, download removed"; }
        say "$triple: SHA-256 ok, unpacking into $TOOLCHAIN_DIR/"
        tar -xzf "$archive" -C "$TOOLCHAIN_DIR"
        rm -f "$archive"
    done
}

install_apt() {
    command -v apt-get >/dev/null || die "no apt-get: install g++ (static libc and libstdc++), git, file and perl, and for the other architecture its g++ cross compiler, by hand"
    local sudo=""
    [ "$(id -u)" -eq 0 ] || sudo="sudo"
    local pkgs=(build-essential git file perl)
    local t c
    for t in linux-x86_64 linux-arm64; do
        wants "$t" || continue
        c="$(linux_cxx "$t")"
        [ "$c" = g++ ] && continue
        pkgs+=("g++-${c%-linux-gnu-g++}-linux-gnu")
    done
    # g++-x86_64-linux-gnu is spelled g++-x86-64-linux-gnu in Debian.
    pkgs=("${pkgs[@]/g++-x86_64-linux-gnu/g++-x86-64-linux-gnu}")
    say "apt: ${pkgs[*]}"
    $sudo apt-get update -q
    $sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends "${pkgs[@]}"
}

# A static C++ program per Linux compiler: catches a missing libc.a or libstdc++.a now, not after a long build.
check_static() {
    local t c
    probe_dir="$(mktemp -d)"
    trap 'rm -rf "$probe_dir"' EXIT
    local dir="$probe_dir"
    printf '#include <string>\n#include <thread>\nint main() { std::thread t([] {}); t.join(); return std::string("ok").size() == 2 ? 0 : 1; }\n' > "$dir/probe.cpp"
    for t in linux-x86_64 linux-arm64; do
        wants "$t" || continue
        c="$(linux_cxx "$t")"
        command -v "$c" >/dev/null || die "$c not found after the installation"
        "$c" -std=c++11 -O2 -static -pthread "$dir/probe.cpp" -o "$dir/probe-$t"
        file "$dir/probe-$t" | grep -q 'statically linked' || die "$c did not link statically"
        say "$t: $c links static C++ programs"
    done
    if wants macos-universal || wants macos-arm64 || wants macos-x86_64; then
        c++ -std=c++11 -O2 -arch arm64 -arch x86_64 "$dir/probe.cpp" -o "$dir/probe-mac"
        say "macOS: $(lipo -archs "$dir/probe-mac") from $(c++ --version | head -n 1)"
    fi
}

say "host ${host_os} ${host_arch}; targets: ${targets[*]}"
if [ "$host_os" = Darwin ]; then
    install_mac
else
    install_apt
fi
if [ -e .git ] || [ -f .gitmodules ]; then
    git submodule update --init --recursive
fi
check_static
say "ready: make delivery DELIVERY_TARGETS=\"${targets[*]}\""
