#!/usr/bin/env bash
# Unpack Ubuntu 24.04 amd64 binaries outside the checkout, without root.
# Print only the directory to prepend to PATH on stdout.
set -euo pipefail

if [[ $(uname -sm) != "Linux x86_64" ]]; then
    echo "The pinned oracle packages require Linux x86_64." >&2
    exit 1
fi

cache="${XDG_CACHE_HOME:-$HOME/.cache}/dft-atpg/oracles"
mkdir -p "$cache/packages"
cd "$cache"

# Paths and SHA-256 values from Ubuntu noble's universe/binary-amd64 Packages.
# Verify even on a cache hit, and extract only the verified packages.
unpack() {
    local path=$1 sha=$2 file="packages/${1##*/}"
    if [[ ! -f "$file" ]]; then
        curl -fsSL --retry 3 --remove-on-error -o "$file" \
            "https://archive.ubuntu.com/ubuntu/pool/universe/$path"
    fi
    printf '%s  %s\n' "$sha" "$file" | sha256sum --check - >&2
    dpkg-deb --extract "$file" .
}

unpack i/iverilog/iverilog_12.0-2build2_amd64.deb \
    f19394cee05ad526e0eb3873bc6c17a5828f56df17fbe2db40cb66513a2d4667
unpack y/yosys/yosys_0.33-5build2_amd64.deb \
    94247f2157ec6ce63c6638326e419975d911ace5356b3dc276d1d8b36659efbd
unpack y/yosys/yosys-abc_0.33-5build2_amd64.deb \
    916ba59b6ca6dd1b6b927c7364357c2801ccb85db7eb3ca858ac9a856270fa44

# Relocated iverilog looks for ivl and ivlpp one level above bin.
ln -sfn lib/x86_64-linux-gnu usr/x86_64-linux-gnu
printf '%s/usr/bin\n' "$PWD"
