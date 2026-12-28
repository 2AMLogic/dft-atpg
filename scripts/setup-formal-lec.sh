#!/usr/bin/env bash
# Build the pinned formal-lec commit outside the checkout, without root.
# Print only the directory to prepend to PATH on stdout.
set -euo pipefail

# The commit of https://github.com/2AMLogic/formal-lec that the scan
# equivalence test compares against. The repository has no tags, releases
# or version flag, so the pin is a commit hash and this is its only copy.
rev=dae50dd64eb201ae5ad4e76cc2d659d81db054a5

cache="${XDG_CACHE_HOME:-$HOME/.cache}/dft-atpg/oracles/formal-lec-$rev"
# Keep the lock beside the clone so that retrying an incomplete build
# cannot unlink the lock held by another installer.
mkdir -p "$(dirname "$cache")"
exec 9>"$cache.lock"
flock -x 9
source="$cache/formal-lec"
# Name the host target, so that a configured build target cannot move the
# executable away from the directory checked and printed here.
host="$(rustc -vV | sed -n 's/^host: //p')"
release="$source/target/$host/release"
if [[ ! -x "$release/formal-lec" ]]; then
    rm -rf "$cache"
    git clone --quiet --no-checkout https://github.com/2AMLogic/formal-lec.git "$cache"
    git -C "$cache" checkout --quiet --detach "$rev"
    CARGO_TARGET_DIR="$source/target" \
        cargo build --release --locked --target "$host" --manifest-path "$source/Cargo.toml"
fi
"$release/formal-lec" --help >/dev/null
echo "formal-lec $rev" >&2
printf '%s\n' "$release"
