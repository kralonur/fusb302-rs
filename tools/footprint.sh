#!/usr/bin/env bash
# Size a linked TX + RX path without a board, runtime or policy engine.
set -euo pipefail
cd "$(dirname "$0")/.."
arch=thumbv7em-none-eabihf
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
export CARGO_PROFILE_RELEASE_OPT_LEVEL=s CARGO_PROFILE_RELEASE_CODEGEN_UNITS=1
export CARGO_PROFILE_RELEASE_PANIC=abort CARGO_PROFILE_RELEASE_LTO=fat
cargo build -p fusb302-pd --locked --release --target "$arch" --target-dir "$out"

# Use only normal dependencies. Cargo's examples would also enable host test features.
mkdir "$out/deps"
find "$out/$arch/release" -name 'lib*-*.rlib' -exec cp -t "$out/deps" {} +
find "$out/release" -name 'lib*.so' -exec cp -t "$out/deps" {} +
args=()
for lib in embedded_hal_async fusb302_driver fusb302_pd pd_phy; do
    files=("$out/deps/lib$lib"-*.rlib)
    args+=(--extern "$lib=${files[0]}")
done
rustc --edition 2024 --target "$arch" -L "dependency=$out/deps" "${args[@]}" \
    -C panic=abort -C opt-level=s -C codegen-units=1 -C lto=fat -C link-arg=--entry=main \
    --emit=link,llvm-ir --out-dir "$out" tools/footprint.rs
llvm-size "$out/footprint"
echo 'Bytes: adapter + session, TX future, RX future, whole exchange future'
awk '/^define .*@sizes\(/ { sizes=1 } sizes && /store i32/ { print $3+0 } sizes && /^}/ { exit }' "$out/footprint.ll"
