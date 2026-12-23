#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

cargo fmt --all -- --check
cargo check --workspace --locked
cargo check --workspace --locked --target thumbv7em-none-eabihf
cargo clippy --workspace --locked --all-targets -- -D warnings
cargo test --locked -p fusb302-driver --test hardware
cargo test --locked -p fusb302-pd --lib --test attach --test receive --test sniffer --test transport --test hard_reset
cargo test --locked --workspace --doc
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --locked --no-deps
