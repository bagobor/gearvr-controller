#!/bin/sh
# Builds the graphical demo for the browser. The result goes to web/pkg, which
# web/viewer.html loads.
set -eu
cd "$(dirname "$0")/.."

# The wasm-bindgen tool has to be the exact version of the wasm-bindgen crate in Cargo.lock.
version=$(awk '$0 == "name = \"wasm-bindgen\"" { getline; gsub(/[^0-9.]/, ""); print; exit }' Cargo.lock)
tools="$PWD/target/web-tools"
if [ "$(wasm-bindgen --version 2>/dev/null)" = "wasm-bindgen $version" ]; then
    bindgen=wasm-bindgen
else
    bindgen="$tools/bin/wasm-bindgen"
    if [ "$("$bindgen" --version 2>/dev/null)" != "wasm-bindgen $version" ]; then
        echo "Installing wasm-bindgen $version into target/web-tools (once per version)."
        cargo install wasm-bindgen-cli --version "$version" --locked --root "$tools"
    fi
fi

if ! cargo build --release -p gearvr-viewer --lib --target wasm32-unknown-unknown; then
    echo "If the target is missing, add it with: rustup target add wasm32-unknown-unknown" >&2
    exit 1
fi
"$bindgen" --target web --no-typescript --out-dir web/pkg \
    target/wasm32-unknown-unknown/release/gearvr_viewer.wasm
echo "Built web/pkg. Serve the web folder and open viewer.html."
