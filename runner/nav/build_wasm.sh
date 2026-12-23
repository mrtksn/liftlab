#!/bin/sh
# Builds the page's near_core.c (near_wasm.c): embedded as base64 in js/near-wasm.js. Needs clang with the wasm32 target
# and wasm-ld (Homebrew's llvm and lld), as fc/build_wasm.sh does.
set -e
cd "$(dirname "$0")"
CC=clang; [ -x /opt/homebrew/opt/llvm/bin/clang ] && CC=/opt/homebrew/opt/llvm/bin/clang
"$CC" --target=wasm32 -O2 -ffreestanding -nostdlib -fno-builtin -Wall -Wextra \
  -Wl,--no-entry -Wl,--strip-all -Wl,--initial-memory=262144 -Wl,-z,stack-size=32768 -o near.wasm near_wasm.c near_core.c
node -e "const b=require('fs').readFileSync('near.wasm');require('fs').writeFileSync('../../js/near-wasm.js','\'use strict\';\n// What is around the drone (runner/nav/near_core.c) built to WebAssembly by runner/nav/build_wasm.sh.\nconst NEAR_WASM_B64 = \''+b.toString('base64')+'\';\n');console.log('near.wasm',b.length,'bytes')"
rm near.wasm
