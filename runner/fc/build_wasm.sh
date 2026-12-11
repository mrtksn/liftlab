#!/bin/sh
# Builds the simulator's flight controller: board.wasm (the ESP32's runtime, rt_core.c, with the step runner rn.c),
# embedded as base64 in js/board-wasm.js. Needs clang with the wasm32 target and wasm-ld (Homebrew's llvm and lld).
set -e
cd "$(dirname "$0")"
CC=clang; [ -x /opt/homebrew/opt/llvm/bin/clang ] && CC=/opt/homebrew/opt/llvm/bin/clang
"$CC" --target=wasm32 -O2 -ffreestanding -nostdlib -fno-builtin -Wall -Wextra -Wno-unused-parameter -I.. -I. \
  -Wl,--no-entry -Wl,--strip-all -Wl,--initial-memory=1048576 -Wl,-z,stack-size=131072 \
  -o board.wasm board_wasm.c rt_core.c ../rn.c
node -e "const b=require('fs').readFileSync('board.wasm');require('fs').writeFileSync('../../js/board-wasm.js','\'use strict\';\n// The simulator\'s flight controller (runner/fc/board_wasm.c) built to WebAssembly by runner/fc/build_wasm.sh.\nconst BOARD_WASM_B64 = \''+b.toString('base64')+'\';\n');console.log('board.wasm',b.length,'bytes')"
