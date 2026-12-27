#!/bin/sh
# C++ → WebAssembly, нужен clang с wasm-ld
cd "$(dirname "$0")" && clang++ --target=wasm32 -O3 -ffast-math -mbulk-memory -fno-exceptions -nostdlib -Wall -Wl,--no-entry -Wl,-z,stack-size=65536 -o softbody.wasm softbody.cpp
