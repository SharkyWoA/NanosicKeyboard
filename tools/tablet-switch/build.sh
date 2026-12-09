#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$ROOT/build}"
mkdir -p "$OUT"

if [ -n "${LLVM_MINGW_BIN:-}" ]; then
  CC="$LLVM_MINGW_BIN/aarch64-w64-mingw32-clang"
  WINDRES="$LLVM_MINGW_BIN/aarch64-w64-mingw32-windres"
else
  CC="$(command -v aarch64-w64-mingw32-clang || find "$HOME/.winsheng_llvm_mingw" -name aarch64-w64-mingw32-clang 2>/dev/null | head -n 1)"
  WINDRES="$(command -v aarch64-w64-mingw32-windres || find "$HOME/.winsheng_llvm_mingw" -name aarch64-w64-mingw32-windres 2>/dev/null | head -n 1)"
fi

if [ -z "$CC" ] || [ -z "$WINDRES" ]; then
  echo "ERROR: aarch64-w64-mingw32-clang/windres not found. Set LLVM_MINGW_BIN." >&2
  exit 1
fi

python3 "$ROOT/gen_ico.py" "$OUT/app.ico"
"$WINDRES" -I "$OUT" -I "$ROOT/src" -i "$ROOT/src/app.rc" -O coff -o "$OUT/app.res"
"$CC" -O2 -Wall -Wextra -mwindows -municode \
  -finput-charset=UTF-8 \
  -I "$ROOT/src" \
  "$ROOT/src/main.c" "$OUT/app.res" \
  -o "$OUT/ShengTabletSwitch.exe" \
  -luser32 -lgdi32 -lshell32 -ladvapi32 -lsetupapi -lcfgmgr32 -lcomctl32 -lm

ls -lh "$OUT/ShengTabletSwitch.exe"
