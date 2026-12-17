#!/usr/bin/env bash
set -euo pipefail

VERSION=2.5.1
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/third_party/oidn"

case "$(uname -s)-$(uname -m)" in
  Darwin-arm64) PKG="oidn-$VERSION.arm64.macos"; SHA256=98e0aca8e7ab69e9f4f0191582a500fd8b0d9085d68662f18ab6469e934a6efd ;;
  Linux-x86_64) PKG="oidn-$VERSION.x86_64.linux"; SHA256=743c3e2aff8c220d5d70fe6cb970fb3d36f2702d2693c61d1d148e404cf37cd6 ;;
  *) echo "no official OIDN package for $(uname -s)-$(uname -m)" >&2; exit 1 ;;
esac

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
echo "downloading $PKG ..."
curl -sSfL -o "$TMP/oidn.tar.gz" "https://github.com/OpenImageDenoise/oidn/releases/download/v$VERSION/$PKG.tar.gz"
echo "$SHA256  $TMP/oidn.tar.gz" | shasum -a 256 -c - >/dev/null || { echo "checksum mismatch" >&2; exit 1; }
tar xzf "$TMP/oidn.tar.gz" -C "$TMP"
rm -rf "$DEST"
mkdir -p "$(dirname "$DEST")"
mv "$TMP/$PKG" "$DEST"

if [ "$(uname -s)" = Darwin ]; then
  cd "$DEST/lib"
  for lib in *.dylib; do
    [ -L "$lib" ] && continue
    install_name_tool -id "$DEST/lib/$(otool -D "$lib" | tail -1 | sed 's|@rpath/||')" "$lib" 2>/dev/null
    for dep in $(otool -L "$lib" | awk '/@rpath\//{print $1}'); do
      install_name_tool -change "$dep" "$DEST/lib/${dep#@rpath/}" "$lib" 2>/dev/null
    done
    codesign -f -s - "$lib" 2>/dev/null
  done
else
  echo "note: at runtime, add $DEST/lib to LD_LIBRARY_PATH (or your binary's rpath)."
fi
echo "OIDN $VERSION installed to $DEST"
