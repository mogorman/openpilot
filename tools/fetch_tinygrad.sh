#!/usr/bin/env bash
set -e

DIR="$(cd "$(dirname "$0")/.." && pwd)"
TINYGRAD_COMMIT="9ae5c0bd3d41b172e156ad3298b7be17d9321afe"
TINYGRAD_URL="https://github.com/tinygrad/tinygrad.git"

if [ "$(git -C "$DIR/tinygrad_repo" rev-parse HEAD 2>/dev/null || true)" = "$TINYGRAD_COMMIT" ] && \
   [ -f "$DIR/tinygrad_repo/tinygrad/__init__.py" ]; then
  exit 0
fi

echo "Fetching tinygrad at $TINYGRAD_COMMIT..."
rm -rf "$DIR/tinygrad_repo"
mkdir -p "$DIR/tinygrad_repo"
git -C "$DIR/tinygrad_repo" init -q
git -C "$DIR/tinygrad_repo" remote add origin "$TINYGRAD_URL"
git -C "$DIR/tinygrad_repo" fetch --depth 1 origin "$TINYGRAD_COMMIT"
git -C "$DIR/tinygrad_repo" checkout -q FETCH_HEAD
