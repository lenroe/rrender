#!/usr/bin/env bash
# Publish a rendered catalog to the gh-pages branch of a remote, replacing what is there.
#   scripts/publish-gallery.sh [dir] [remote]
set -euo pipefail

SITE="${1:-out/catalog}"
REMOTE="$(git remote get-url "${2:-origin}" 2>/dev/null || echo "${2:-origin}")"
[ -f "$SITE/index.html" ] || { echo "$SITE/index.html not found: run cargo catalog first" >&2; exit 1; }

STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
cp -R "$SITE"/. "$STAGE"
touch "$STAGE/.nojekyll"
git -C "$STAGE" init -q -b gh-pages
git -C "$STAGE" add -A
git -C "$STAGE" -c user.name="$(git config user.name)" -c user.email="$(git config user.email)" commit -q -m "Publish the parts gallery"
git -C "$STAGE" push -q --force "$REMOTE" gh-pages
du -sh "$SITE"
