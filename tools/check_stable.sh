#!/usr/bin/env sh
# Gate for `make build-stable`: succeeds only when the working tree is clean
# and HEAD is exactly the commit of an annotated tag fw/<FW_VERSION> whose
# message contains STABLE. Usage: check_stable.sh [repo_dir]
set -u

repo="${1:-.}"
fail() {
	echo "build-stable refused: $*" >&2
	echo "  Tag a verified commit with:" >&2
	echo "    git tag -a fw/<ver> <commit> -m \"FW <ver>: STABLE <notes>\"" >&2
	exit 1
}

version_h="$repo/src/version.h"
[ -f "$version_h" ] || fail "$version_h not found"
ver=$(sed -n 's/^#define FW_VERSION[[:space:]]*"\([0-9][0-9.]*\)".*/\1/p' "$version_h")
[ -n "$ver" ] || fail "cannot read FW_VERSION from $version_h"
tag="fw/$ver"

git -C "$repo" rev-parse --git-dir >/dev/null 2>&1 || fail "not a git repository"

if [ -n "$(git -C "$repo" status --porcelain 2>/dev/null)" ]; then
	fail "working tree is dirty (commit or stash changes first)"
fi
[ "$(git -C "$repo" cat-file -t "refs/tags/$tag" 2>/dev/null)" = "tag" ] ||
	fail "annotated tag $tag does not exist (FW_VERSION=$ver)"
head=$(git -C "$repo" rev-parse HEAD)
tagged=$(git -C "$repo" rev-parse "refs/tags/$tag^{commit}")
[ "$head" = "$tagged" ] ||
	fail "HEAD ($(echo "$head" | cut -c1-7)) is not at $tag ($(echo "$tagged" | cut -c1-7))"
first=$(git -C "$repo" for-each-ref --format='%(contents:subject)' "refs/tags/$tag")
printf '%s\n' "$first" | grep -Eq "^FW $(printf '%s' "$ver" | sed 's/\./\\./g'): STABLE( |\$|\()" ||
	fail "first line of tag $tag must be 'FW $ver: STABLE ...' (got: $first)"

echo "build-stable OK: $tag @ $(echo "$head" | cut -c1-7)"
