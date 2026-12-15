#!/usr/bin/env sh
# Host test for tools/check_stable.sh using a throw-away repo under /tmp.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
script="$here/../tools/check_stable.sh"
tmp=$(mktemp -d /tmp/check_stable.XXXXXX)
trap 'gio trash -- "$tmp" >/dev/null 2>&1 || true' EXIT
fails=0
expect() { # name want(0|1) [repo]
	if "$script" "$tmp" >/dev/null 2>&1; then got=0; else got=1; fi
	if [ "$got" = "$2" ]; then echo "  PASS $1"; else echo "  FAIL $1"; fails=$((fails+1)); fi
}
g() { git -C "$tmp" -c user.name=t -c user.email=t@t "$@" >/dev/null; }

mkdir "$tmp/src"
printf '#define FW_VERSION "1.2.3"\n' > "$tmp/src/version.h"
g init -q; g add -A; g commit -q -m init
expect "no tag" 1
g tag fw/1.2.3
expect "lightweight tag" 1
g tag -d fw/1.2.3
g tag -a fw/1.2.3 -m "FW 1.2.3: beta"
expect "annotated without STABLE" 1
g tag -d fw/1.2.3
g tag -a fw/1.2.3 -m "FW 1.2.3: STABLE verified"
expect "stable tag at HEAD" 0
for m in "FW 1.2.3: NOT STABLE, do not flash" "FW 1.2.3: UNSTABLE" "FW 1.2.3: stable" "FW 1.2.3: beta
STABLE on later line" "FW 9.9.9: STABLE"; do
	g tag -d fw/1.2.3; g tag -a fw/1.2.3 -m "$m"
	expect "reject: $(echo "$m" | head -1)" 1
done
g tag -d fw/1.2.3; g tag -a fw/1.2.3 -m "FW 1.2.3: STABLE (owner approved). notes"
expect "stable with parenthesis" 0
echo x > "$tmp/untracked"
expect "dirty tree" 1
rm_f=$tmp/untracked; gio trash -- "$rm_f"
expect "clean again" 0
echo y >> "$tmp/src/version.h"; g commit -q -am next
expect "HEAD moved past tag" 1
[ "$fails" = 0 ] && echo "check_stable: all passed" || { echo "check_stable: $fails failed"; exit 1; }
