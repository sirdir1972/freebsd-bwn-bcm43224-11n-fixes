#!/bin/sh
#
# Release check: apply patches/*.diff to a clean FreeBSD source tree and
# compare the results byte for byte with the files in src/.
#
# usage: tools/check-patches.sh <clean source root>
#   e.g. a checkout of releng/15.1 at 3eb35a58c (the baseline the patches
#   are made against), or an unmodified /usr/src of 15.1-RELEASE.
#
# Works on FreeBSD and Linux (sh, patch, cmp, mktemp).

set -eu

[ $# -eq 1 ] || { echo "usage: $0 <clean source root>" >&2; exit 2; }
root=$1
repo=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/bwn-check.XXXXXX")
trap 'rm -r "$tmp"' EXIT

# upstream path : path in src/
map="sys/dev/bwn/if_bwn.c:if_bwn.c
sys/dev/bwn/if_bwnreg.h:dev/bwn/if_bwnreg.h
sys/dev/bwn/if_bwnvar.h:dev/bwn/if_bwnvar.h
sys/dev/bwn/if_bwn_cordic.h:dev/bwn/if_bwn_cordic.h
sys/gnu/dev/bwn/phy_n/if_bwn_phy_n_core.c:if_bwn_phy_n_core.c
sys/gnu/dev/bwn/phy_n/if_bwn_phy_n_sprom.c:if_bwn_phy_n_sprom.c
sys/gnu/dev/bwn/phy_n/if_bwn_phy_n_core.h:gnu/dev/bwn/phy_n/if_bwn_phy_n_core.h"

echo "$map" | while IFS=: read -r up loc; do
	mkdir -p "$tmp/$(dirname "$up")"
	cp "$root/$up" "$tmp/$up"
done

for p in "$repo"/patches/*.diff; do
	(cd "$tmp" && patch -s -p1 < "$p") || { echo "FAIL: $p does not apply" >&2; exit 1; }
done

fail=0
echo "$map" | {
	while IFS=: read -r up loc; do
		if cmp -s "$tmp/$up" "$repo/src/$loc"; then
			echo "ok   $loc"
		else
			echo "DIFF $loc" >&2
			fail=1
		fi
	done
	exit $fail
}
