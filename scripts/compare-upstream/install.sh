#!/bin/bash
# Installs the comparison harness into a source tree of stock OpenRocket or of OpenRocket Plus.
#
#   install.sh <tree-root> <upstream|orp|forkpoint> [class-name-prefix ...]
#
# upstream = stock OpenRocket 24.12; forkpoint = upstream OpenRocket at the fork point 1a6bdda98;
# orp = OpenRocket Plus.
#
# With prefixes, only the harness classes whose file names start with one of them are installed
# (plus the shared CompareEnv, Compat and DefaultPreferences).
#
# Copies src/common and src/<variant> into <tree>/core/src/test/java/info/openrocket/core/compare/,
# copies the public inputs the harness reads (from this repository) into <tree>/compare-inputs/,
# and appends a small block to <tree>/core/build.gradle (once) that forwards every Gradle property
# -PcompareXyz=v to the test JVMs as the system property compare.xyz=v and sets the test heap
# (-PcompareHeap, else -PtestHeap, else 5g). Nothing else in the tree is changed.
set -euo pipefail
tree=$(cd "$1" && pwd)
variant=$2
shift 2
prefixes=("$@")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
case $variant in upstream|orp|forkpoint) ;; *) echo "variant must be upstream, orp or forkpoint" >&2; exit 2 ;; esac
[[ -f "$tree/core/build.gradle" ]] || { echo "$tree is not an OpenRocket source tree" >&2; exit 2; }

dest="$tree/core/src/test/java/info/openrocket/core/compare"
rm -rf "$dest"
mkdir -p "$dest"
for f in "$here"/src/common/info/openrocket/core/compare/*.java "$here"/src/"$variant"/info/openrocket/core/compare/*.java; do
	name=$(basename "$f")
	keep=1
	if [[ ${#prefixes[@]} -gt 0 ]]; then
		keep=0
		for p in CompareEnv Compat DefaultPreferences "${prefixes[@]}"; do
			[[ $name == "$p"* ]] && keep=1
		done
	fi
	if [[ $keep == 1 ]]; then cp "$f" "$dest/"; fi
done

inputs="$tree/compare-inputs"
rm -rf "$inputs"
mkdir -p "$inputs/sounding_rockets"
cp "$repo/paper/data/csv/rasaero_published_altitude_2026_10_15.csv" "$inputs/"
cp "$repo"/paper/data/ork/sounding_rockets/*.ork "$inputs/sounding_rockets/"

marker="// compare-upstream harness settings"
if ! grep -qF "$marker" "$tree/core/build.gradle"; then
	cat >> "$tree/core/build.gradle" <<'EOF'

// compare-upstream harness settings (appended by scripts/compare-upstream/install.sh)
tasks.withType(Test).configureEach { Test t ->
    t.maxHeapSize = (project.findProperty('compareHeap') ?: project.findProperty('testHeap') ?: '5g')
    project.properties.each { k, v ->
        if (k.startsWith('compare') && k.length() > 7 && v != null) {
            t.systemProperty('compare.' + k.substring(7, 8).toLowerCase() + k.substring(8), v.toString())
        }
    }
}
EOF
fi
echo "installed $variant harness into $tree"
