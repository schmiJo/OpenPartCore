#!/bin/bash
# Builds SchmiShape's engine, as it is now, against a commit of this repository, natively and as WebAssembly. SchmiShape is only
# read: its engine is copied into a folder of its own, beside a working copy of the commit, and both go afterwards.
# Usage: bash scripts/schmishape_check.sh <commit> [SchmiShape's folder]. Ends with "schmishape=ok" or "schmishape=fail".
export PATH=$HOME/.cargo/bin:$PATH CARGO_BUILD_JOBS=3
cd "$(dirname "$0")/.." || exit 1
commit=$(git rev-parse --verify "${1:-HEAD}^{commit}") || exit 1
from=${2:-$HOME/Documents/Claudespace/schmishape}/engine
dir=$(mktemp -d) || exit 1
target=$PWD/target/schmi
clean() {
  git worktree remove --force "$dir/core_shape" 2>/dev/null
  rm -rf "$dir" "$target"
}
trap clean EXIT
git worktree add -q --detach "$dir/core_shape" "$commit" || exit 1
mkdir -p "$dir/schmishape/engine"
cp -r "$from/src" "$from/Cargo.toml" "$from/Cargo.lock" "$dir/schmishape/engine/"
verdict=ok
for to in "" "--target wasm32-unknown-unknown"; do
  (cd "$dir/schmishape/engine" && nice -n 19 taskset -c 0-2 cargo build --release $to --target-dir "$target" 2>&1 | grep -E "^(error|warning: unused)|Finished" | head -20; exit "${PIPESTATUS[0]}") || verdict=fail
done
echo "schmishape=$verdict"
[ $verdict = ok ]
