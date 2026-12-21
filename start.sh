#!/bin/bash
set -e
cd "$(dirname "$0")"
base=$PWD
mkdir -p "$HOME/sunray-lab" "$base/results"
src=$(mktemp -d "$HOME/sunray-lab/trial-XXXXXXXX")
report="$base/results/$(basename "$src")"
mkdir "$report"
cp -R core/. "$src/"
cd "$src"
bash -n exercise.sh
bash exercise.sh "$report"
