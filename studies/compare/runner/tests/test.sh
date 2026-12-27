#!/bin/bash
set -euo pipefail
p=$(mktemp -d)
trap 'rm -rf "$p"' EXIT
mkdir -p build
g++ -O3 -std=c++17 -ffp-contract=off tests/verify.cpp -o build/verify
tar -xzf reduced_profiles.tar.gz -C "$p"
build/verify "$p/profiles/reduced" |tee results/session_checks.txt
sha256sum -c results/frozen.sha256 >/dev/null
sha256sum -c results/inputs.sha256 >/dev/null
