#!/bin/bash
set -euo pipefail
p=$(mktemp -d)
trap 'rm -rf "$p"' EXIT
mkdir -p build
g++ -O3 -std=c++17 -ffp-contract=off tests/safety.cpp -o build/verify
sha256sum -c results/frozen.sha256 >/dev/null
sha256sum -c results/inputs.sha256 >/dev/null
for group in "${@:-}";do
    if [[ -z "$group" ]];then build/verify;break;fi
    tar -xzf "${group}_profiles.tar.gz" -C "$p"
    build/verify "$group" "$p/profiles/$group" |tee "results/${group}_checks.txt"
done
