#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CXX:-g++}" -std=c++11 -Wall -Wextra -Isrc -O2 tests/host.cpp -o "$out/host"
"$out/host"
