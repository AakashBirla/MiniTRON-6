#!/bin/bash
# Host tests. Needs g++ only. The build goes to a temporary directory.
set -e
cd "$(dirname "$0")/.."
OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
python3 -B tools/check_design.py
g++ -std=c++11 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=undefined -I lib/mt6_common/src test_host/test_all.cpp -o "$OUT/test_all"
"$OUT/test_all"
