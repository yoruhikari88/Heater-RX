#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
c++ -std=c++17 -Iinclude tests_host/rc116_rx_regression.cpp src/CanResearch.cpp src/McpListen.cpp src/WBus.cpp src/Rc116Rx.cpp -o "$tmp/check"
"$tmp/check"
