#!/bin/sh
set -eu
if grep -REi '^[[:space:]]*#[[:space:]]*include.*(hal|stm32|main\.h|Platform|Core)' firmware_c0/App; then
    echo "FAIL: Architecture violation"
    exit 1
fi
echo "PASS: Architecture dependencies"
