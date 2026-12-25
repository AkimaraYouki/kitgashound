#!/usr/bin/env bash
# SIL 라이브러리 (ESP32 펌웨어 제어 코어를 PC 공유 라이브러리로)
set -euo pipefail
cd "$(dirname "$0")"
g++ -O2 -std=c++17 -fPIC -shared -Wall -Wno-unused-variable -o libqc.so qc_sil.cpp
echo "libqc.so"
