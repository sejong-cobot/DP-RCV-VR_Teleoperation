#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_dir="$project_root/doosan-robot2/dsr_common2"
output_dir="$project_root/.ros2/sdk"
deps_dir="$output_dir/deps"
packages_dir="$output_dir/packages"
lib_dir="$deps_dir/usr/lib/x86_64-linux-gnu"
base_lib_dir="$deps_dir/lib/x86_64-linux-gnu"

if [[ "$(uname -m)" != "x86_64" ]]; then
  echo "현재 빌드 스크립트는 x86_64 Linux만 지원합니다." >&2
  exit 1
fi
if [[ ! -f "$source_dir/lib/humble/x86_64/libDRFL.a" ]]; then
  echo "Doosan libDRFL.a가 없습니다: $source_dir" >&2
  exit 1
fi

mkdir -p "$output_dir" "$deps_dir" "$packages_dir"
if [[ ! -f "$lib_dir/libPocoNet.so.80" || ! -f "$lib_dir/libPocoFoundation.so.80" || ! -f "$base_lib_dir/libpcre.so.3" ]]; then
  (
    cd "$packages_dir"
    apt download libpoco-dev libpocofoundation80t64 libpoconet80t64 libpcre3
  )
  for package in "$packages_dir"/*.deb; do
    dpkg-deb -x "$package" "$deps_dir"
  done
fi

g++ -std=c++17 -O2 -fPIC -shared \
  -I "$source_dir/include" \
  "$project_root/src/doosan_teleop/teleop/doosan_sdk.cpp" \
  "$source_dir/lib/humble/x86_64/libDRFL.a" \
  -L "$lib_dir" -lPocoNet -lPocoFoundation -lpthread \
  -Wl,--disable-new-dtags,-rpath,"$lib_dir:$base_lib_dir" \
  -o "$output_dir/libdoosan_ik.so"

echo "Doosan SDK 준비 완료: $output_dir/libdoosan_ik.so"
