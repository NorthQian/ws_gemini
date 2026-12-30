#!/usr/bin/env bash
# Cache only the SDK from the official ROS 2 v1 tree, without installing it globally.
set -euo pipefail
cd "$(dirname "$0")/../src/gemini_camera"
mkdir -p vendor
cd vendor
commit=0ea4ab68f5b8ddf22998b7c45d251dc58ea2779e
case "$(uname -m)" in
  x86_64) arch=x64 ;;
  aarch64) arch=arm64 ;;
  *) echo "需要 Linux x86_64 或 aarch64。" >&2; exit 1 ;;
esac
if [[ -f OrbbecSDK/lib/$arch/libOrbbecSDK.so.1.10.37 && -f OrbbecSDK/include/libobsensor/ObSensor.hpp ]]; then
  exit 0
fi
temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT
repo=${1:-$temp/source}
if [[ $# -eq 0 ]]; then
  git init -q "$repo"
  git -C "$repo" fetch --depth=1 https://github.com/orbbec/OrbbecSDK_ROS2.git "$commit"
fi
git -C "$repo" archive "$commit" LICENSE NOTICE orbbec_camera/SDK/include "orbbec_camera/SDK/lib/$arch" | tar -x -C "$temp"
mkdir -p OrbbecSDK/lib
cp -a "$temp"/{LICENSE,NOTICE,orbbec_camera/SDK/include} OrbbecSDK/
cp -a "$temp/orbbec_camera/SDK/lib/$arch" OrbbecSDK/lib/
