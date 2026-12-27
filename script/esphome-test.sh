#!/usr/bin/env bash
# Validate, then compile, ESPHome configurations in the official Docker image. CI runs this too.
#
# Usage: script/esphome-test.sh [config.yaml ...]   (paths relative to the repo root)
#        script/esphome-test.sh --list               (print the default configs; CI makes one job of each)
#
# With no arguments it covers example.yaml and every test/*.yaml, so a new test config needs no other change.
#
# Environment:
#   ESPHOME_VERSION  image tag (default: the contents of .esphome-version)
#   ESPHOME_CACHE    host directory for toolchains and build output (default: ~/.cache/esphome)
set -euo pipefail
cd "$(dirname "$0")/.."

defaults=(example.yaml test/*.yaml)
if [[ ${1:-} == --list ]]; then
    printf '%s\n' "${defaults[@]}"
    exit 0
fi

configs=("$@")
[[ ${#configs[@]} -gt 0 ]] || configs=("${defaults[@]}")

version=${ESPHOME_VERSION:-$(<.esphome-version)}
cache=${ESPHOME_CACHE:-$HOME/.cache/esphome}
mkdir -p "$cache/cache" "$cache/build"

# Validate everything before the slow compiles. ESPHome runs each file and prints a pass/fail summary.
# ESPHOME_DATA_DIR keeps root-owned .esphome/ directories out of the checkout.
for action in config compile; do
    docker run --rm \
        -v "$PWD:/config" \
        -v "$cache/cache:/cache" \
        -v "$cache/build:/build" \
        -e ESPHOME_DATA_DIR=/build/.data \
        "esphome/esphome:$version" "$action" "${configs[@]}"
done
