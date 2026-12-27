#!/usr/bin/env bash
# pip-install the ESPHome release named in .esphome-version ("stable" means the newest release).
# Used by CI for lint and the host tests. ESPHOME_VERSION overrides the file.
#
# Note: on a Python too old for the newest ESPHome, pip quietly picks an older release.
set -euo pipefail
cd "$(dirname "$0")/.."

version=${ESPHOME_VERSION:-$(<.esphome-version)}
spec=esphome
[[ $version == stable ]] || spec="esphome==$version"
pip install --upgrade "$spec"
