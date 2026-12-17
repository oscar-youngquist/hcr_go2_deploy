#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
# Verify the immutable handoff before extraction; runtime startup additionally
# checks its pinned manifest and every listed file, not just this ZIP checksum.
archive="${1:-../nov29_14000_handoff.zip}"
# Choose by verified bytes, not an arbitrary filename. The known exports stay
# immutable, and extraction never replaces the original default policy.
archive_hash=$(sha256sum "$archive")
case "${archive_hash%% *}" in
  32fc5cdba5b5b34d4543cb090f1a16fe3dce35840ad7ba72e96d87e5260ca642) bundle=nov29_14000_handoff ;;
  e1d842e273724a534c694e69e9e0a50a5c7a2ff2a3ca250cfa867e5273b4a318) bundle=liquid_finetuned_24000_handoff ;;
  afe89943b79fc795743885cfd6fd714ccb36af965b6659f88e6a8b7d78b54d19) bundle=go2_rss_full_17500 ;;
  *) printf 'Unrecognized HardPACT archive checksum: %s\n' "$archive" >&2; exit 1 ;;
esac
mkdir -p models
# Preserve an existing extraction. Local modifications will be caught by native
# manifest verification rather than overwritten silently by repeated preparation.
if [ ! -d "models/$bundle" ]; then unzip -q "$archive" -d models; fi
mkdir -p build/hardpact-deps
# Download a fixed release only when absent, then verify content even for a
# cached file. CMake repeats this check before using the header-only backend.
source_archive=build/hardpact-deps/proxsuite-v0.7.3.tar.gz
if [ ! -f "$source_archive" ]; then
  curl -L --fail https://github.com/Simple-Robotics/proxsuite/archive/refs/tags/v0.7.3.tar.gz -o "$source_archive"
fi
printf '%s  %s\n' e634babff534c8812c6dbc6b022b1d01f9a2a4a9a73cf87a6dc299a4de996904 "$source_archive" | sha256sum -c -
if [ ! -d build/hardpact-deps/proxsuite-0.7.3 ]; then tar -xzf "$source_archive" -C build/hardpact-deps; fi
