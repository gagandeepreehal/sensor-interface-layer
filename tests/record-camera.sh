#!/usr/bin/env bash
set -euo pipefail

publisher_path=$(realpath "$1")
source_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
test_dir=$(mktemp -d)
publisher_pid=''
cleanup() {
    if [[ -n "$publisher_pid" ]]; then
        kill "$publisher_pid" 2>/dev/null || true
        wait "$publisher_pid" 2>/dev/null || true
    fi
    rm -rf "$test_dir"
}
trap cleanup EXIT

cd "$test_dir"
cp "$source_dir/examples/ecal.yaml" .
mkdir recordings
"$publisher_path" synthetic-cameras >publisher.log 2>&1 &
publisher_pid=$!
sleep 2
if ! ecal_rec --record 5 --meas-root-dir "$PWD/recordings" --meas-name camera-test \
    --whitelist sensors/camera/front,sensors/camera/rear,sensors/camera/groups; then
    cat publisher.log
    exit 1
fi
kill "$publisher_pid" 2>/dev/null || true
if ! wait "$publisher_pid"; then
    cat publisher.log
    exit 1
fi
publisher_pid=''
measurement=$(find recordings -type f -name '*.hdf5' -print -quit)
if [[ -z "$measurement" ]]; then
    echo "eCAL did not create an HDF5 measurement" >&2
    cat publisher.log >&2
    exit 1
fi
h5ls "$measurement" >measurement-datasets.txt
for stream in front rear groups; do
    if ! grep -E "^sensors%2Fcamera%2F${stream}[[:space:]]+Dataset \{[1-9][0-9]*, 5\}$" \
        measurement-datasets.txt; then
        cat measurement-datasets.txt >&2
        echo "Missing or empty camera stream $stream" >&2
        exit 1
    fi
done
cat publisher.log
