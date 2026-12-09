#!/bin/bash
# usage: clean_map.sh <map.pgm>   (original kept as <map>.raw.pgm)
export PATH=/usr/bin:$PATH
HERE="$(cd "$(dirname "$0")" && pwd)"
PYTHONPATH="$HERE/../../lite3_bridge/src" exec python3 -m lite3_bridge.gridclean "$@"
