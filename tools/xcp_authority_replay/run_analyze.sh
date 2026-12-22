#!/bin/sh
# usage: run_analyze.sh <A|B> [--no-planner]  (numpy lives in the oprad-ui:py312 image)
R=$1; shift
docker run --rm -v "$PWD":/work:ro -v "$HOME/.cache/xcp_authority_tmp/o":/o:ro oprad-ui:py312 python -I /work/tools/xcp_authority_replay/analyze.py /o "$R" "$@"
