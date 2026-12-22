#!/bin/sh
# usage: run_radard.sh <A|B> <xcp on|off> <fix on|off> OUT.pkl [--segs a:b]   (from the worktree root; Colima + oprad-ui:py312)
# route A = ~/.cache/flipdiag_tmp (r/00000017--a902d11cc4), route B = ~/.cache/oprad-replay/peter_rlog (r/00000147--8f48b7251e); outputs in ~/.cache/xcp_authority_tmp/o
R=$1; X=$2; F=$3; OUT=$4; shift 4
if [ "$R" = A ]; then RD="$HOME/.cache/flipdiag_tmp"; else RD="$HOME/.cache/oprad-replay/peter_rlog"; fi
mkdir -p "$HOME/.cache/xcp_authority_tmp/o"
# optional SCHEMA env: a tree with xcpRadar in log.capnp, used only to read the rlogs (unset: an empty dir is mounted, so replay_radard.py uses /work cereal)
SCH="${SCHEMA:-$HOME/.cache/xcp_authority_tmp/noschema}"; mkdir -p "$SCH"
docker run --rm -v "$PWD":/work:ro -v "$SCH":/schema:ro -v "$RD":/route:ro -v "$HOME/.cache/xcp_authority_tmp/o":/o -w /work -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/work:/work/openpilot:/work/opendbc_repo:/work/msgq_repo:/work/panda:/work/rednose_repo oprad-ui:py312 \
  python -I tools/xcp_authority_replay/replay_radard.py "/o/$OUT" --xcp "$X" --fix "$F" "$@"
