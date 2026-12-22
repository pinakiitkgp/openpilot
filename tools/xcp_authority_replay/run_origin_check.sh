#!/bin/sh
# usage: run_origin_check.sh <A|B> <xcp on|off>: replay with the UNMODIFIED origin/bob-unify-car radar.py (saved at ~/.cache/xcp_authority_tmp/radar_origin.py) overlaid, for the byte-identical check
R=$1; X=$2
if [ "$R" = A ]; then RD="$HOME/.cache/flipdiag_tmp"; else RD="$HOME/.cache/oprad-replay/peter_rlog"; fi
docker run --rm -v "$PWD":/work:ro -v "$HOME/.cache/xcp_authority_tmp/radar_origin.py":/work/openpilot/starpilot/car/honda/radar.py:ro -v "$RD":/route:ro -v "$HOME/.cache/xcp_authority_tmp/o":/o -w /work -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/work:/work/openpilot:/work/opendbc_repo:/work/msgq_repo:/work/panda:/work/rednose_repo oprad-ui:py312 \
  python -I tools/xcp_authority_replay/replay_radard.py "/o/${R}_origin_${X}.pkl" --xcp "$X" --fix off
