#!/bin/sh
# usage: run_planner.sh <A|B> <xcp on|off> <fix on|off>   feeds the matching ${R}_rd_*.pkl radar replay into LongitudinalPlanner (aarch64 acados .so checked in, no x86 build needed)
R=$1; X=$2; F=$3; N=${R}_rd_${X}_${F}
if [ "$R" = A ]; then RD="$HOME/.cache/flipdiag_tmp"; else RD="$HOME/.cache/oprad-replay/peter_rlog"; fi
docker run --rm -v "$PWD":/work:ro -v "$RD":/route:ro -v "$HOME/.cache/xcp_authority_tmp/o":/o -w /work -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/work:/work/openpilot:/work/opendbc_repo:/work/msgq_repo:/work/panda:/work/rednose_repo oprad-ui:py312 \
  python -I tools/xcp_authority_replay/planner_replay.py "/o/${R}_pl_${X}_${F}.csv" --radar "/o/$N.pkl" --lead r --exp log --segs 0:45 2> "$HOME/.cache/xcp_authority_tmp/o/${R}_pl_${X}_${F}.err"
