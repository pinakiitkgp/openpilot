#!/bin/sh
# usage: run_all_radard.sh <A|B>: three radard replays (xcp off = positive control, xcp on fix off = current assist, xcp on fix on = this change)
R=$1
for cfg in off:off on:off on:on; do x=${cfg%:*}; f=${cfg#*:}; tools/xcp_authority_replay/run_radard.sh "$R" "$x" "$f" "${R}_rd_${x}_${f}.pkl" 2> "$HOME/.cache/xcp_authority_tmp/o/${R}_rd_${x}_${f}.err"; done
