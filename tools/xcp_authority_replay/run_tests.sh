#!/bin/sh
# usage (from the repo/worktree root): tools/xcp_authority_replay/run_tests.sh [extra pytest args]. Needs Colima + oprad-ui:py312.
T=openpilot/starpilot/car/honda/tests
docker run --rm -v "$PWD":/work -w /work -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/work:/work/openpilot:/work/opendbc_repo:/work/msgq_repo:/work/panda:/work/rednose_repo oprad-ui:py312 \
  sh -c 'pip install -q pillow >/dev/null 2>&1; python -m pytest -q -p no:cacheprovider --continue-on-collection-errors "$@"' sh "$T"/test_held_vrel_slope_bound.py "$T/test_radar_camera_witness.py" "$T/test_xcp_radar_assist.py" \
  "$T/test_bosch_a_lead_accel_bounds.py" "$T/test_xcp_glitch_grace.py" "$T/test_near_newborn_bound.py" "$T/test_radar_lead_keep.py" "$T/test_radar_pipeline.py" \
  "$T/test_radar_camera_slow_bound.py" "$T/test_xcp_range_authority.py" openpilot/selfdrive/controls/tests/test_adjacent_leads.py openpilot/selfdrive/controls/tests/test_voacc.py "$@"
