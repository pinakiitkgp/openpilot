"""Export SSA telemetry from local rlog.zst segments in the order supplied."""
import argparse
import csv
from pathlib import Path
import sys

import zstandard

from openpilot.cereal import log


def rows(events):
  for event in events:
    if event.which() != 'longitudinalPlan':
      continue
    plan = event.longitudinalPlan
    if not plan._has('setSpeedAssist'):
      continue
    yield {
      'logMonoTime': event.logMonoTime, 'modelMonoTime': plan.modelMonoTime, 'valid': event.valid,
      'aTarget': plan.aTarget, 'shouldStop': plan.shouldStop, 'fcw': plan.fcw,
      'source': str(plan.longitudinalPlanSource), 'hasLead': plan.hasLead,
      **plan.setSpeedAssist.to_dict(),
    }


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('segments', type=Path, nargs='+')
  args = parser.parse_args()
  writer = None
  for segment in args.segments:
    with segment.open('rb') as src, zstandard.ZstdDecompressor().stream_reader(src) as stream:
      for row in rows(log.Event.read_multiple_bytes(stream.read())):
        if writer is None:
          writer = csv.DictWriter(sys.stdout, fieldnames=list(row))
          writer.writeheader()
        writer.writerow(row)
  if writer is None:
    print('No SSA telemetry found. Check the recording version and SSA setting.', file=sys.stderr)


if __name__ == '__main__':
  main()
