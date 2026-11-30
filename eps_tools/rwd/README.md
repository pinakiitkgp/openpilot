# Local EPS firmware

This folder is intentionally retained. No `.rwd` firmware files are
distributed by eps-tools. Supply your own image for the exact EPS ECU,
retain a validated stock recovery image, and follow [the main README](../README.md).
Firmware files are ignored by Git. Do not commit them.

## Honda CR-V TLA-A220 Angle Mode

`pbm-star-angle` supports EPS build 0x15 only, like Biscuit Labs
`Honda-ATM-Angle-Testing` from `fa68e8d`: build 0x15 owns the driver-override
law, openpilot sends only DRIVE and STANDBY, and every earlier build (0x0E-0x14)
faults "flash build 0x15 or newer".

The November 29, 2026 reference is
`39990+TLA+A220-Angle-ATM-20261129-15.rwd`. The supplied RWD is 442,493 bytes,
passes the container and both firmware checksums, and lists `39990+TLA+A220`
in its header. Its SHA-256 is
`67187ca907b30a6d8d6129287b0eb0667d02a7c2c4aeb657124cd42fbcc0ac8c`. The build
ID it reports in 0x6A4 byte 1 is set at flash address 0x6F785 (`mov #0x15,r0`).

Against the November 25 0x0E image (SHA-256
`3b351bc9e8d60240d66167314cae36593f3cf1df28a42f5ef959c6842a6f86a7`), 1,711
bytes differ in 13 regions: the override-law routine at 0x5FBE4, a status
filter at 0x6FF04, a calibration-set select at 0x6EB78, a parameter-block loader
at 0x0F860, two new hooks in stock code (0x404BA, 0x40E2C), and the reworked
angle-mode code at 0x6FD57. The 0x0E image no longer steers with this branch;
the 0x0E branch is kept as `pbm-star-angle-0x0E`.

## Recommended flashing

Add the tools to your openpilot fork root and commit them. Once the fork is
installed on the comma, run the guided flasher from `/data/openpilot/eps_tools/`.
A standalone device copy under `/data/media/0/eps_tools/` is an alternative,
not the fork integration location. See the main README for both installations.
From the installed tools folder:

```sh
python3 flash.py
```

It handles selection, validation, power prompts, bus detection, and a recommended
dry run before explicit flash confirmation. Its optional EPS communication check
is a sanity check, not an indication that the flash failed. `eps-diag.py --recovery`
adds troubleshooting guidance when investigating an unsuccessful flash.
`eps-update.py` remains the older manual alternative and the guided tool's backend.
