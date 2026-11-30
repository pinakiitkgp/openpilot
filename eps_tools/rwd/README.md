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

### Build 0x16 (`pbm-star-angle-0x16`): Hyundai-style override

`pbm-star-angle-0x16` accepts builds 0x15 and 0x16. Build 0x16 is 0x15 with
two changes to its override law (routine 0x5FBE4), modeled on the Hyundai/Kia/
Genesis stock torque-reduction gain, which never drops to zero while active:

- No full let-go: the latch to 0 % authority (13 ticks above 1,275) is disabled,
  so the gain stays on its torque curve (100 % -> 50 % -> 15 % floor) and the
  reference stays the plan. 0x5FC68 `mov #13` -> `mov #101`; the counter
  saturates at 100.
- Slower fade: at most 4/256 per tick instead of 8/256 (0x5FD56 `mov #-8` ->
  `mov #-4`); recovery stays 1/256 per tick.
- Build ID 0x16 in 0x6A4 byte 1 (0x6F784 `mov #0x15` -> `mov #0x16`).

Build it from the 0x15 reference with
`python3 eps_tools/build_crv_a220_0x16.py <0x15 .rwd> <out .rwd>`, which
recomputes both firmware checksums and the container checksum. From the
November 29 0x15 image above it gives
`39990+TLA+A220-Angle-ATM-20261130-16.rwd`, 442,493 bytes, SHA-256
`beda20f7d067f95d776bdbf9b491d06d4f5b77eedc8c8c176d714dc60e868782`; seven
decrypted bytes differ from 0x15 (the three patches and the two checksum
words). Flash it parked, keep the 0x15 image as the recovery, and check
take-over parked and at low speed before driving: with no full let-go, the
driver always overpowers at least 15 % authority pulling toward the plan.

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
