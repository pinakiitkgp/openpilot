# EPS tools

Tools for validating and flashing Honda and Acura electric power steering (EPS)
firmware (`.rwd` images) from a comma device. Use them from StarPilot's Galaxy web page
or from the command line.

Canonical repository: [RiskyBiscuit-arc/eps-tools](https://github.com/RiskyBiscuit-arc/eps-tools).
No firmware images are included.

## Risks and liability

**Read this before you flash anything.**

- **You can lose power steering.** If a flash fails or is interrupted after the EPS
  has been erased, the car has no power-steering assist until the EPS is flashed
  again successfully. Steering without assist takes much more effort and is
  dangerous at speed. Recovery is not guaranteed: a failed flash can permanently
  brick the EPS, which then has to be replaced.
- **Modified firmware changes how your car steers.** An EPS image that is not the
  factory one can change steering assist, steering limits, and the EPS's fault
  monitoring. Nothing in these tools checks that an image is safe to drive on,
  only that it is well formed and matches your EPS.
- **You use these tools entirely at your own risk.** They are provided as-is, with
  no warranty of any kind, express or implied. The authors and contributors accept
  no liability for any damage to your car, its EPS or any other part, or for any
  injury, loss or legal consequence that results from using them.
- **You are responsible for your vehicle.** Modifying EPS firmware may void your
  vehicle's warranty, affect your insurance coverage, and may not be legal for road
  use where you live. Check before you drive on modified firmware. You are
  responsible for making sure your car is safe to drive.
- **Not affiliated with Honda or Acura.** These tools are not made, endorsed or
  supported by Honda, Acura, comma.ai, or any dealer.

If you are not prepared to be without power steering, or to recover the EPS
yourself, do not flash.

## Before you start

- **The right image.** An `.rwd` image made for your exact EPS part number. The
  tools show which images match the EPS in your car.
- **A stock recovery image.** A known-good factory `.rwd` for your exact EPS, kept on
  the comma in `/data/media/0/eps_tools/` (see below). It is how you get back to
  stock if something goes wrong.
- **The car parked**, in a safe place, with the battery in good condition. A battery
  maintainer helps: a flash must not lose power partway through.
- **No openpilot update during a flash.**

## Get your .rwd onto the comma

Either:

- **Upload it in Galaxy:** **Tools → EPS Flasher → Upload .rwd**, from a phone or
  computer on the same network as the comma. It is saved to
  `/data/media/0/eps_tools/`.
- **Copy it yourself**, for example with `scp`, into one of these folders:

| Folder on the comma | After an openpilot update |
| --- | --- |
| `/data/media/0/eps_tools/` (recommended) | kept |
| `/data/openpilot/eps_tools/rwd/` | deleted |

```sh
scp 39990-XXX-A000.rwd comma@<comma-ip>:/data/media/0/eps_tools/
```

Galaxy and `flash.py` both list images from either folder, plus any in
`/data/openpilot/eps_tools/` itself. An openpilot update deletes every `.rwd`
inside `/data/openpilot`, because firmware files are git-ignored there, so keep
your stock recovery image in `/data/media/0/eps_tools/`.

## Flash from Galaxy

Open Galaxy and go to **Tools → EPS Flasher**.

1. The page shows the firmware your EPS reports and whether the car is parked.
   Images that match your EPS are listed first; **Show all** lists the rest.
2. Pick an image. An image that fails validation is listed with the reason and
   can't be used. An image that doesn't match your EPS needs an extra confirmation.
3. **Run a dry run first.** It goes through everything up to the point where the
   EPS would be erased, then stops.
4. To flash, confirm the car is fully off and press **FLASH**. Follow the steps
   on the page (turn the ignition on with the engine off when asked).
5. Afterwards, **Run EPS check** shows whether the EPS answers and which firmware
   it reports. Passing it does not prove steering works: turn the car off and on
   again and check for steering assist before you drive.

Good to know:

- **Starting a flash and pressing buttons need a local connection** to the comma.
  Over the remote Galaxy tunnel the page can only watch.
- **openpilot keeps running.** Only `pandad` stops while the flash holds the panda;
  the device screen and Galaxy stay up. Reboot, shutdown and uninstall requests
  wait until the flash ends, then `pandad` comes back on its own.
- **Closing the page doesn't stop a flash.** Reopen it to see where it is. The raw
  output is under **Technical details** and in `/dev/shm/eps_flash/worker.log`.

## Flash manually from the command line: flash.py

The manual way to flash, without Galaxy. On the comma, over SSH:

```sh
cd /data/openpilot/eps_tools
python3 flash.py
```

`flash.py` lists the images that match your EPS (when the car's fingerprint is
cached), validates the one you pick, asks you to turn the car off, and stops
openpilot. It then asks for ignition on with the engine off, finds the EPS's CAN
bus, offers a dry run, and only programs after you type `FLASH`. After a
successful flash it offers an EPS communication check and to restore openpilot or
reboot. If programming fails, it offers a retry.

Don't skip validation or the dry run.

## If a flash fails

- Don't drive the car. It may have no power-steering assist.
- Read the error before retrying: on the Galaxy page under **Technical details**,
  or in the `flash.py` output.
- Retry with the same image, or flash your stock recovery image. Both Galaxy and
  `flash.py` offer a retry after a failed flash.
- `python3 eps-diag.py -b 1 --recovery` checks whether the EPS answers and adds
  troubleshooting guidance.

Recovery is not guaranteed.

## Advanced tools

Run these from the tools folder (`/data/openpilot/eps_tools/`). `opendbc` and
`panda` come from the openpilot install; prefix commands with
`PYTHONPATH=/data/openpilot` if you get import errors.

### eps-update.py (low-level backend)

The programming backend that `flash.py` and Galaxy run. Use `flash.py` or Galaxy
instead; call `eps-update.py` directly only if you know you need to. To run it directly, stop openpilot with the car off
(`sudo systemctl stop comma`, then `tmux kill-session -t comma`), turn the ignition
on with the engine off, and pick the CAN bus yourself:

```sh
# Dry run: stops before erase and programming.
python3 eps-update.py rwd/YOUR_FIRMWARE.rwd -b 1
# Programming: --danger is required.
python3 eps-update.py rwd/YOUR_FIRMWARE.rwd -b 1 --danger
```

Bus 1 is only the default, not necessarily right for your car. Restore openpilot or
reboot when finished. `--mock` rehearses a dry run without hardware; `--danger`
never runs on the mock.

There is no checksum bypass. `--skip-checksum` was removed: flashing an image with
invalid checksums can brick the EPS. If a genuine image is rejected, fix the checker
for that layout instead.

### eps-diag.py (communication check)

With the ignition on, the engine off and openpilot stopped:

```sh
python3 eps-diag.py
python3 eps-diag.py -b 1 --addr 0x18DA30F1   # pin the bus and address
python3 eps-diag.py -b 1 --recovery          # add troubleshooting guidance
```

Results are **communication confirmed**, **communication not confirmed**, or
**check could not run** (exit codes 0, 1 and 2). A negative UDS response still
confirms communication. Silence is inconclusive, not proof of a dead EPS. No result
proves that steering works. `--sniff-only` returns 1 when it sees no responses;
`--scan` returns 0 when any ECU responds, which doesn't specifically confirm the EPS.

### check_rwd.py (validate an image offline)

```sh
python3 check_rwd.py rwd/YOUR_FIRMWARE.rwd
python3 check_rwd.py rwd/*.rwd
```

Both flashers run the same checks, and nothing bypasses them. Every image is
checked for:

- the container structure and file checksum;
- the headers the flasher reads (ECU address, software IDs, seed secrets);
- the declared payload length;
- both firmware checksums: the word sum at `length - 0x80` and the negative word
  sum at `length - 2` of the decrypted block.

The layout is the same for every known image. For example, 0x4c000-byte blocks
(Civic TBA/TEA/TGG/TGN, Clarity TRW) are checked at 0x4bf80/0x4bffe, 0x6c000 (CR-V
TLA, Insight TXM) at 0x6bf80/0x6bffe, and 0x74000 (RDX TJB, Odyssey THR) at
0x73f80/0x73ffe.

Odyssey (`39990-THR`) and RDX (`39990-TJB`) images also have their runtime ROM
CRCs checked: CRC-32/BZIP2 over flash `0x40000-0x4FF60` stored at `0x4FF7C`, and
over `0x60000-0x6FF60` stored at `0x6FF7C`. The EPS recomputes these while it runs,
so a stale one passes the checksums above but faults the EPS a second or two after
it starts steering. Their monitor copy of the LKAS calibration must also match: every
field (speed clamps, override fade, target map, trackers, P/D/u clamps, helper
E/F/G/H, Kd, Kp) must equal its shadow in every populated row (THR banks 1-7 at
`0x67B00`, TJB rows 0-4 at `0x62E00`, rows `0x300` apart).

Ridgeline (`39990-T6Z`) images are a different family (V850, flash `0x10000`,
length `0x50000`) with their own checks: the payload is decrypted with the header-5
keys as `k0 + (k1 ^ (byte - k2))`, must contain `HNAB` and a T6Z part number, and
each Honda bank (`0x0-0xA000`, `0xA000-0x1D000`, `0x1D000-0x4FF00`) plus the
bootloader's FF01 validate span (`0x0-0x4FF00`) must sum to 0 as little-endian
32-bit words. A valid T6Z image is still refused by `eps-update.py`, `flash.py` and
Galaxy: it needs its own bootloader sequence (FF00/FF01), which these tools don't
implement.

Malformed images and failed checks return a nonzero exit status.

## Installing the tools

**In your openpilot fork (recommended).** Copy the whole `eps_tools/` folder into
the root of your fork, next to `selfdrive/`, and commit it. Once the fork is
installed, the tools are at `/data/openpilot/eps_tools/`. See
[CONTRIBUTING.md](CONTRIBUTING.md) for pulling in later updates.

**Standalone copy.** To use the tools without adding them to a fork, copy
`eps_tools/` to `/data/media/0/eps_tools/` on the comma, where openpilot updates
leave it alone, and run `python3 flash.py` from there. It still uses the installed
openpilot's `opendbc` and `panda`. A copy dropped into `/data/openpilot/eps_tools/`
also works but is deleted by the next update.

## Files

```
eps_tools/
  flash.py          manual (command-line) flasher, with the same guided steps as Galaxy
  flash_worker.py   the same guided flow for a GUI (Galaxy's EPS Flasher page); runs detached
  flash_ipc.py      status and command files a GUI uses to drive flash_worker.py
  eps-update.py     low-level programming backend that flash.py and Galaxy run
  check_rwd.py      offline .rwd validator (standard library only)
  eps-diag.py       EPS communication check (sniff, UDS ping, part number)
  rwd_format/       Python 3 .rwd container parser (0x5A/0x31)
  rwd_xray/         reference copy of cfranyota/rwd-xray @ 8d8e1ff (MIT): patch offsets and
                    table values per EPS, table and checksum search tools. Its format/ is the
                    Python 2 original of rwd_format/, which is the one to run.
  rwd/              local firmware images (none included; see rwd/README.md)
```

## Credits

Thanks to mmmorks for the original flasher scripts, and to
[RiskyBiscuit-arc](https://github.com/RiskyBiscuit-arc) for porting them to the
current opendbc layout and adding the safety checks.
