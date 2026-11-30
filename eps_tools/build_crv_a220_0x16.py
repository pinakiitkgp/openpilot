"""Usage: python3 eps_tools/build_crv_a220_0x16.py <0x15 .rwd> <0x16 .rwd out>

Build the CR-V A220 angle-mode EPS image 0x16 from Biscuit Labs' 0x15 image.

Three byte patches in the decoded 0x15 code, then the two firmware checksum words, the encryption and the container
file checksum are recomputed with the same rules eps_tools/check_rwd.py and rwd_format validate:
  0x5FC68  e00d -> e065  override law: full let-go needs 101 consecutive ticks above 1275, but the counter saturates at
                         100, so the latch to 0 % never sets. The gain law below 1275 and its 15 % floor stay as they are.
  0x5FD56  e1f8 -> e1fc  override law: the gain fades at most 4/256 per tick instead of 8/256 (recovery stays 1/256).
  0x6F784  e015 -> e016  0x6A4 byte 1 reports build 0x16.
"""
import hashlib
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_rwd import DECRYPT_LOOKUP, SUM_TRAILER, NEGATIVE_SUM_TRAILER  # noqa: E402
from rwd_format.x5a import x5a  # noqa: E402

if len(sys.argv) != 3:
  sys.exit(__doc__)
SRC, DST = sys.argv[1], sys.argv[2]
PATCHES = [  # flash address, expected 0x15 bytes, new bytes, what
  (0x5FC68, bytes.fromhex('e00d'), bytes.fromhex('e065'), 'latch count 13 -> 101 (never latches)'),
  (0x5FD56, bytes.fromhex('e1f8'), bytes.fromhex('e1fc'), 'fade step -8 -> -4 per tick'),
  (0x6F784, bytes.fromhex('e015'), bytes.fromhex('e016'), 'build ID 0x15 -> 0x16'),
]
ENCRYPT = {v: k for k, v in DECRYPT_LOOKUP.items()}
assert len(ENCRYPT) == 256

data = bytearray(open(SRC, 'rb').read())
fw = x5a(bytes(data))
blk = fw.firmware_blocks[0]
start, length = blk['start'], blk['length']
enc = fw.firmware_encrypted[0]
# locate the encrypted firmware inside the file: it is the last `length` bytes before the 4-byte file checksum
fw_off = len(data) - 4 - length
assert bytes(data[fw_off:fw_off + length]) == enc
plain = bytearray(DECRYPT_LOOKUP[b] for b in enc)

for addr, old, new, what in PATCHES:
  o = addr - start
  assert plain[o:o + 2] == old, f'0x{addr:x}: expected {old.hex()}, found {plain[o:o + 2].hex()}'
  plain[o:o + 2] = new
  print(f'patched 0x{addr:05X}: {old.hex()} -> {new.hex()}  {what}')

# the two firmware checksum words (check_rwd.checksum_definitions): a 16-bit sum of all big-endian words before the
# slot, at length - 0x80, and a negative sum at length - 2; the sum slot lies inside the negative sum's range, so it
# is written first
for func, slot in ((0, length - SUM_TRAILER), (1, length - NEGATIVE_SUM_TRAILER)):
  words = struct.unpack(f'!{slot // 2}H', bytes(plain[:slot]))
  val = (sum(words) * (-1 if func else 1)) & 0xffff
  old = plain[slot:slot + 2].hex()
  plain[slot:slot + 2] = struct.pack('!H', val)
  print(f'checksum {"negative-sum" if func else "sum":12s} at 0x{start + slot:05X}: {old} -> {val:04x}')

data[fw_off:fw_off + length] = bytes(ENCRYPT[b] for b in plain)
data[-4:] = struct.pack('<L', sum(data[:-4]) & 0xffffffff)
open(DST, 'wb').write(data)
print(f'wrote {DST} ({len(data)} bytes) sha256 {hashlib.sha256(data).hexdigest()}')
