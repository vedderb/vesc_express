# VESC Binary Log v1

The C sources in this directory are mirrored in `vesc_tool/vesclog`.
Make codec changes here first and keep both copies identical.

The extension is `.vesclog`. The file starts with `VLOG` followed by a version byte.

A VESC log is an append-only table of sparse, fixed-point readings. A set bit in the
row bitmap means the field was updated, even when its value stayed the same.
An unset bit means an empty CSV cell. The decoder also gives the held value,
initially zero. Bit 0 of byte 0 is column 0. Each cell is a signed 64-bit
integer in units of 10^-precision, where precision is 0–18.

## Using the C library

The writer and summary scanner are `vesclog_common.c`, `vesclog_enc.c` and
`vesclog_scan.c`. The decoder is in `vesc_tool/vesclog`. See
[vesclog.h](vesclog.h). A writer calls `vesclog_assign_roles`, sizes its
buffers with `vesclog_encoder_size` and `vesclog_block_min`, writes the bytes
from `vesclog_header` and calls `vesclog_begin`. Each update sets its presence
bit when `vesclog_scale` succeeds, which rounds the exact value once, ties to
even, saturates and rejects nonfinite input. Then come `vesclog_row`,
`vesclog_sync` before flushing storage and `vesclog_end` at stop. For a
listing, `vesclog_scan` finds the first clean END or else the most recent
complete KEY in the last bytes of a file, and `vesclog_info` packs the result.

## File layout

All integers are little-endian. Variable unsigned integers use LEB128.
Signed values use zigzag (0, -1, 1, -2, 2 map to 0, 1, 2, 3, 4).
CRC16 is VESC CCITT, polynomial 0x1021 and initial value zero.

* The header starts with `VLOG`, version byte 1, a flags byte, u16 total
  header size, u16 column count (1–255), byte pattern capacity (1–254),
  reserved zero, then three u32 values for millihertz, UTC seconds at open
  (0 unknown) and milliseconds today (0xffffffff unknown).
  Flag bit 0 selects VESC Tool real-time CSV export with plain column keys
  and a trailing semicolon on every line. Other flags are reserved.
* Each column has a precision byte, flags byte (relative bit 0, timestamp
  bit 1), role byte and NUL-terminated UTF-8 key, name and unit, each at
  most 63 bytes before NUL. Skip extensions before the final u16 CRC over
  all preceding header bytes. Reject a bad header.
* Each block has sync bytes `A7 5E`, type byte, u16 payload size, u16 row
  count, payload and u16 CRC from type through payload. KEY (1) and DELTA
  (2) contain at least one row. END (3) contains none.
* KEY and END start with varuint row index and elapsed ms, a byte summary
  size and that many summary bytes (zero if omitted). END uses total rows,
  last row time and the final summary. Stop there. KEY uses the upcoming
  row index and time, a summary of **preceding** rows, one zigzag varuint
  base per column, one descriptor byte per column and the row stream.
  DELTA holds only a row stream and continues all prior state.
* Each stream is padded with zero bits to the next byte. On damage, scan
  bytewise for a complete CRC-valid KEY or END. Drop intervening DELTAs.
  Count skipped bytes and use the next index to count missing rows.
  A torn tail cannot supply an exact missing row count.

## Row coding

Fields are LSB-first. A KEY clears patterns and previous deltas. Descriptor
bit 0 selects delta-of-delta, bits 1–2 give decimal shift k10, bit 3 marks
a hot column and bits 4–7 seed k0. Set P = 10^k10, N = 1 and A = 2^k0
(or 0 for k0 = 0). Each base must be divisible by P.

A zero bit repeats the current set, invalid before the first explicit set.
A one bit introduces an 8-bit ID. ID 255 is an explicit ncols-bit bitmap,
appended to the table if space remains. IDs 0–253 select an existing entry.
ID 254 introduces an 8-bit column and 2-bit reduced shift. Multiply A
(saturating) and previous delta (wrapping) by old P / new P, then read
another header bit.

Process present columns in order. Hot columns code zigzag(x) directly.
Cold columns write one zero bit for x = 0, otherwise one bit set followed
by Rice coding of zigzag(x) minus one. Add the previous delta to x if
predicting delta-of-delta. Save that delta and add delta × P to the base.
Arithmetic wraps at 64 bits.

Rice k is the smallest k with N × 2^k >= A, capped at 48. For z >> k below
12, write that many ones, a zero, then k low bits. Otherwise write 12 ones,
six bits giving bit_length(z) minus one, then that many low bits. After a
Rice token, add |x| to A with unsigned saturation and increment N. At 32
halve both, rounding down. Cold zeroes skip this update.

KEY spacing and descriptor choices are up to the encoder. This one starts
KEYs at rows 0 and 32, then after 256 rows or 30 seconds.

## Roles and summaries

The ordered aliases in [vesclog_common.c](vesclog_common.c) match keys first,
then names, ignoring ASCII case. Each role is assigned once. Role 0 is
unassigned. IDs 1–9 are absolute distance, distance, Wh used, Wh charged,
Ah used, Ah charged, speed, latitude and longitude.

The 40-byte summary contains version 1, reserved zero, u16 valid mask,
u32 row count, u32 last minus first elapsed ms, then seven IEEE binary32
values. Bits 0–6 correspond to distance in metres, Wh, Wh charged, Ah,
Ah charged, peak absolute m/s and GNSS metres. Accept longer records and
read the known prefix. Counters use last minus first present sample.
Absolute distance takes precedence and uses the magnitude of the change.
Distance accepts km and mi, speed accepts km/h, kmh, kph and mph. Other
units assume SI. A fix requires both coordinates in one row. Use the local
tangent plane with mean latitude and Earth radius 6371000 m. Ignore steps
of 100 m or more, using the new fix as the next baseline.

The 46-byte file-list record holds version 1, a flags byte (bit 0 set after a
clean END), u32 UTC seconds at open and the summary of the checkpoint found,
or 40 zero bytes. Accept longer records and read the known prefix.
