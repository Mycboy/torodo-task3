# Detection log format (.det), version 2

Tandula Machine Works (fictional) · TS-64 optical sorter · vision board firmware 4.x

The vision board looks at every grain falling past the line-scan camera. When it decides a grain must be removed, it writes one **detection record**. At the end of a run the operator copies the log to a USB stick. The ejector planner (`ejectplan`) can also replay these logs, which is how we test it.

All numbers are **little-endian** (lowest byte first). There is no padding anywhere in the file.

## Header: 32 bytes

| Offset | Size | Type | Field | Notes |
| --- | --- | --- | --- | --- |
| 0 | 4 | ASCII | magic | always `TDET` |
| 4 | 2 | uint16 | version | always `2` for this format |
| 6 | 2 | uint16 | record_size | always `10` for version 2 |
| 8 | 4 | uint32 | record_count | the number of records the board meant to write (see rule E1 in `EJECT-SPEC.md`) |
| 12 | 2 | uint16 | px_per_mm_x100 | camera pixels per millimetre × 100, so `800` means 8.00 px/mm |
| 14 | 2 | uint16 | sensor_width_px | width of the camera line in pixels, usually 2048 |
| 16 | 12 | ASCII | machine_id | padded with zero bytes, for example `TS64-0117` |
| 28 | 4 | uint32 | reserved | always 0 |

## Record: 10 bytes, repeated

| Offset | Size | Type | Field | Notes |
| --- | --- | --- | --- | --- |
| 0 | 4 | uint32 | t_cam | camera clock in microseconds when the grain crossed the camera line |
| 4 | 2 | uint16 | x_min | leftmost camera pixel of the grain |
| 6 | 2 | uint16 | x_max | rightmost camera pixel of the grain (inclusive) |
| 8 | 1 | uint8 | defect | 1 discoloured, 2 broken, 3 foreign, 4 chalky |
| 9 | 1 | uint8 | confidence | 0 to 100, how sure the vision board is |

## Things that happen in real logs

- **The camera clock is 32 bits.** It counts microseconds and goes back to 0 after 4,294,967,295 µs, which is about 71.6 minutes after the camera was powered on. A run can cross that moment.
- **Records are not always in time order.** The vision board uses several processor cores. Most records are written within 0.2 ms of the grain, but about 2 in 100 are written up to 3 ms late, after records of grains that came later.
- **Damaged records.** Electrical noise on the USB cable occasionally damages a record: an impossible defect code, a confidence above 100, `x_min` greater than `x_max`, or an `x_max` outside the sensor. A damaged record's clock value cannot be trusted either.
- **Cut-off files.** If the stick is pulled out too early, the file can end in the middle of a record. The header still says how many records the board meant to write.

## Example

The first record of a log at 8.00 px/mm, a grain at `t_cam = 1,000,000`, pixels 40 to 50, discoloured, confidence 90:

```
40 42 0F 00   t_cam = 0x000F4240 = 1,000,000
28 00         x_min = 40
32 00         x_max = 50
01            defect = 1 (discoloured)
5A            confidence = 90
```
