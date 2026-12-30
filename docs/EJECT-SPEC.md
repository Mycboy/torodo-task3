# Ejector planning rules, version 1.2

Tandula Machine Works (fictional) · TS-64 optical sorter · approved by the controls lead on 21 November 2026

## How the sorter works

Rice falls in a thin curtain down a chute, 256 mm wide. A line-scan camera looks at the curtain. Below the camera is a bar of **64 air valves**, one every 4 mm. When the vision board sees a bad grain, the valve under that grain must blow a short puff of air **at the moment the grain passes the valve**, about 18 to 19 milliseconds later. Blow too early or too late and the bad grain stays in the rice while good grains are thrown out.

`ejectplan` turns detection records into a list of valve ON and OFF commands. It must give exactly the same commands for the same input on every computer, because we test new firmware by replaying recorded runs and comparing the command files byte for byte.

When the code and this document disagree, this document wins.

## Settings

Each sorter line has a `.cfg` file. The flight-time table it names gives, for each valve, how long a grain takes to fall from the camera line to that valve (air and chute shape make it differ a little across the width).

| Setting | Meaning |
| --- | --- |
| `valves` | number of valves, numbered 0 (left) to `valves − 1` |
| `valve_pitch_mm` | width covered by one valve |
| `margin_mm` | extra width blown on each side of a grain |
| `lead_us` | the valve needs this long to open fully, so it is told to open this much earlier |
| `pulse_us` | how long one puff lasts |
| `min_off_us` | a valve needs at least this much rest between two puffs |
| `max_on_us` | a valve must never stay open longer than this (the coil overheats) |
| `max_open` | the compressor can feed at most this many open valves at once |
| `min_conf_<defect>` | the lowest confidence acted on, per defect type |
| `flight_times` | CSV file `valve,flight_us`, path relative to the `.cfg` file |

## E1. Read the log

Read the header (see `DET-FORMAT.md`). Stop with an error if the magic is not `TDET`, the version is not 2, the record size is not 10, or the file is shorter than 32 bytes.

Then read **as many complete 10-byte records as the file contains**. The header's `record_count` is only what the board meant to write: if it differs from the number of complete records, trust the bytes. If 1 to 9 bytes are left over at the end, ignore them and set `partial = 1`, otherwise `partial = 0`. `records` is the number of complete records.

Decode the bytes as little-endian values yourself. Do not copy them into a C++ struct: the compiler may add padding bytes to a struct.

## E2. Drop damaged records

A record is **valid** only if all of these are true: `defect` is 1, 2, 3 or 4; `confidence <= 100`; `x_min <= x_max`; `x_max < sensor_width_px`. Count every other record in `bad` and ignore it completely from here on, including its clock value.

## E3. Unwrap the camera clock

Give every valid record a 64-bit time `t` in microseconds, in file order:

- the first valid record: `t = t_cam`;
- every later valid record: `t = (t of the previous valid record) + d`, where `d` is `t_cam − (previous t_cam)` computed in 32-bit unsigned arithmetic and then read as a **signed** 32-bit number.

This keeps time running forward across the wrap, and a record that arrived a little late simply gets a slightly smaller `t`. It works because two neighbouring records are never more than 35 minutes apart.

## E4. Drop low-confidence records

A valid record whose `confidence` is below `min_conf_<defect>` for its defect is counted in `low_conf` and ignored from here on. (It still took part in E3.)

## E5. Choose the valves

With `ppm = px_per_mm_x100 / 100.0`, `pitch_px = valve_pitch_mm × ppm` and `margin_px = margin_mm × ppm`, all as `double`:

- `first = floor((x_min − margin_px) / pitch_px)`
- `last = floor((x_max + margin_px) / pitch_px)`
- then `first = max(first, 0)` and `last = min(last, valves − 1)`.

If `first > last`, no valve can reach the grain (the camera sees a little wider than the valve bar): count it in `outside` and ignore it. Otherwise the record is **used** (`used`) and asks for one opening on every valve from `first` to `last`.

## E6. One request per valve

For each valve `v` of a used record, the request is:

- `open = t + flight_us[v] − lead_us`
- `close = open + pulse_us`

`requests` counts all of them.

## E7. Merge requests on the same valve

Look at each valve on its own. Sort its requests by `open` (if two are equal, by the position of the record in the file). Walk through them, keeping the current pulse:

- if the next request has `open < current.close + min_off_us`, merge it: `current.close = max(current.close, request.close)` and add 1 to `merged`;
- otherwise the current pulse is finished and the request starts a new one.

A gap of exactly `min_off_us` is allowed, so it does not merge. `pulses` is the number of pulses after merging, over all valves.

## E8. Cap long pulses

After merging, every pulse with `close − open > max_on_us` gets `close = open + max_on_us`. Count these in `capped`. (Merging uses the uncapped ends; capping happens afterwards.)

## E9. Respect the air limit

Sort all pulses of all valves by `open`, and by valve number when `open` is equal. Go through them in that order, remembering which kept pulses are still open:

- a kept pulse stops being open at its `close` time; a pulse that closes exactly when the next one opens is no longer open;
- if `max_open` kept pulses are still open when a pulse wants to open, drop it and count it in `shed`; otherwise keep it.

`kept` is the number of pulses that survive.

## E10. Output

**Commands file** `<run>_commands.csv`: the header line `t_us,valve,action`, then two lines per kept pulse, `open,valve,ON` and `close,valve,OFF`, sorted by time; at the same time `OFF` lines come before `ON` lines; then by valve number. Line endings are `\n` only (open the file in binary mode on Windows).

**Summary line**, single spaces, no trailing space:

```
machine=<id> records=<n> partial=<0|1> bad=<n> low_conf=<n> outside=<n> used=<n> requests=<n> merged=<n> pulses=<n> capped=<n> shed=<n> kept=<n> first_on_us=<t> last_off_us=<t>
```

`first_on_us` is the earliest `open` and `last_off_us` the latest `close` of the kept pulses, or `-` and `-` if nothing was kept.

## Speed

On the factory PC the planner replays a full shift of about 2,000,000 detections. That must take **under 10 seconds** in a Release build, including reading and writing the files. Ten minutes is not acceptable.
