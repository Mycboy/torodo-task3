# Golden cases

Each case is a tiny detection log with the exact commands and summary the planner must produce, using `line.cfg`.

| Case | What it shows |
| --- | --- |
| `g01_single` | One detection that needs one valve. |
| `g02_margin` | The 1 mm margin makes a grain near a valve boundary use two valves. |
| `g03_merge` | Three grains 1 ms apart on one valve become one longer pulse. |
| `g04_gap_equal_min_off` | A gap of exactly min_off_us is allowed, so no merge. |
| `g05_cap` | A long chain of grains on one valve is cut at max_on_us. |
| `g06_air_limit` | Five valves want to open together but only three may be open at once. |
| `g07_wrap` | The 32-bit camera clock wraps to zero in the middle of the log. |
| `g08_out_of_order` | The vision board sends some grains late; plan by time, not by file order. |
| `g09_bad_and_low_conf` | Invalid records are skipped and do not move the clock; low confidence records are skipped after the clock. |
| `g10_partial` | The header promises 3 records but the file ends 4 bytes into the third. |
| `g11_scale_750` | A camera with 7.50 px per mm: valves are 30 px wide and the camera sees past the last valve. |
| `g12_nothing_to_do` | Every record is filtered out, so there are no commands. |
