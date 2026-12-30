# Task 3: Valve Timing Planner for a Sorter

This repository contains both:
1. **Simple 12-Grain Puff Planner (`simple/`)** — the standalone C++ program, 12-grain CSV, puff output, hand verification, and explanation from `START-HERE.md`.
2. **Full `ejectplan` Planner (`src/`, `include/`, `tests/`, `output/`, `NOTES.md`)** — the complete TS-64 ejector timing planner implementing rules E1–E10 in `docs/EJECT-SPEC.md` and passing all unit, golden, replay, sanitizer, and 2,000,000-record performance tests.

---

## Quick Start (12-Grain Puff Planner)

### Compile and Run

```bash
g++ -std=c++14 -O2 -Wall -Wextra simple/simple_planner.cpp -o simple_planner
./simple_planner data/config/line2_flight.csv simple/grains_12.csv
```

On Windows (PowerShell):

```powershell
g++ -std=c++14 -O2 -Wall -Wextra simple/simple_planner.cpp -o simple_planner.exe
.\simple_planner.exe data/config/line2_flight.csv simple/grains_12.csv
```

Files:
- Program: [simple/simple_planner.cpp](simple/simple_planner.cpp)
- Input 12 bad grains: [simple/grains_12.csv](simple/grains_12.csv)
- Flight times: [data/config/line2_flight.csv](data/config/line2_flight.csv)
- Generated puff list: [simple/puffs_output.txt](simple/puffs_output.txt)

### Hand Verification (Two Puffs)

1. **Valve 5 (overlapping pair of grains):**
   - From `line2_flight.csv`, `flight_us[5] = 18,657 us`.
   - Grain 1 at `camera_time_us = 100,000`: middle = `100,000 + 18,657 = 118,657 us` -> puff `[117,657, 119,657]`.
   - Grain 2 at `camera_time_us = 101,200`: middle = `101,200 + 18,657 = 119,857 us` -> puff `[118,857, 120,857]`.
   - Because `118,857 <= 119,657`, the two puffs on valve 5 overlap and join into one puff: **`117657,120857,5,3200`**, matching line 1 of `simple/puffs_output.txt`.

2. **Valve 0 (single grain):**
   - From `line2_flight.csv`, `flight_us[0] = 18,747 us`.
   - Grain 3 at `camera_time_us = 120,000`: middle = `120,000 + 18,747 = 138,747 us`.
   - Opening 1,000 us before and closing 1,000 us after gives **`137747,139747,0,2000`**, matching line 2 of `simple/puffs_output.txt`.

### Explanation

The program reads each valve's calibrated falling time in microseconds from `line2_flight.csv` and the camera detection timestamps and valve numbers for 12 bad grains from `grains_12.csv`. For every detection, it calculates the midpoint when the grain reaches its valve by adding the camera timestamp and that valve's flight time, then builds a puff interval from 1,000 microseconds before to 1,000 microseconds after that midpoint. Next, it groups puffs by valve and merges any overlapping intervals on the same valve into a single continuous puff so the valve stays open smoothly across back-to-back grains. Finally, it sorts all resulting puffs chronologically by opening time and prints them. A late puff is bad because the bad grain is still falling at roughly a few metres per second: by the time a delayed air blast fires, the defective grain has already passed below the valve and stays in the good rice. Instead, the late puff wastes compressed air and blows clean rice grains falling behind it into the reject chute.

---

## Full `ejectplan` Build, Tests, and Replays

### Build and Test (CMake, C++20)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
```

### Replay Production Runs

```bash
./build/ejectplan data/runs/L2_2026-11-24.det data/config/line2.cfg output
./build/ejectplan data/runs/L3_2026-11-25.det data/config/line3.cfg output
```

Generated summaries and command CSVs are in [output/](output/), and bug analysis, benchmarks, and controls-lead notes are in [NOTES.md](NOTES.md).
