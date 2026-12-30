// planner.hpp - turning detections into valve ON/OFF commands (docs/EJECT-SPEC.md).
#pragma once

#include <cstdint>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "ejectplan/config.hpp"
#include "ejectplan/detlog.hpp"

namespace ejectplan {

// One valve opening asked for by one detection (rule E6).
struct Request {
    std::int64_t open_us = 0;
    std::int64_t close_us = 0;
    int valve = 0;
    std::uint32_t seq = 0;  // index of the detection in the file
};

// One valve opening after merging (rules E7 and E8).
struct Pulse {
    std::int64_t open_us = 0;
    std::int64_t close_us = 0;
    int valve = 0;
};

struct Stats {
    std::uint64_t records = 0, partial = 0, bad = 0, low_conf = 0, outside = 0, used = 0;
    std::uint64_t requests = 0, merged = 0, pulses = 0, capped = 0, shed = 0, kept = 0;
};

struct Plan {
    std::string machine_id;
    std::vector<Pulse> kept;  // pulses that survive the air limit, in any order
    Stats stats;
};

// E2: is this record usable at all?
bool is_valid(const Detection& d, const DetHeader& header);

// E3: turns the 32-bit camera clock of the valid records (in file order) into 64-bit microseconds.
std::vector<std::int64_t> unwrap_times(const std::vector<std::uint32_t>& t_cam);

// E5: the first and last valve for a grain. If first > last, no valve can reach the grain.
std::pair<int, int> valve_range(std::uint16_t x_min, std::uint16_t x_max, const DetHeader& header,
                                const MachineConfig& cfg);

// E7 and E8: merges requests per valve, then caps long pulses. Updates stats.merged and stats.capped.
std::vector<Pulse> merge_and_cap(std::vector<Request> requests, const MachineConfig& cfg, Stats& stats);

// E9: drops pulses that would open while max_open pulses are already open. Updates stats.shed.
std::vector<Pulse> apply_air_limit(std::vector<Pulse> pulses, int max_open, Stats& stats);

// E1 to E9 together.
Plan make_plan(const DetLog& log, const MachineConfig& cfg);

// E10: the command file and the summary line (without a trailing newline).
void write_commands(std::ostream& out, const std::vector<Pulse>& kept);
std::string summary_line(const Plan& plan);

}  // namespace ejectplan
