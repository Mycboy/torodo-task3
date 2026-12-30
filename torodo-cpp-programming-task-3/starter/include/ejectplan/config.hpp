// config.hpp - machine settings (.cfg) and the flight-time calibration table.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ejectplan {

struct MachineConfig {
    int valves = 64;
    double valve_pitch_mm = 4.0;
    double margin_mm = 1.0;
    std::int64_t lead_us = 400;
    std::int64_t pulse_us = 2500;
    std::int64_t min_off_us = 1500;
    std::int64_t max_on_us = 10000;
    int max_open = 8;
    std::array<int, 5> min_conf{0, 60, 70, 30, 75};  // index = defect code (index 0 unused)
    std::vector<std::int64_t> flight_us;              // one entry per valve
};

// Reads a .cfg file and the flight-time CSV it names (path relative to the .cfg file).
// Throws std::runtime_error on a missing file, an unknown key or a bad value.
MachineConfig load_config(const std::string& cfg_path);

}  // namespace ejectplan
