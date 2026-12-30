// config.cpp - reading machine settings. This file is complete.
#include "ejectplan/config.hpp"

#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace ejectplan {

namespace {

std::string trim(const std::string& s) {
    const auto a = s.find_first_not_of(" \t\r");
    if (a == std::string::npos) return "";
    const auto b = s.find_last_not_of(" \t\r");
    return s.substr(a, b - a + 1);
}

std::int64_t to_int(const std::string& key, const std::string& value) {
    std::size_t used = 0;
    const long long v = std::stoll(value, &used);
    if (used != value.size()) throw std::runtime_error("bad number for " + key + ": " + value);
    return v;
}

double to_double(const std::string& key, const std::string& value) {
    std::size_t used = 0;
    const double v = std::stod(value, &used);
    if (used != value.size()) throw std::runtime_error("bad number for " + key + ": " + value);
    return v;
}

}  // namespace

MachineConfig load_config(const std::string& cfg_path) {
    std::ifstream file(cfg_path);
    if (!file) throw std::runtime_error("cannot open " + cfg_path);
    std::map<std::string, std::string> kv;
    std::string line;
    while (std::getline(file, line)) {
        const auto hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        line = trim(line);
        if (line.empty()) continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) throw std::runtime_error("expected key = value: " + line);
        kv[trim(line.substr(0, eq))] = trim(line.substr(eq + 1));
    }

    MachineConfig cfg;
    std::string flight_file;
    for (const auto& [key, value] : kv) {
        if (key == "valves") cfg.valves = static_cast<int>(to_int(key, value));
        else if (key == "valve_pitch_mm") cfg.valve_pitch_mm = to_double(key, value);
        else if (key == "margin_mm") cfg.margin_mm = to_double(key, value);
        else if (key == "lead_us") cfg.lead_us = to_int(key, value);
        else if (key == "pulse_us") cfg.pulse_us = to_int(key, value);
        else if (key == "min_off_us") cfg.min_off_us = to_int(key, value);
        else if (key == "max_on_us") cfg.max_on_us = to_int(key, value);
        else if (key == "max_open") cfg.max_open = static_cast<int>(to_int(key, value));
        else if (key == "min_conf_discoloured") cfg.min_conf[1] = static_cast<int>(to_int(key, value));
        else if (key == "min_conf_broken") cfg.min_conf[2] = static_cast<int>(to_int(key, value));
        else if (key == "min_conf_foreign") cfg.min_conf[3] = static_cast<int>(to_int(key, value));
        else if (key == "min_conf_chalky") cfg.min_conf[4] = static_cast<int>(to_int(key, value));
        else if (key == "flight_times") flight_file = value;
        else throw std::runtime_error("unknown setting: " + key);
    }
    if (flight_file.empty()) throw std::runtime_error("no flight_times file named in " + cfg_path);

    const auto flight_path = std::filesystem::path(cfg_path).parent_path() / flight_file;
    std::ifstream flight(flight_path);
    if (!flight) throw std::runtime_error("cannot open " + flight_path.string());
    cfg.flight_us.assign(static_cast<std::size_t>(cfg.valves), -1);
    std::getline(flight, line);  // header: valve,flight_us
    while (std::getline(flight, line)) {
        line = trim(line);
        if (line.empty()) continue;
        const auto comma = line.find(',');
        const int valve = static_cast<int>(to_int("valve", trim(line.substr(0, comma))));
        if (valve < 0 || valve >= cfg.valves) throw std::runtime_error("flight time for unknown valve: " + line);
        cfg.flight_us[static_cast<std::size_t>(valve)] = to_int("flight_us", trim(line.substr(comma + 1)));
    }
    for (std::size_t v = 0; v < cfg.flight_us.size(); ++v)
        if (cfg.flight_us[v] < 0) throw std::runtime_error("no flight time for valve " + std::to_string(v));
    return cfg;
}

}  // namespace ejectplan
