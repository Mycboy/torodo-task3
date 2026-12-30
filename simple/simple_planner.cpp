#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

struct Puff {
    std::int64_t open_us;
    std::int64_t close_us;
    int valve;
};

static std::vector<std::int64_t> read_flight_times(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open flight-time file: " + path);
    std::vector<std::int64_t> flight_us(64, -1);
    std::string line;
    std::getline(in, line);  // skip header: valve,flight_us
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const std::size_t comma = line.find(',');
        if (comma == std::string::npos) continue;
        const int valve = std::stoi(line.substr(0, comma));
        const std::int64_t us = std::stoll(line.substr(comma + 1));
        if (valve < 0 || valve >= 64) throw std::runtime_error("Valve out of range: " + std::to_string(valve));
        flight_us[static_cast<std::size_t>(valve)] = us;
    }
    for (int v = 0; v < 64; ++v) {
        if (flight_us[static_cast<std::size_t>(v)] < 0)
            throw std::runtime_error("Missing flight time for valve " + std::to_string(v));
    }
    return flight_us;
}

static std::vector<Puff> read_grains_and_compute_puffs(const std::string& grains_path,
                                                       const std::vector<std::int64_t>& flight_us) {
    std::ifstream in(grains_path);
    if (!in) throw std::runtime_error("Cannot open grains file: " + grains_path);
    std::vector<Puff> puffs;
    std::string line;
    std::getline(in, line);  // skip header: camera_time_us,valve
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const std::size_t comma = line.find(',');
        if (comma == std::string::npos) continue;
        const std::int64_t cam_us = std::stoll(line.substr(0, comma));
        const int valve = std::stoi(line.substr(comma + 1));
        if (valve < 0 || valve >= 64) throw std::runtime_error("Valve out of range: " + std::to_string(valve));
        const std::int64_t mid = cam_us + flight_us[static_cast<std::size_t>(valve)];
        puffs.push_back(Puff{mid - 1000, mid + 1000, valve});
    }
    return puffs;
}

static std::vector<Puff> join_overlapping_puffs(std::vector<Puff> puffs) {
    // Group by valve and open_us to merge overlapping puffs per valve.
    std::sort(puffs.begin(), puffs.end(), [](const Puff& a, const Puff& b) {
        return std::tie(a.valve, a.open_us, a.close_us) < std::tie(b.valve, b.open_us, b.close_us);
    });

    std::vector<Puff> joined;
    joined.reserve(puffs.size());
    for (const Puff& p : puffs) {
        if (!joined.empty() && joined.back().valve == p.valve && p.open_us <= joined.back().close_us) {
            joined.back().close_us = std::max(joined.back().close_us, p.close_us);
        } else {
            joined.push_back(p);
        }
    }

    // Sort all resulting puffs chronologically by open_us, then close_us, then valve.
    std::sort(joined.begin(), joined.end(), [](const Puff& a, const Puff& b) {
        return std::tie(a.open_us, a.close_us, a.valve) < std::tie(b.open_us, b.close_us, b.valve);
    });
    return joined;
}

int main(int argc, char** argv) {
    const std::string flight_path = (argc >= 2) ? argv[1] : "data/config/line2_flight.csv";
    const std::string grains_path = (argc >= 3) ? argv[2] : "simple/grains_12.csv";

    try {
        const auto flight_us = read_flight_times(flight_path);
        const auto raw_puffs = read_grains_and_compute_puffs(grains_path, flight_us);
        const auto puffs = join_overlapping_puffs(raw_puffs);

        std::cout << "open_us,close_us,valve,duration_us\n";
        for (const Puff& p : puffs) {
            std::cout << p.open_us << ',' << p.close_us << ',' << p.valve << ',' << (p.close_us - p.open_us) << '\n';
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "simple_planner: " << e.what() << '\n';
        return 1;
    }
}
