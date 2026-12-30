// make_stress_log - writes a big synthetic detection log for timing tests. This file is complete.
//
//   make_stress_log <out.det> <records> <seed>
//
// Same arguments, same bytes, on every computer. About 625 detections per second,
// starting one minute before the 32-bit camera clock wraps; 1 record in 100 arrives late.
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "ejectplan/detlog.hpp"

namespace {

struct XorShift64 {
    std::uint64_t state;
    std::uint64_t next() {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return state * 2685821657736338717ULL;
    }
    std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>((next() >> 33) % n); }
};

}  // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "usage: make_stress_log <out.det> <records> <seed>\n";
        return 2;
    }
    const std::uint32_t n = static_cast<std::uint32_t>(std::stoul(argv[2]));
    XorShift64 rng{std::stoull(argv[3]) * 0x9E3779B97F4A7C15ULL + 1};

    ejectplan::DetHeader header;
    header.record_count = n;
    header.px_per_mm_x100 = 800;
    header.sensor_width_px = 2048;
    header.machine_id = "STRESS-01";

    std::vector<ejectplan::Detection> records;
    records.reserve(n);
    std::uint64_t t = (1ULL << 32) - 60'000'000ULL;
    for (std::uint32_t i = 0; i < n; ++i) {
        t += 200 + rng.below(2800);
        const std::uint32_t width = 12 + rng.below(10);
        const std::uint32_t x0 = rng.below(2048 - width);
        const std::uint64_t late = rng.below(100) == 0 ? 300 + rng.below(2500) : 0;
        ejectplan::Detection d;
        d.t_cam = static_cast<std::uint32_t>((t - late) & 0xFFFFFFFFULL);
        d.x_min = static_cast<std::uint16_t>(x0);
        d.x_max = static_cast<std::uint16_t>(x0 + width);
        d.defect = static_cast<std::uint8_t>(1 + rng.below(4));
        d.confidence = static_cast<std::uint8_t>(40 + rng.below(61));
        records.push_back(d);
    }
    const std::vector<unsigned char> bytes = ejectplan::encode_det(header, records);
    std::ofstream out(argv[1], std::ios::binary);
    out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (!out) {
        std::cerr << "make_stress_log: cannot write " << argv[1] << "\n";
        return 1;
    }
    std::cout << "wrote " << n << " records (" << bytes.size() << " bytes) to " << argv[1] << "\n";
    return 0;
}
