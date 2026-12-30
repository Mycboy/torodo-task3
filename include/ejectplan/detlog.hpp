// detlog.hpp - the detection log written by the vision board (.det files).
// The byte layout is described in docs/DET-FORMAT.md.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ejectplan {

struct DetHeader {
    std::uint16_t version = 2;
    std::uint16_t record_size = 10;
    std::uint32_t record_count = 0;     // what the header says; see rule E1
    std::uint16_t px_per_mm_x100 = 800; // 800 means 8.00 camera pixels per millimetre
    std::uint16_t sensor_width_px = 2048;
    std::string machine_id;             // up to 12 ASCII characters
};

struct Detection {
    std::uint32_t t_cam = 0;      // camera clock in microseconds; wraps to 0 after 4294967295
    std::uint16_t x_min = 0;      // leftmost camera pixel of the grain
    std::uint16_t x_max = 0;      // rightmost camera pixel of the grain (inclusive)
    std::uint8_t defect = 0;      // 1 discoloured, 2 broken, 3 foreign, 4 chalky
    std::uint8_t confidence = 0;  // 0 to 100
};

struct DetLog {
    DetHeader header;
    std::vector<Detection> records;  // every complete record, in file order
    bool partial = false;            // true if the file ends in the middle of a record
};

// Decodes a whole .det file held in memory. Throws std::runtime_error if the header is unusable.
DetLog parse_det(const std::vector<unsigned char>& bytes);

// Reads the file and calls parse_det.
DetLog read_det(const std::string& path);

// Encodes a log (used by the tests and by tools/make_stress_log). Writes header.record_count as given.
std::vector<unsigned char> encode_det(const DetHeader& header, const std::vector<Detection>& records);

}  // namespace ejectplan
