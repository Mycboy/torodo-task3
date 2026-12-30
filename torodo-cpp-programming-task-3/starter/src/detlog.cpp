// detlog.cpp - reading and writing .det files.
#include "ejectplan/detlog.hpp"

#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace ejectplan {

namespace {

// These structs mirror the file layout so we can copy bytes straight in.
struct RawHeader {
    char magic[4];
    std::uint16_t version;
    std::uint16_t record_size;
    std::uint32_t record_count;
    std::uint16_t px_per_mm_x100;
    std::uint16_t sensor_width_px;
    char machine_id[12];
    std::uint32_t reserved;
};

struct RawRecord {
    std::uint32_t t_cam;
    std::uint16_t x_min;
    std::uint16_t x_max;
    std::uint8_t defect;
    std::uint8_t confidence;
};

void put16(std::vector<unsigned char>& out, std::uint16_t v) {
    out.push_back(static_cast<unsigned char>(v & 0xFF));
    out.push_back(static_cast<unsigned char>(v >> 8));
}

void put32(std::vector<unsigned char>& out, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<unsigned char>((v >> (8 * i)) & 0xFF));
}

}  // namespace

DetLog parse_det(const std::vector<unsigned char>& bytes) {
    if (bytes.size() < sizeof(RawHeader)) throw std::runtime_error("file is shorter than a header");
    RawHeader h;
    std::memcpy(&h, bytes.data(), sizeof h);
    if (std::memcmp(h.magic, "TDET", 4) != 0) throw std::runtime_error("not a .det file");
    if (h.version != 2) throw std::runtime_error("unsupported .det version");

    DetLog log;
    log.header.version = h.version;
    log.header.record_size = h.record_size;
    log.header.record_count = h.record_count;
    log.header.px_per_mm_x100 = h.px_per_mm_x100;
    log.header.sensor_width_px = h.sensor_width_px;
    log.header.machine_id = std::string(h.machine_id, strnlen(h.machine_id, sizeof h.machine_id));

    log.records.reserve(h.record_count);
    for (std::uint32_t i = 0; i < h.record_count; ++i) {
        RawRecord r{};
        const std::size_t offset = sizeof(RawHeader) + static_cast<std::size_t>(i) * sizeof(RawRecord);
        if (offset + sizeof(RawRecord) <= bytes.size()) std::memcpy(&r, bytes.data() + offset, sizeof r);
        log.records.push_back(Detection{r.t_cam, r.x_min, r.x_max, r.defect, r.confidence});
    }
    return log;
}

DetLog read_det(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("cannot open " + path);
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    return parse_det(bytes);
}

std::vector<unsigned char> encode_det(const DetHeader& header, const std::vector<Detection>& records) {
    std::vector<unsigned char> out;
    out.reserve(32 + records.size() * 10);
    out.insert(out.end(), {'T', 'D', 'E', 'T'});
    put16(out, header.version);
    put16(out, header.record_size);
    put32(out, header.record_count);
    put16(out, header.px_per_mm_x100);
    put16(out, header.sensor_width_px);
    for (std::size_t i = 0; i < 12; ++i)
        out.push_back(i < header.machine_id.size() ? static_cast<unsigned char>(header.machine_id[i]) : 0);
    put32(out, 0);
    for (const Detection& d : records) {
        put32(out, d.t_cam);
        put16(out, d.x_min);
        put16(out, d.x_max);
        out.push_back(d.defect);
        out.push_back(d.confidence);
    }
    return out;
}

}  // namespace ejectplan
