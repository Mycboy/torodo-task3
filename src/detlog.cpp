// detlog.cpp - reading and writing .det files.
#include "ejectplan/detlog.hpp"

#include <cstring>
#include <fstream>
#include <stdexcept>

namespace ejectplan {

namespace {

constexpr std::size_t kHeaderSize = 32;
constexpr std::size_t kRecordSize = 10;

std::uint16_t get16(const unsigned char* p) {
    return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8);
}

std::uint32_t get32(const unsigned char* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

void put16(std::vector<unsigned char>& out, std::uint16_t v) {
    out.push_back(static_cast<unsigned char>(v & 0xFF));
    out.push_back(static_cast<unsigned char>(v >> 8));
}

void put32(std::vector<unsigned char>& out, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<unsigned char>((v >> (8 * i)) & 0xFF));
}

}  // namespace

DetLog parse_det(const std::vector<unsigned char>& bytes) {
    if (bytes.size() < kHeaderSize) throw std::runtime_error("file is shorter than a header");
    const unsigned char* hdr = bytes.data();
    if (std::memcmp(hdr, "TDET", 4) != 0) throw std::runtime_error("not a .det file");

    const std::uint16_t version = get16(hdr + 4);
    if (version != 2) throw std::runtime_error("unsupported .det version");

    const std::uint16_t record_size = get16(hdr + 6);
    if (record_size != kRecordSize) throw std::runtime_error("unsupported .det record size");

    DetLog log;
    log.header.version = version;
    log.header.record_size = record_size;
    log.header.record_count = get32(hdr + 8);
    log.header.px_per_mm_x100 = get16(hdr + 12);
    log.header.sensor_width_px = get16(hdr + 14);

    std::size_t id_len = 0;
    while (id_len < 12 && hdr[16 + id_len] != 0) ++id_len;
    log.header.machine_id.assign(reinterpret_cast<const char*>(hdr + 16), id_len);

    const std::size_t payload_bytes = bytes.size() - kHeaderSize;
    const std::size_t complete_records = payload_bytes / kRecordSize;
    log.partial = (payload_bytes % kRecordSize) != 0;

    log.records.reserve(complete_records);
    for (std::size_t i = 0; i < complete_records; ++i) {
        const unsigned char* p = hdr + kHeaderSize + i * kRecordSize;
        log.records.push_back(Detection{get32(p), get16(p + 4), get16(p + 6), p[8], p[9]});
    }
    return log;
}

DetLog read_det(const std::string& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) throw std::runtime_error("cannot open " + path);
    const std::streamoff size = file.tellg();
    if (size < 0) throw std::runtime_error("cannot size " + path);
    std::vector<unsigned char> bytes(static_cast<std::size_t>(size));
    file.seekg(0, std::ios::beg);
    if (size > 0 && !file.read(reinterpret_cast<char*>(bytes.data()), size)) {
        throw std::runtime_error("cannot read " + path);
    }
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
