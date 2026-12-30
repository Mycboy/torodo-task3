// Tests for rule E1 (reading .det files). Do not change this file.
#include <string>
#include <vector>

#include "ejectplan/detlog.hpp"
#include "tinytest.hpp"

using namespace ejectplan;

namespace {

DetHeader header(std::uint32_t count) {
    DetHeader h;
    h.record_count = count;
    h.px_per_mm_x100 = 750;
    h.sensor_width_px = 2048;
    h.machine_id = "TS64-0123";
    return h;
}

std::vector<Detection> three() {
    return {Detection{4294967000u, 10, 25, 1, 80}, Detection{120, 400, 418, 3, 31},
            Detection{777777, 2000, 2047, 4, 100}};
}

}  // namespace

TEST(a_record_is_ten_bytes_on_disk) {
    CHECK_EQ(encode_det(header(3), three()).size(), static_cast<std::size_t>(32 + 3 * 10));
}

TEST(header_fields_are_decoded) {
    const DetLog log = parse_det(encode_det(header(3), three()));
    CHECK_EQ(log.header.px_per_mm_x100, 750);
    CHECK_EQ(log.header.sensor_width_px, 2048);
    CHECK_EQ(log.header.record_count, 3u);
    CHECK_EQ(log.header.machine_id, std::string("TS64-0123"));
}

TEST(every_record_survives_a_round_trip) {
    const DetLog log = parse_det(encode_det(header(3), three()));
    CHECK_EQ(log.records.size(), static_cast<std::size_t>(3));
    if (log.records.size() != 3) return;
    const auto want = three();
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK_EQ(log.records[i].t_cam, want[i].t_cam);
        CHECK_EQ(log.records[i].x_min, want[i].x_min);
        CHECK_EQ(log.records[i].x_max, want[i].x_max);
        CHECK_EQ(static_cast<int>(log.records[i].defect), static_cast<int>(want[i].defect));
        CHECK_EQ(static_cast<int>(log.records[i].confidence), static_cast<int>(want[i].confidence));
    }
    CHECK(!log.partial);
}

TEST(the_bytes_win_when_the_header_count_is_too_big) {
    const DetLog log = parse_det(encode_det(header(5), three()));
    CHECK_EQ(log.records.size(), static_cast<std::size_t>(3));
    CHECK(!log.partial);
}

TEST(the_bytes_win_when_the_header_count_is_too_small) {
    const DetLog log = parse_det(encode_det(header(1), three()));
    CHECK_EQ(log.records.size(), static_cast<std::size_t>(3));
}

TEST(a_cut_off_record_is_ignored_and_reported) {
    auto bytes = encode_det(header(3), three());
    bytes.resize(bytes.size() - 6);  // the copy stopped 4 bytes into the last record
    const DetLog log = parse_det(bytes);
    CHECK_EQ(log.records.size(), static_cast<std::size_t>(2));
    CHECK(log.partial);
}

TEST(unusable_headers_throw) {
    auto bytes = encode_det(header(3), three());
    auto bad_magic = bytes;
    bad_magic[0] = 'X';
    CHECK_THROWS(parse_det(bad_magic));
    auto bad_version = bytes;
    bad_version[4] = 3;
    CHECK_THROWS(parse_det(bad_version));
    auto bad_size = bytes;
    bad_size[6] = 12;
    CHECK_THROWS(parse_det(bad_size));
    CHECK_THROWS(parse_det(std::vector<unsigned char>(bytes.begin(), bytes.begin() + 20)));
}

TEST(reads_the_kit_runs) {
    const std::string dir = EJECTPLAN_DATA_DIR;
    const DetLog a = read_det(dir + "/runs/L2_2026-11-24.det");
    CHECK_EQ(a.header.machine_id, std::string("TS64-0117"));
    CHECK_EQ(a.header.px_per_mm_x100, 800);
    CHECK_EQ(a.records.size(), static_cast<std::size_t>(24006));
    CHECK(!a.partial);
    const DetLog b = read_det(dir + "/runs/L3_2026-11-25.det");
    CHECK_EQ(b.header.px_per_mm_x100, 750);
    CHECK(b.partial);
}

TINYTEST_MAIN
