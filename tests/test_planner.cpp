// Tests for rules E2 to E10 (planning). Do not change this file.
#include <algorithm>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include "ejectplan/planner.hpp"
#include "tinytest.hpp"

using namespace ejectplan;

namespace {

DetHeader header(std::uint16_t ppm100) {
    DetHeader h;
    h.px_per_mm_x100 = ppm100;
    h.sensor_width_px = 2048;
    h.machine_id = "TEST";
    return h;
}

MachineConfig config() {
    MachineConfig c;  // defaults: 64 valves, 4 mm pitch, 1 mm margin, pulse 2500, min_off 1500, max_on 10000
    c.flight_us.assign(64, 18000);
    return c;
}

Request req(std::int64_t open, int valve, std::uint32_t seq) { return Request{open, open + 2500, valve, seq}; }

}  // namespace

TEST(validity_rules) {
    const DetHeader h = header(800);
    CHECK(is_valid(Detection{1, 10, 20, 1, 100}, h));
    CHECK(!is_valid(Detection{1, 10, 20, 0, 50}, h));
    CHECK(!is_valid(Detection{1, 10, 20, 5, 50}, h));
    CHECK(!is_valid(Detection{1, 10, 20, 2, 101}, h));
    CHECK(!is_valid(Detection{1, 21, 20, 2, 50}, h));
    CHECK(!is_valid(Detection{1, 10, 2048, 2, 50}, h));
    CHECK(is_valid(Detection{1, 2047, 2047, 2, 50}, h));
}

TEST(unwrap_keeps_a_normal_clock) {
    const auto t = unwrap_times({1000, 2000, 2500});
    CHECK_EQ(t.size(), static_cast<std::size_t>(3));
    if (t.size() == 3) {
        CHECK_EQ(t[0], 1000);
        CHECK_EQ(t[2], 2500);
    }
}

TEST(unwrap_carries_on_past_the_wrap) {
    const auto t = unwrap_times({4294967000u, 100, 500});
    CHECK_EQ(t[1], 4294967396LL);
    CHECK_EQ(t[2], 4294967796LL);
}

TEST(unwrap_handles_a_late_record_on_either_side_of_the_wrap) {
    const auto t = unwrap_times({4294967000u, 200, 4294967100u, 900});
    CHECK_EQ(t[1], 4294967496LL);
    CHECK_EQ(t[2], 4294967100LL);  // late, but still before the wrap
    CHECK_EQ(t[3], 4294968196LL);
}

TEST(unwrap_of_nothing_is_nothing) {
    CHECK(unwrap_times({}).empty());
}

TEST(valve_range_at_8_px_per_mm) {
    const MachineConfig c = config();
    const DetHeader h = header(800);  // 32 px per valve, 8 px margin
    CHECK(valve_range(40, 50, h, c) == std::make_pair(1, 1));
    CHECK(valve_range(55, 58, h, c) == std::make_pair(1, 2));   // the margin reaches valve 2
    CHECK(valve_range(0, 5, h, c) == std::make_pair(0, 0));     // nothing below valve 0
    CHECK(valve_range(2030, 2047, h, c) == std::make_pair(63, 63));
}

TEST(valve_range_at_7_50_px_per_mm) {
    const MachineConfig c = config();
    const DetHeader h = header(750);  // 30 px per valve, 7.5 px margin
    CHECK(valve_range(40, 50, h, c) == std::make_pair(1, 1));
    CHECK(valve_range(52, 60, h, c) == std::make_pair(1, 2));
    CHECK(valve_range(1900, 1915, h, c) == std::make_pair(63, 63));
    const auto beyond = valve_range(1930, 1940, h, c);  // the camera sees past the last valve
    CHECK(beyond.first > beyond.second);
}

TEST(close_requests_on_one_valve_merge) {
    Stats s;
    const auto p = merge_and_cap({req(0, 3, 0), req(1000, 3, 1), req(4900, 3, 2)}, config(), s);
    CHECK_EQ(p.size(), static_cast<std::size_t>(1));
    CHECK_EQ(s.merged, 2u);
    if (!p.empty()) CHECK_EQ(p[0].close_us, 7400);
}

TEST(a_gap_of_exactly_min_off_does_not_merge) {
    Stats s;
    const auto p = merge_and_cap({req(0, 3, 0), req(4000, 3, 1)}, config(), s);
    CHECK_EQ(p.size(), static_cast<std::size_t>(2));
    CHECK_EQ(s.merged, 0u);
}

TEST(requests_on_different_valves_never_merge) {
    Stats s;
    const auto p = merge_and_cap({req(0, 3, 0), req(100, 4, 1)}, config(), s);
    CHECK_EQ(p.size(), static_cast<std::size_t>(2));
}

TEST(merging_does_not_depend_on_input_order) {
    std::vector<Request> in;
    for (int k = 0; k < 40; ++k) in.push_back(req((k * 7919) % 40 * 1700, k % 3, static_cast<std::uint32_t>(k)));
    Stats s1, s2;
    auto a = merge_and_cap(in, config(), s1);
    std::reverse(in.begin(), in.end());
    auto b = merge_and_cap(in, config(), s2);
    auto key = [](const Pulse& p) { return std::make_tuple(p.valve, p.open_us, p.close_us); };
    std::sort(a.begin(), a.end(), [&](const Pulse& x, const Pulse& y) { return key(x) < key(y); });
    std::sort(b.begin(), b.end(), [&](const Pulse& x, const Pulse& y) { return key(x) < key(y); });
    CHECK_EQ(a.size(), b.size());
    CHECK(std::equal(a.begin(), a.end(), b.begin(), b.end(),
                     [&](const Pulse& x, const Pulse& y) { return key(x) == key(y); }));
    CHECK_EQ(s1.merged, s2.merged);
}

TEST(long_pulses_are_capped_after_merging) {
    Stats s;
    std::vector<Request> in;
    for (int k = 0; k < 7; ++k) in.push_back(req(k * 1500, 0, static_cast<std::uint32_t>(k)));
    const auto p = merge_and_cap(in, config(), s);
    CHECK_EQ(p.size(), static_cast<std::size_t>(1));
    CHECK_EQ(s.capped, 1u);
    if (!p.empty()) CHECK_EQ(p[0].close_us - p[0].open_us, 10000);
}

TEST(air_limit_sheds_pulses_that_open_while_the_limit_is_reached) {
    Stats s;
    const std::vector<Pulse> in{{0, 2500, 0}, {100, 2600, 1}, {200, 2700, 2}, {300, 2800, 3}, {2600, 5100, 4}};
    const auto kept = apply_air_limit(in, 2, s);
    CHECK_EQ(s.shed, 2u);  // valves 2 and 3 are shed; valve 4 opens when valve 1 closes
    CHECK_EQ(kept.size(), static_cast<std::size_t>(3));
}

TEST(air_limit_breaks_ties_by_valve_number) {
    Stats s;
    const auto kept = apply_air_limit({{500, 3000, 9}, {500, 3000, 4}}, 1, s);
    CHECK_EQ(kept.size(), static_cast<std::size_t>(1));
    if (!kept.empty()) CHECK_EQ(kept[0].valve, 4);
}

TEST(commands_put_off_before_on_at_the_same_time) {
    std::ostringstream out;
    write_commands(out, {{4000, 6500, 2}, {1500, 4000, 7}});
    CHECK_EQ(out.str(), std::string("t_us,valve,action\n1500,7,ON\n4000,7,OFF\n4000,2,ON\n6500,2,OFF\n"));
}

TINYTEST_MAIN
