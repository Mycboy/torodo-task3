// Unit tests covering edge cases for rules E2 to E9.
#include <cstdint>
#include <vector>

#include "ejectplan/planner.hpp"
#include "tinytest.hpp"

using namespace ejectplan;

namespace {

DetHeader make_header(std::uint16_t ppm100 = 800, std::uint16_t width = 2048) {
    DetHeader h;
    h.px_per_mm_x100 = ppm100;
    h.sensor_width_px = width;
    h.machine_id = "MINE-01";
    return h;
}

MachineConfig make_cfg(int valves = 64) {
    MachineConfig c;
    c.valves = valves;
    c.valve_pitch_mm = 4.0;
    c.margin_mm = 1.0;
    c.lead_us = 400;
    c.pulse_us = 2500;
    c.min_off_us = 1500;
    c.max_on_us = 10000;
    c.max_open = 8;
    c.flight_us.assign(static_cast<std::size_t>(valves), 18000);
    return c;
}

}  // namespace

// 1. Confidence exactly equal to min_conf_<defect> is kept; one below is dropped.
// Hand calculation:
// - defect = 2 (broken) has min_conf[2] = 70.
// - Record 0: confidence = 70 -> NOT below 70 -> kept (used = 1).
//   x_min = 40, x_max = 50, ppm = 8.0, pitch_px = 32, margin_px = 8:
//   first = floor((40 - 8) / 32) = 1, last = floor((50 + 8) / 32) = 1 -> valve 1.
//   open = 1000 + 18000 - 400 = 18600, close = 18600 + 2500 = 21100.
// - Record 1: confidence = 69 -> below 70 -> dropped (low_conf = 1).
TEST(confidence_at_exact_minimum_is_kept) {
    DetLog log;
    log.header = make_header();
    log.records = {
        Detection{1000, 40, 50, 2, 70},
        Detection{2000, 40, 50, 2, 69},
    };
    const Plan plan = make_plan(log, make_cfg());
    CHECK_EQ(plan.stats.used, 1u);
    CHECK_EQ(plan.stats.low_conf, 1u);
    CHECK_EQ(plan.kept.size(), static_cast<std::size_t>(1));
    if (plan.kept.size() == 1) {
        CHECK_EQ(plan.kept[0].valve, 1);
        CHECK_EQ(plan.kept[0].open_us, 18600);
        CHECK_EQ(plan.kept[0].close_us, 21100);
    }
}

// 2. Grain margin reaching past valve 0 or past the last valve (valves - 1).
// Hand calculation (valves = 8, ppm = 8.0 -> pitch_px = 32, margin_px = 8, valves 0..7):
// - (2, 10): first = floor((2 - 8)/32) = -1 -> clamped to 0; last = floor((10 + 8)/32) = 0 -> (0, 0).
// - (250, 260): first = floor((250 - 8)/32) = 7; last = floor((260 + 8)/32) = 8 -> clamped to 7 -> (7, 7).
// - (265, 270): first = floor((265 - 8)/32) = 8; last = floor((270 + 8)/32) = 8 -> clamped to 7 -> (8, 7) (outside).
TEST(margin_clamps_to_first_and_last_valve) {
    const DetHeader h = make_header(800, 2048);
    const MachineConfig cfg = make_cfg(8);
    CHECK(valve_range(2, 10, h, cfg) == std::make_pair(0, 0));
    CHECK(valve_range(250, 260, h, cfg) == std::make_pair(7, 7));
    const auto out = valve_range(265, 270, h, cfg);
    CHECK(out.first > out.second);
}

// 3. Three requests on one valve where the middle one arrives last in the file.
// Hand calculation (valve = 2, pulse_us = 2500, min_off_us = 1500):
// - File order: [10000, 12500] (seq 0), [15000, 17500] (seq 1), [12000, 14500] (seq 2).
// - Sorted by open_us: [10000, 12500], [12000, 14500], [15000, 17500].
// - 12000 < 12500 + 1500 = 14000 -> merge -> [10000, 14500] (merged = 1).
// - 15000 < 14500 + 1500 = 16000 -> merge -> [10000, 17500] (merged = 2).
TEST(middle_request_arriving_last_still_bridges_merge) {
    Stats s;
    const auto p = merge_and_cap(
        {
            Request{10000, 12500, 2, 0},
            Request{15000, 17500, 2, 1},
            Request{12000, 14500, 2, 2},
        },
        make_cfg(), s);
    CHECK_EQ(s.merged, 2u);
    CHECK_EQ(s.capped, 0u);
    CHECK_EQ(p.size(), static_cast<std::size_t>(1));
    if (p.size() == 1) {
        CHECK_EQ(p[0].open_us, 10000);
        CHECK_EQ(p[0].close_us, 17500);
    }
}

// 4. Merged pulse of length exactly max_on_us is NOT capped.
// Hand calculation (pulse_us = 2500, min_off_us = 1500, max_on_us = 10000):
// - Requests on valve 0: [0, 2500], [3750, 6250], [7500, 10000].
// - 3750 < 2500 + 1500 = 4000 -> [0, 6250] (merged = 1).
// - 7500 < 6250 + 1500 = 7750 -> [0, 10000] (merged = 2).
// - Duration = 10000 - 0 = 10000 == max_on_us -> not > max_on_us -> capped = 0, close_us = 10000.
TEST(merged_pulse_exactly_max_on_us_is_not_capped) {
    Stats s;
    const auto p = merge_and_cap(
        {
            Request{0, 2500, 0, 0},
            Request{3750, 6250, 0, 1},
            Request{7500, 10000, 0, 2},
        },
        make_cfg(), s);
    CHECK_EQ(s.merged, 2u);
    CHECK_EQ(s.capped, 0u);
    CHECK_EQ(p.size(), static_cast<std::size_t>(1));
    if (p.size() == 1) {
        CHECK_EQ(p[0].open_us, 0);
        CHECK_EQ(p[0].close_us, 10000);
    }
}

// 5. A pulse opening at the exact microsecond another closes when max_open is reached.
// Hand calculation (max_open = 2):
// - v0 [1000, 3500]: 0 open < 2 -> kept. Open: {3500}.
// - v1 [1200, 3700]: 1 open < 2 -> kept. Open: {3500, 3700}.
// - v2 [3500, 6000]: v0 closes at 3500 <= 3500 -> Open: {3700} (1 < 2) -> kept. Open: {3700, 6000}.
// - v3 [3500, 6000]: 3700 > 3500 and 6000 > 3500 -> 2 open == max_open -> shed.
// - Result: kept = 3 (valves 0, 1, 2), shed = 1 (valve 3).
TEST(pulse_opening_at_exact_close_reuses_air_slot) {
    Stats s;
    const auto kept = apply_air_limit(
        {
            Pulse{1000, 3500, 0},
            Pulse{1200, 3700, 1},
            Pulse{3500, 6000, 2},
            Pulse{3500, 6000, 3},
        },
        2, s);
    CHECK_EQ(s.shed, 1u);
    CHECK_EQ(kept.size(), static_cast<std::size_t>(3));
    if (kept.size() == 3) {
        CHECK_EQ(kept[0].valve, 0);
        CHECK_EQ(kept[1].valve, 1);
        CHECK_EQ(kept[2].valve, 2);
    }
}

// 6. A log crossing the 32-bit clock wrap twice (~143 minutes).
// Hand calculation (2^32 = 4,294,967,296):
// - t_cam[0] = 4,000,000,000 -> t[0] = 4,000,000,000
// - t_cam[1] = 1,000,000,000 (diff = +1,294,967,296) -> t[1] = 5,294,967,296 (after 1st wrap)
// - t_cam[2] = 2,500,000,000 (diff = +1,500,000,000) -> t[2] = 6,794,967,296
// - t_cam[3] = 4,000,000,000 (diff = +1,500,000,000) -> t[3] = 8,294,967,296
// - t_cam[4] =   500,000,000 (diff =   +794,967,296) -> t[4] = 9,089,934,592 (after 2nd wrap: 2*2^32 + 500,000,000)
TEST(clock_unwrap_handles_two_wraps) {
    const auto t = unwrap_times({
        4000000000u,
        1000000000u,
        2500000000u,
        4000000000u,
        500000000u,
    });
    CHECK_EQ(t.size(), static_cast<std::size_t>(5));
    if (t.size() == 5) {
        CHECK_EQ(t[0], 4000000000LL);
        CHECK_EQ(t[1], 5294967296LL);
        CHECK_EQ(t[2], 6794967296LL);
        CHECK_EQ(t[3], 8294967296LL);
        CHECK_EQ(t[4], 9089934592LL);
    }
}

TINYTEST_MAIN
