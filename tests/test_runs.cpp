// End-to-end check on the Line 2 run. Do not change this file.
#include <fstream>
#include <string>

#include "ejectplan/config.hpp"
#include "ejectplan/detlog.hpp"
#include "ejectplan/planner.hpp"
#include "tinytest.hpp"

using namespace ejectplan;

TEST(line2_run_matches_the_expected_summary) {
    const std::string dir = EJECTPLAN_DATA_DIR;
    const Plan plan = make_plan(read_det(dir + "/runs/L2_2026-11-24.det"), load_config(dir + "/config/line2.cfg"));
    std::ifstream f(dir + "/expected/L2_2026-11-24_summary.txt");
    std::string expected;
    std::getline(f, expected);
    if (!expected.empty() && expected.back() == '\r') expected.pop_back();
    CHECK_EQ(summary_line(plan), expected);
}

TINYTEST_MAIN
