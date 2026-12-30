// The twelve golden cases in data/golden. Do not change this file.
#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>

#include "ejectplan/config.hpp"
#include "ejectplan/detlog.hpp"
#include "ejectplan/planner.hpp"
#include "tinytest.hpp"

using namespace ejectplan;

namespace {

std::string slurp(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream os;
    os << in.rdbuf();
    std::string s = os.str();
    s.erase(std::remove(s.begin(), s.end(), '\r'), s.end());
    return s;
}

void check_case(const std::string& name) {
    const std::string dir = std::string(EJECTPLAN_DATA_DIR) + "/golden/";
    const Plan plan = make_plan(read_det(dir + name + ".det"), load_config(dir + "line.cfg"));
    std::ostringstream commands;
    write_commands(commands, plan.kept);
    CHECK_EQ(summary_line(plan) + "\n", slurp(dir + name + ".summary.txt"));
    CHECK_EQ(commands.str(), slurp(dir + name + ".commands.csv"));
}

}  // namespace

TEST(g01_single) { check_case("g01_single"); }
TEST(g02_margin) { check_case("g02_margin"); }
TEST(g03_merge) { check_case("g03_merge"); }
TEST(g04_gap_equal_min_off) { check_case("g04_gap_equal_min_off"); }
TEST(g05_cap) { check_case("g05_cap"); }
TEST(g06_air_limit) { check_case("g06_air_limit"); }
TEST(g07_wrap) { check_case("g07_wrap"); }
TEST(g08_out_of_order) { check_case("g08_out_of_order"); }
TEST(g09_bad_and_low_conf) { check_case("g09_bad_and_low_conf"); }
TEST(g10_partial) { check_case("g10_partial"); }
TEST(g11_scale_750) { check_case("g11_scale_750"); }
TEST(g12_nothing_to_do) { check_case("g12_nothing_to_do"); }

TINYTEST_MAIN
