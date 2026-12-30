// YOUR tests. Write at least six real tests here.
//
// Cover at least these situations (work out every expected number by hand in a comment):
//   1. a record whose confidence is exactly the minimum for its defect (kept or skipped?)
//   2. a grain whose margin reaches past valve 0 or past the last valve
//   3. three requests on one valve where the middle one arrives last in the file
//   4. a merged pulse that is exactly max_on_us long (capped or not?)
//   5. a pulse that opens at the exact microsecond another pulse closes, with max_open reached
//   6. a log that crosses the clock wrap twice (about 143 minutes long)
#include "ejectplan/planner.hpp"
#include "tinytest.hpp"

using namespace ejectplan;

TEST(placeholder_replace_me) {
    CHECK(unwrap_times({}).empty());
}

TINYTEST_MAIN
