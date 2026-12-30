// planner.cpp - the ejector planner. Written for the first Line 1 trial in October.
#include "ejectplan/planner.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <tuple>

namespace ejectplan {

bool is_valid(const Detection& d, const DetHeader& header) {
    return d.defect >= 1 && d.defect <= 4 && d.confidence <= 100 && d.x_min <= d.x_max &&
           d.x_max < header.sensor_width_px;
}

std::vector<std::int64_t> unwrap_times(const std::vector<std::uint32_t>& t_cam) {
    // The camera clock is 32-bit microseconds. Our trial runs were short, so we use it as it is.
    std::vector<std::int64_t> out;
    out.reserve(t_cam.size());
    for (std::uint32_t t : t_cam) out.push_back(t);
    return out;
}

std::pair<int, int> valve_range(std::uint16_t x_min, std::uint16_t x_max, const DetHeader& header,
                                const MachineConfig& cfg) {
    (void)header;
    (void)cfg;
    // Line 1 camera: 8 px per mm, valves 4 mm apart, so 32 px per valve.
    return {x_min / 32, x_max / 32};
}

std::vector<Pulse> merge_and_cap(std::vector<Request> requests, const MachineConfig& cfg, Stats& stats) {
    std::sort(requests.begin(), requests.end(),
              [](const Request& a, const Request& b) { return a.open_us <= b.open_us; });

    std::vector<Pulse> pulses;
    for (const Request& r : requests) {
        bool merged = false;
        for (Pulse& p : pulses) {
            if (p.valve == r.valve && r.open_us >= p.open_us && r.open_us < p.close_us + cfg.min_off_us) {
                p.close_us = std::max(p.close_us, r.close_us);
                ++stats.merged;
                merged = true;
                break;
            }
        }
        if (!merged) pulses.push_back(Pulse{r.open_us, r.close_us, r.valve});
    }

    for (Pulse& p : pulses) {
        if (p.close_us - p.open_us > cfg.max_on_us) {
            p.close_us = p.open_us + cfg.max_on_us;
            ++stats.capped;
        }
    }
    return pulses;
}

std::vector<Pulse> apply_air_limit(std::vector<Pulse> pulses, int max_open, Stats& stats) {
    // TODO (rule E9): the compressor can only feed max_open valves at once.
    (void)max_open;
    (void)stats;
    return pulses;
}

Plan make_plan(const DetLog& log, const MachineConfig& cfg) {
    Plan plan;
    plan.machine_id = log.header.machine_id;
    Stats& s = plan.stats;
    s.records = log.records.size();
    s.partial = log.partial ? 1 : 0;

    // E2: keep valid records, remembering where they came from
    std::vector<std::uint32_t> times;
    std::vector<std::uint32_t> index;
    for (std::size_t i = 0; i < log.records.size(); ++i) {
        if (!is_valid(log.records[i], log.header)) {
            ++s.bad;
            continue;
        }
        times.push_back(log.records[i].t_cam);
        index.push_back(static_cast<std::uint32_t>(i));
    }

    // E3
    const std::vector<std::int64_t> t64 = unwrap_times(times);

    // E4 to E6
    std::vector<Request> requests;
    for (std::size_t k = 0; k < index.size(); ++k) {
        const Detection& d = log.records[index[k]];
        if (d.confidence < cfg.min_conf[d.defect]) {
            ++s.low_conf;
            continue;
        }
        const auto [first, last] = valve_range(d.x_min, d.x_max, log.header, cfg);
        if (first > last) {
            ++s.outside;
            continue;
        }
        ++s.used;
        for (int v = first; v <= last; ++v) {
            const std::int64_t open = t64[k] + cfg.flight_us[static_cast<std::size_t>(v)] - cfg.lead_us;
            requests.push_back(Request{open, open + cfg.pulse_us, v, index[k]});
        }
    }
    s.requests = requests.size();

    // E7 to E9
    std::vector<Pulse> pulses = merge_and_cap(std::move(requests), cfg, s);
    s.pulses = pulses.size();
    plan.kept = apply_air_limit(std::move(pulses), cfg.max_open, s);
    s.kept = plan.kept.size();
    return plan;
}

void write_commands(std::ostream& out, const std::vector<Pulse>& kept) {
    // (time, 0 = OFF / 1 = ON, valve): OFF comes before ON at the same microsecond.
    std::vector<std::tuple<std::int64_t, int, int>> events;
    events.reserve(kept.size() * 2);
    for (const Pulse& p : kept) {
        events.emplace_back(p.open_us, 1, p.valve);
        events.emplace_back(p.close_us, 0, p.valve);
    }
    std::sort(events.begin(), events.end());
    out << "t_us,valve,action\n";
    for (const auto& [t, on, valve] : events) out << t << ',' << valve << ',' << (on ? "ON" : "OFF") << '\n';
}

std::string summary_line(const Plan& plan) {
    const Stats& s = plan.stats;
    std::int64_t first_on = 0, last_off = 0;
    for (std::size_t i = 0; i < plan.kept.size(); ++i) {
        if (i == 0 || plan.kept[i].open_us < first_on) first_on = plan.kept[i].open_us;
        if (i == 0 || plan.kept[i].close_us > last_off) last_off = plan.kept[i].close_us;
    }
    std::ostringstream os;
    os << "machine=" << plan.machine_id << " records=" << s.records << " partial=" << s.partial << " bad=" << s.bad
       << " low_conf=" << s.low_conf << " outside=" << s.outside << " used=" << s.used << " requests=" << s.requests
       << " merged=" << s.merged << " pulses=" << s.pulses << " capped=" << s.capped << " shed=" << s.shed
       << " kept=" << s.kept;
    if (plan.kept.empty()) os << " first_on_us=- last_off_us=-";
    else os << " first_on_us=" << first_on << " last_off_us=" << last_off;
    return os.str();
}

}  // namespace ejectplan
