// planner.cpp - the ejector planner following rules E2 to E10.
#include "ejectplan/planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <sstream>
#include <tuple>

namespace ejectplan {

namespace {

void append_i64(std::string& out, std::int64_t value) {
    char buf[24];
    std::uint64_t mag = 0;
    if (value < 0) {
        out.push_back('-');
        mag = 0ULL - static_cast<std::uint64_t>(value);
    } else {
        mag = static_cast<std::uint64_t>(value);
    }
    std::size_t n = 0;
    do {
        buf[n++] = static_cast<char>('0' + (mag % 10));
        mag /= 10;
    } while (mag != 0);
    while (n > 0) out.push_back(buf[--n]);
}

}  // namespace

bool is_valid(const Detection& d, const DetHeader& header) {
    return d.defect >= 1 && d.defect <= 4 && d.confidence <= 100 && d.x_min <= d.x_max &&
           d.x_max < header.sensor_width_px;
}

std::vector<std::int64_t> unwrap_times(const std::vector<std::uint32_t>& t_cam) {
    std::vector<std::int64_t> out;
    if (t_cam.empty()) return out;
    out.reserve(t_cam.size());
    out.push_back(static_cast<std::int64_t>(t_cam[0]));
    for (std::size_t i = 1; i < t_cam.size(); ++i) {
        const std::uint32_t diff = t_cam[i] - t_cam[i - 1];
        const std::int32_t signed_diff = static_cast<std::int32_t>(diff);
        out.push_back(out.back() + static_cast<std::int64_t>(signed_diff));
    }
    return out;
}

std::pair<int, int> valve_range(std::uint16_t x_min, std::uint16_t x_max, const DetHeader& header,
                                const MachineConfig& cfg) {
    const double ppm = static_cast<double>(header.px_per_mm_x100) / 100.0;
    const double pitch_px = cfg.valve_pitch_mm * ppm;
    const double margin_px = cfg.margin_mm * ppm;
    int first = static_cast<int>(std::floor((static_cast<double>(x_min) - margin_px) / pitch_px));
    int last = static_cast<int>(std::floor((static_cast<double>(x_max) + margin_px) / pitch_px));
    first = std::max(first, 0);
    last = std::min(last, cfg.valves - 1);
    return {first, last};
}

std::vector<Pulse> merge_and_cap(std::vector<Request> requests, const MachineConfig& cfg, Stats& stats) {
    if (requests.empty()) return {};

    // E7: group by valve and sort each valve's requests by (open_us, seq).
    std::sort(requests.begin(), requests.end(), [](const Request& a, const Request& b) {
        return std::tie(a.valve, a.open_us, a.seq) < std::tie(b.valve, b.open_us, b.seq);
    });

    std::vector<Pulse> pulses;
    pulses.reserve(requests.size());
    for (const Request& r : requests) {
        if (!pulses.empty() && pulses.back().valve == r.valve && r.open_us < pulses.back().close_us + cfg.min_off_us) {
            pulses.back().close_us = std::max(pulses.back().close_us, r.close_us);
            ++stats.merged;
        } else {
            pulses.push_back(Pulse{r.open_us, r.close_us, r.valve});
        }
    }

    // E8: cap pulses that exceed max_on_us after merging.
    for (Pulse& p : pulses) {
        if (p.close_us - p.open_us > cfg.max_on_us) {
            p.close_us = p.open_us + cfg.max_on_us;
            ++stats.capped;
        }
    }
    return pulses;
}

std::vector<Pulse> apply_air_limit(std::vector<Pulse> pulses, int max_open, Stats& stats) {
    if (max_open <= 0) {
        stats.shed += pulses.size();
        return {};
    }

    std::sort(pulses.begin(), pulses.end(), [](const Pulse& a, const Pulse& b) {
        return std::tie(a.open_us, a.valve) < std::tie(b.open_us, b.valve);
    });

    std::priority_queue<std::int64_t, std::vector<std::int64_t>, std::greater<std::int64_t>> active_closes;
    std::vector<Pulse> kept;
    kept.reserve(pulses.size());

    for (const Pulse& p : pulses) {
        while (!active_closes.empty() && active_closes.top() <= p.open_us) {
            active_closes.pop();
        }
        if (static_cast<int>(active_closes.size()) >= max_open) {
            ++stats.shed;
        } else {
            active_closes.push(p.close_us);
            kept.push_back(p);
        }
    }
    return kept;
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
    times.reserve(log.records.size());
    index.reserve(log.records.size());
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
    requests.reserve(index.size() * 2);
    for (std::size_t k = 0; k < index.size(); ++k) {
        const Detection& d = log.records[index[k]];
        if (d.confidence < cfg.min_conf[d.defect]) {
            ++s.low_conf;
            continue;
        }
        const std::pair<int, int> vr = valve_range(d.x_min, d.x_max, log.header, cfg);
        const int first = vr.first;
        const int last = vr.second;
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

    std::string buf;
    buf.reserve(65536);
    buf.append("t_us,valve,action\n");
    for (const auto& ev : events) {
        append_i64(buf, std::get<0>(ev));
        buf.push_back(',');
        append_i64(buf, std::get<2>(ev));
        buf.append(std::get<1>(ev) ? ",ON\n" : ",OFF\n");
        if (buf.size() >= 60000) {
            out.write(buf.data(), static_cast<std::streamsize>(buf.size()));
            buf.clear();
        }
    }
    if (!buf.empty()) out.write(buf.data(), static_cast<std::streamsize>(buf.size()));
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
