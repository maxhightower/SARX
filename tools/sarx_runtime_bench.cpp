// SARX-4R7: frame-cost benchmark of the unified runtime (controller + anatomy
// step per actor, rendering excluded).
//
// States (each prepared once from an inline scenario, then copied N times so
// every actor has an identical, independent state sharing one binding):
//   intact   - walking, rig-driven, no damage
//   wounded  - walking after a 500 J knee crush (local simulation)
//   dynamic  - knocked down, whole body simulated while falling
//   sleeping - knocked down and settled until every voxel sleeps
// Actor counts 1, 10, 50. Three trials; the (state, count) order is rotated
// between trials so slow drift does not favour one configuration. Reports per
// actor-step and per-frame p50/p95/p99/max in milliseconds.
//
// Usage: sarx_runtime_bench [--schema assets/anatomy/quaternius_humanoid.json]
//                           [--trials 3] [--out evidence.tsv] [--state S] [--count N]
//                           [--frames F] [--harness]
// Default timing is controller.update + runtime.step per actor (the runtime);
// --harness times Scenario::advance, which adds the per-frame test recording.

#include "sarx/scenario.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace sarx;

namespace {

double now_ms() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

double pct(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double idx = p * static_cast<double>(v.size() - 1);
    const auto lo = static_cast<std::size_t>(idx);
    const std::size_t hi = std::min(lo + 1, v.size() - 1);
    return v[lo] + (v[hi] - v[lo]) * (idx - static_cast<double>(lo));
}

std::unique_ptr<Scenario> prepare(const std::string& schema, const std::string& state) {
    std::string events;
    if (state == "intact") events = R"([{"t":0.0,"intent":{"kind":"walk"}}])";
    if (state == "wounded")
        events = R"([{"t":0.0,"intent":{"kind":"walk"}},{"t":0.5,"damage":{"type":"crush","articulation":"left_knee","along":-0.5,"offset":[0,0,0.05],"radius":0.07,"energy":500}}])";
    if (state == "dynamic" || state == "sleeping") events = R"([{"t":0.2,"knockdown":{"velocity":[0,0,2.5]}}])";
    const std::string doc = R"({"name":"bench_)" + state + R"(","schema":")" + schema + R"(","duration":600,"fps":60,"seed":0,)"
        + R"("controller":{"predictive":false,"recover":false},"events":)" + events + "}";
    auto sc = std::make_unique<Scenario>(Json::parse(doc), ".");
    const double warm = state == "intact" ? 1.0 : state == "wounded" ? 1.2 : 0.5;
    while (sc->frames().size() * sc->dt() < warm) sc->advance();
    if (state == "sleeping") {
        int guard = 0;
        while (sc->runtime().body().dynamic_voxel_count() > 0 && guard++ < 60 * 30) sc->advance();
        std::fprintf(stderr, "sleeping: settled after %.1f s, dynamic voxels %zu\n", sc->frames().size() * sc->dt(), sc->runtime().body().dynamic_voxel_count());
    }
    return sc;
}

} // namespace

int main(int argc, char** argv) {
    std::string schema = std::string(SARX_SOURCE_DIR) + "/assets/anatomy/quaternius_humanoid.json";
    int trials = 3;
    std::string out, only_state;
    int only_count = 0, frames_override = 0;
    bool harness = false;  // time Scenario::advance (includes per-frame recording) instead of controller + runtime
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--schema") && i + 1 < argc) schema = argv[++i];
        else if (!std::strcmp(argv[i], "--trials") && i + 1 < argc) trials = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
        else if (!std::strcmp(argv[i], "--state") && i + 1 < argc) only_state = argv[++i];
        else if (!std::strcmp(argv[i], "--count") && i + 1 < argc) only_count = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--frames") && i + 1 < argc) frames_override = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--harness")) harness = true;
    }
    std::vector<std::string> states{"intact", "wounded", "dynamic", "sleeping"};
    std::vector<int> counts{1, 10, 50};
    if (!only_state.empty()) states = {only_state};
    if (only_count > 0) counts = {only_count};
    std::vector<std::unique_ptr<Scenario>> base;
    for (const auto& s : states) base.push_back(prepare(schema, s));
    std::fprintf(stderr, "voxels %zu, voxel size %.3f m, threads per body step: shared pool\n", base[0]->runtime().body().voxel_count(), base[0]->runtime().body().voxel_size());

    struct Cell {
        std::vector<double> actor, frame;
    };
    std::vector<Cell> cells(states.size() * counts.size());
    std::vector<std::pair<std::size_t, std::size_t>> order;
    for (std::size_t s = 0; s < states.size(); ++s)
        for (std::size_t c = 0; c < counts.size(); ++c) order.push_back({s, c});
    for (int t = 0; t < trials; ++t) {
        std::rotate(order.begin(), order.begin() + static_cast<long>((t * 5) % order.size()), order.end());
        for (const auto& [s, c] : order) {
            const int n = counts[c];
            const int frames = frames_override > 0 ? frames_override : states[s] == "dynamic" ? (n >= 50 ? 8 : n >= 10 ? 20 : 40) : 40;
            std::vector<std::unique_ptr<Scenario>> actors;
            for (int a = 0; a < n; ++a) actors.push_back(base[s]->rollout_copy());
            Cell& cell = cells[s * counts.size() + c];
            for (int f = 0; f < frames; ++f) {
                const double f0 = now_ms();
                for (auto& a : actors) {
                    const double a0 = now_ms();
                    if (harness) a->advance();
                    else {
                        a->controller().update(a->dt());
                        a->runtime().step(a->dt());
                    }
                    cell.actor.push_back(now_ms() - a0);
                }
                cell.frame.push_back(now_ms() - f0);
            }
            std::fprintf(stderr, "trial %d %-8s x%-2d done\n", t + 1, states[s].c_str(), n);
        }
    }
    std::FILE* o = out.empty() ? stdout : std::fopen(out.c_str(), "w");
    std::fprintf(o, "state\tactors\tsamples\tactor_p50_ms\tactor_p95_ms\tactor_p99_ms\tactor_max_ms\tframe_p50_ms\tframe_p95_ms\tframe_p99_ms\tframe_max_ms\n");
    for (std::size_t s = 0; s < states.size(); ++s)
        for (std::size_t c = 0; c < counts.size(); ++c) {
            const Cell& k = cells[s * counts.size() + c];
            std::fprintf(o, "%s\t%d\t%zu\t%.3f\t%.3f\t%.3f\t%.3f\t%.2f\t%.2f\t%.2f\t%.2f\n", states[s].c_str(), counts[c], k.actor.size(), pct(k.actor, 0.5), pct(k.actor, 0.95),
                         pct(k.actor, 0.99), pct(k.actor, 1.0), pct(k.frame, 0.5), pct(k.frame, 0.95), pct(k.frame, 0.99), pct(k.frame, 1.0));
        }
    if (o != stdout) std::fclose(o);
    return 0;
}
