// SARX-4R3: resolution-independent topology.
//
// Both rigs are bound at 2, 2.5, 3 and 5 cm. Predeclared gates per (rig, h):
//   R3-A  the binding succeeds and every chain contact region owns voxels;
//   R3-B  an articulated passive release from the rest pose stays bounded:
//         finite, energy never above 1.01 x the release value, no island
//         ejected, no joint opens beyond 0.5 h, no bone deforms beyond 0.25 h;
//   R3-C  every Unknown actuator grants zero torque and carries a reason
//         (fail closed), and an intact body has no Invalid chain.
// The count of modelled / Unknown actuators per resolution is reported, not
// gated: what the lattice can represent is the measured result.
#include "sarx/scenario.hpp"
#include "sarx_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace sarx;
using sarx_test::check;

namespace {

void run_case(const std::string& rel, double h) {
    AnatomySchema schema = load_anatomy_schema(sarx_test::root() + rel);
    schema.voxel_size = h;
    char tag_buf[96];
    std::snprintf(tag_buf, sizeof tag_buf, "%s h=%.3f", schema.name.c_str(), h);
    const std::string tag = tag_buf;
    BoundAnatomy bound;
    std::string error;
    try {
        bound = bind_rig_anatomy(load_schema_rig(schema), schema);
    } catch (const std::exception& e) {
        error = e.what();
    }
    check(error.empty(), tag + ": binds (" + error + ")");
    if (!error.empty()) return;

    AnatomicalRuntime rest(bound);
    const CapabilityModel model(bound, rest);
    const CapabilitySnapshot snap = model.evaluate(rest);
    std::size_t modelled = 0, unknown = 0;
    std::string unknown_names;
    for (const auto& a : snap.actuators) {
        if (a.status == CapabilityStatus::Unknown) {
            ++unknown;
            unknown_names += " " + a.name;
            check(a.available_torque == 0.0 && snap.torque_limit(a.dof, a.direction) == 0.0 && !a.reason.empty(),
                  tag + ": " + a.name + " is Unknown and grants no torque");
        } else {
            ++modelled;
        }
    }
    std::size_t capsular = 0, unknown_joints = 0;
    for (const auto& j : snap.joints) {
        capsular += j.capsular ? 1u : 0u;
        unknown_joints += j.status == CapabilityStatus::Unknown ? 1u : 0u;
    }
    for (const auto& c : snap.chains) check(c.status != CapabilityStatus::Invalid, tag + ": intact chain " + c.name + " is not Invalid");

    // Articulated passive release from the rest pose, 2 s.
    AnatomicalRuntime rt(bound);
    AnatomyBody& body = rt.body_mut();
    const std::size_t islands0 = body.components().size();
    rt.release_rig();
    bool finite = true;
    double e0 = 0, e_max = -1e300, gap = 0, rigid = 0;
    bool first = true;
    for (int f = 0; f < 120; ++f) {
        rt.step(1.0 / 60.0);
        const AnatomyMechanics m = body.mechanics();
        finite = finite && m.finite;
        const double e = m.kinetic + m.potential;
        if (first) { e0 = e; first = false; }
        e_max = std::max(e_max, e);
        gap = std::max(gap, body.bone_joint_gap());
        rigid = std::max(rigid, body.bone_shape_error());
    }
    std::printf("R3 sweep  %-28s voxels=%6zu fragments=%3zu joints=%3zu actuators modelled=%2zu unknown=%2zu joints unknown=%zu capsular=%zu | release: E ratio %.4f gap %.2f h bone %.2f h islands %zu->%zu%s%s\n",
                tag.c_str(), body.voxel_count(), body.bone_fragment_count(), body.bone_joint_count(), modelled, unknown, unknown_joints, capsular,
                e_max / e0, gap / h, rigid / h, islands0, body.components().size(), unknown ? " | Unknown:" : "", unknown_names.c_str());
    check(finite, tag + ": release stays finite");
    check(e_max <= 1.01 * e0, tag + ": release energy bounded (" + std::to_string(e_max / e0) + ")");
    check(body.components().size() == islands0, tag + ": nothing is ejected");
    check(gap <= 0.5 * h, tag + ": joints stay closed (" + std::to_string(gap / h) + " h)");
    check(rigid <= 0.25 * h, tag + ": bone stays rigid (" + std::to_string(rigid / h) + " h)");
}

} // namespace

int main() {
    for (const char* rel : {"/assets/anatomy/quaternius_humanoid.json", "/assets/anatomy/sarx_brawler.json"})
        for (const double h : {0.02, 0.025, 0.03, 0.05}) run_case(rel, h);
    return sarx_test::finish("SARX-4R3 resolution tests");
}
