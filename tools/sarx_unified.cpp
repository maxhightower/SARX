// sarx_unified: the single SARX-1..4 runtime executable.
//   sarx_unified joints  <schema.json>            list rig joints (rest world)
#include "sarx/capability.hpp"
#include "sarx/anatomy_render.hpp"
#include "sarx/rig_binding.hpp"
#include "sarx/scenario.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <cmath>
#include <filesystem>

#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#if defined(_WIN32)
// MSVC spells the POSIX pipe calls with a leading underscore; the frame
// recorder writes raw RGB, so the pipe must be binary.
#define SARX_POPEN(command) _popen(command, "wb")
#define SARX_PCLOSE _pclose
#else
#define SARX_POPEN(command) popen(command, "w")
#define SARX_PCLOSE pclose
#endif

using namespace sarx;

static int cmd_joints(const std::string& schema_path) {
    const Json doc = Json::parse_file(schema_path);
    RigAsset rig;
    if (doc.at("rig").string_or("kind", "gltf") == "procedural") {
        rig = build_procedural_rig();
    } else {
        RigImportOptions o;
        o.unit_scale = doc.at("rig").number_or("unit_scale", 1.0);
        rig = load_rig_gltf(doc.at("rig").at("character").as_string());
    }
    for (std::size_t j = 0; j < rig.joints.size(); ++j) {
        const Vec3 p = rig.rest_joint_position(static_cast<int>(j));
        std::printf("%2zu %-18s parent=%-14s pos=(%+.3f %+.3f %+.3f)\n", j, rig.joints[j].name.c_str(),
            rig.joints[j].parent < 0 ? "-" : rig.joints[static_cast<std::size_t>(rig.joints[j].parent)].name.c_str(), p.x, p.y, p.z);
    }
    std::printf("vertices=%zu triangles=%zu clips=%zu\n", rig.rest_positions.size(), rig.indices.size() / 3, rig.clips.size());
    for (const auto& w : rig.warnings) std::printf("warning: %s\n", w.c_str());
    return 0;
}

static int cmd_import(const std::string& schema_path, double voxel) {
    AnatomySchema schema = load_anatomy_schema(schema_path);
    if (voxel > 0.0) schema.voxel_size = voxel;
    const RigAsset rig = load_schema_rig(schema);
    const BoundAnatomy bound = bind_rig_anatomy(rig, schema);
    std::printf("%s", bound.report.to_json().dump().c_str());
    return 0;
}

static int cmd_capability(const std::string& schema_path, double voxel) {
    AnatomySchema schema = load_anatomy_schema(schema_path);
    if (voxel > 0.0) schema.voxel_size = voxel;
    const RigAsset rig = load_schema_rig(schema);
    const BoundAnatomy bound = bind_rig_anatomy(rig, schema);
    AnatomicalRuntime rt(bound);
    const CapabilityModel model(bound, rt);
    const CapabilitySnapshot s = model.evaluate(rt);
    for (std::size_t i = 0; i < s.actuators.size(); ++i) {
        const auto& a = s.actuators[i];
        std::printf("%-28s %-8s vox=%4zu thr=%4zu cap=%.2f lp=%.2f or=%.2f in=%.2f tau=%6.1f %s\n", a.name.c_str(),
            capability_status_name(a.status), a.rest_voxels, a.connected_voxels, a.capacity, a.f_loadpath, a.f_origin,
            a.f_insertion, a.available_torque, a.reason.c_str());
    }
    for (const auto& j : s.joints)
        std::printf("joint %-18s %-8s cont=%.2f shaft=%.2f %s\n", j.name.c_str(), capability_status_name(j.status), j.bone_continuity, j.distal_shaft, j.reason.c_str());
    for (const auto& c : s.chains)
        std::printf("chain %-12s %-8s reach=%.3f support=%.2f motor=%.2f %s\n", c.name.c_str(), capability_status_name(c.status), c.reach, c.support_capacity, c.motor_capacity, c.reason.c_str());
    for (const auto& a : s.actions)
        std::printf("action %-20s %-8s bound=%.2f %s\n", a.action.c_str(), capability_status_name(a.status), a.bound, a.reason.c_str());
    std::printf("mass=%.2f com=(%.3f %.3f %.3f)\n", s.attached_mass, s.center_of_mass.x, s.center_of_mass.y, s.center_of_mass.z);
    return 0;
}

// ---- scenario runner / frame recorder ----------------------------------------

static std::string arg_value(const std::vector<std::string>& args, const std::string& key, const std::string& fallback) {
    for (std::size_t i = 0; i + 1 < args.size(); ++i)
        if (args[i] == key) return args[i + 1];
    return fallback;
}
static bool arg_flag(const std::vector<std::string>& args, const std::string& key) {
    return std::find(args.begin(), args.end(), key) != args.end();
}

static void overlay(AnatomyImage& img, const Scenario& sc, const ScenarioFrame& f, const std::string& view, const std::string& banner) {
    const AdaptiveController& ctl = sc.controller();
    const ControllerStatus& st = ctl.status();
    const CapabilitySnapshot& cap = ctl.capability();
    const MotorSkeleton& m = ctl.motor();
    char buf[256];
    const int w = static_cast<int>(img.width());
    draw_panel(img, 0, 0, w, 54);
    std::snprintf(buf, sizeof buf, "%s  [%s]", sc.name().c_str(), view.c_str());
    draw_text(img, 8, 4, buf, {255, 255, 255});
    std::snprintf(buf, sizeof buf, "frame %04zu  t=%6.3fs  ctl %.2f ms  physics %.2f ms  voxels %zu (dynamic %zu)  islands %zu", f.index, f.time,
                  f.control_ms, f.physics_ms, sc.runtime().body().voxel_count(), f.dynamic_voxels, f.islands);
    draw_text(img, 8, 20, buf, {200, 210, 220});
    std::snprintf(buf, sizeof buf, "MODE %-14s %s", control_mode_name(st.mode), st.reason.substr(0, 96).c_str());
    draw_text(img, 8, 36, buf, st.mode == ControlMode::Falling || st.mode == ControlMode::Down ? Rgb8{255, 120, 100} : Rgb8{140, 235, 150});
    // Capability panel.
    const int px = w - 386;
    int rows = static_cast<int>(cap.chains.size()) + 3;
    for (const auto& a : cap.actuators) rows += a.status == CapabilityStatus::Degraded || a.status == CapabilityStatus::Invalid ? 1 : 0;
    rows = std::min(rows, 22);
    draw_panel(img, px, 60, 382, 16 * rows + 8);
    int y = 64;
    draw_text(img, px + 6, y, "CAPABILITY (derived from tissue)", {255, 255, 255});
    y += 16;
    for (std::size_t c = 0; c < cap.chains.size(); ++c) {
        const auto& ch = cap.chains[c];
        // "unk N": directional actuators of the chain that are Unknown (zero
        // torque, excluded from the motor figure), so a partial model is visible.
        char unk[32] = "";
        if (ch.unmodelled_actuators > 0) std::snprintf(unk, sizeof unk, " unk %zu", ch.unmodelled_actuators);
        std::snprintf(buf, sizeof buf, "%-10s %-8s sup %3.0f%% mot %3.0f%%%s", ch.name.c_str(), capability_status_name(ch.status), 100 * ch.support_capacity,
                      100 * ch.motor_capacity, unk);
        const Rgb8 col = ch.status == CapabilityStatus::Viable ? Rgb8{150, 230, 160}
            : ch.status == CapabilityStatus::Degraded ? Rgb8{250, 210, 110}
            : ch.status == CapabilityStatus::Unknown ? Rgb8{170, 180, 255} : Rgb8{255, 120, 100};
        draw_text(img, px + 6, y, buf, col);
        y += 16;
    }
    int shown = 0;
    for (const auto& a : cap.actuators) {
        if (a.status != CapabilityStatus::Degraded && a.status != CapabilityStatus::Invalid) continue;
        if (++shown > rows - static_cast<int>(cap.chains.size()) - 3) break;
        std::snprintf(buf, sizeof buf, " %-24s %3.0f%% %5.1fNm", a.name.c_str(), 100 * a.capacity, a.available_torque);
        draw_text(img, px + 6, y, buf, a.status == CapabilityStatus::Invalid ? Rgb8{255, 120, 100} : Rgb8{250, 210, 110});
        y += 16;
    }
    std::snprintf(buf, sizeof buf, "mass %.1f kg  balance %+.3f m", cap.attached_mass, st.balance_margin);
    draw_text(img, px + 6, y, buf, {200, 210, 220});
    y += 16;
    std::snprintf(buf, sizeof buf, "speed %.2f m/s  stride x%.2f  dist %.2f m", st.speed, st.stride_scale, st.distance);
    draw_text(img, px + 6, y, buf, {200, 210, 220});
    // Bottom: action + banner.
    const int h = static_cast<int>(img.height());
    draw_panel(img, 0, h - 40, w, 40);
    std::string line = "stance " + (st.stance_chain >= 0 ? m.chain_name(st.stance_chain) : std::string("both/none"));
    if (st.reach_chain >= 0) { std::snprintf(buf, sizeof buf, "  reach %s err %.3f m", m.chain_name(st.reach_chain).c_str(), st.reach_error); line += buf; }
    if (!st.action_result.empty()) line += "  result: " + st.action_result.substr(0, 90);
    draw_text(img, 8, h - 36, line, {200, 210, 220});
    if (!banner.empty()) draw_text(img, 8, h - 19, banner.substr(0, 116), {255, 225, 120});
}

static int cmd_run(const std::vector<std::string>& args) {
    const std::string path = args[1];
    auto sc = Scenario::load(path);
    const std::string out_dir = arg_value(args, "--out", "");
    const bool video = arg_flag(args, "--video") && !out_dir.empty();
    const std::string view = arg_value(args, "--view", sc->document().string_or("view", "external"));
    const std::string sha = arg_value(args, "--sha", "unknown");
    const bool skeleton = arg_flag(args, "--skeleton") || sc->document().find("skeleton") != nullptr;
    if (!out_dir.empty()) std::filesystem::create_directories(out_dir);
    const std::string stem = out_dir.empty() ? "" : out_dir + "/" + sc->name();
    AnatomyCamera cam;
    cam.width = view == "split" ? 640 : 960;
    cam.height = 540;
    Vec3 cam_offset{2.3, 0.55, 2.9};
    double look_height = 0.95;
    if (const Json* c = sc->document().find("camera")) {
        if (const Json* o = c->find("offset")) cam_offset = {o->items()[0].as_number(), o->items()[1].as_number(), o->items()[2].as_number()};
        cam.vertical_fov_degrees = c->number_or("fov", cam.vertical_fov_degrees);
        look_height = c->number_or("look_height", look_height);
    }
    FILE* pipe = nullptr;
    const std::size_t out_w = view == "split" ? cam.width * 2 : cam.width;
    if (video) {
        const std::string cmd = "ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb24 -s " + std::to_string(out_w) + "x" + std::to_string(cam.height)
            + " -r " + std::to_string(static_cast<int>(std::lround(1.0 / sc->dt()))) + " -i - -c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p \"" + stem + ".mp4\"";
        pipe = SARX_POPEN(cmd.c_str());
        if (!pipe) throw std::runtime_error("cannot start ffmpeg");
    }
    Vec3 focus = sc->controller().motor().root().position;
    std::string banner;
    double banner_until = -1.0;
    std::size_t seen_events = 0;
    while (!sc->done()) {
        sc->advance();
        const ScenarioFrame& f = sc->frames().back();
        if (!video) continue;
        const auto& ev = sc->controller().events();
        for (; seen_events < ev.size(); ++seen_events)
            if (ev[seen_events].kind != "intent") { banner = ev[seen_events].kind + ": " + ev[seen_events].detail; banner_until = f.time + 2.5; }
        for (const auto& label : f.fired) { banner = "EVENT " + label; banner_until = f.time + 2.5; }
        // Camera follows the rig island (or the largest island once passive).
        Vec3 want = f.root;
        if (f.mode == ControlMode::Falling || f.mode == ControlMode::Down) {
            std::size_t best = 0;
            for (const auto& is : sc->runtime().islands())
                if (is.voxels > best) { best = is.voxels; want = is.center_of_mass; }
            want.y = f.root.y;
        }
        focus += (want - focus) * 0.08;
        cam.target = {focus.x, look_height, focus.z};
        cam.position = cam.target + cam_offset;
        AnatomyFrame frame;
        frame.bodies.push_back(&sc->runtime().body());
        for (const auto& s : sc->controller().motor().supports())
            frame.points.push_back({s.point, {90, 220, 120}, 0.02});
        if (f.mode != ControlMode::Falling && f.mode != ControlMode::Down) {
            frame.lines.push_back({{f.com.x, 0.002, f.com.z}, f.com, {240, 220, 90}, 1});
            frame.points.push_back({{f.com.x, 0.004, f.com.z}, {240, 220, 90}, 0.018});
        }
        if (skeleton) {
            // Physical skeleton: fragment centres joined through the joint
            // anchors each side carries (a visible gap is a separated joint).
            for (const auto& l : sc->runtime().body_mut().skeleton_links()) {
                frame.lines.push_back({l.parent_centre, l.parent_anchor, {255, 255, 255}, 2});
                frame.lines.push_back({l.child_anchor, l.child_centre, {255, 255, 255}, 2});
                frame.lines.push_back({l.parent_anchor, l.child_anchor, {255, 60, 60}, 3});
                frame.points.push_back({l.parent_anchor, l.pivot ? Rgb8{255, 200, 60} : Rgb8{120, 200, 255}, 0.012});
            }
        }
        if (sc->controller().intent().kind == IntentKind::Reach || f.reach >= 0)
            frame.points.push_back({sc->reach_target(), {90, 200, 255}, 0.03});
        std::vector<std::uint8_t> rgb;
        if (view == "split") {
            AnatomyImage a = render_anatomy(frame, cam);
            frame.cutaway = true;
            frame.clip_z = sc->document().number_or("clip_z", 0.0);
            AnatomyImage b = render_anatomy(frame, cam);
            AnatomyImage both(out_w, cam.height);
            for (std::size_t y = 0; y < cam.height; ++y) {
                std::copy_n(a.rgb().begin() + static_cast<std::ptrdiff_t>(y * cam.width * 3), cam.width * 3, both.mutable_rgb().begin() + static_cast<std::ptrdiff_t>(y * out_w * 3));
                std::copy_n(b.rgb().begin() + static_cast<std::ptrdiff_t>(y * cam.width * 3), cam.width * 3, both.mutable_rgb().begin() + static_cast<std::ptrdiff_t>((y * out_w + cam.width) * 3));
            }
            overlay(both, *sc, f, "external | cutaway (same state)", f.time < banner_until ? banner : "");
            rgb = both.rgb();
        } else {
            frame.cutaway = view == "cutaway";
            frame.clip_z = sc->document().number_or("clip_z", 0.0);
            AnatomyImage img = render_anatomy(frame, cam);
            overlay(img, *sc, f, view, f.time < banner_until ? banner : "");
            rgb = img.rgb();
        }
        std::fwrite(rgb.data(), 1, rgb.size(), pipe);
    }
    if (pipe && SARX_PCLOSE(pipe) != 0) throw std::runtime_error("ffmpeg failed");
    Json summary = sc->summary();
    const std::string doc_text = sc->document().dump();
    summary.set("source_sha", sha).set("scenario_file", path).set("scenario_digest", hex64(fnv1a64(doc_text.data(), doc_text.size())))
        .set("seed", 0).set("seed_note", "no stochastic terms: the run is a pure function of the scenario and the build");
    if (!out_dir.empty()) {
        write_text_file(stem + ".tsv", sc->tsv());
        write_text_file(stem + ".summary.json", summary.dump());
        write_text_file(stem + ".scenario.json", sc->document().dump());
    }
    Json brief = Json::object();
    for (const char* k : {"name", "frames", "voxels", "final_mode", "final_reason", "action_result", "distance", "foot_slip_max", "replans", "state_digest", "timing"})
        brief.set(k, summary.at(k));
    std::printf("%s\n", brief.dump().c_str());
    if (arg_flag(args, "--events"))
        for (const auto& e : sc->controller().events()) std::printf("  %7.3f %-7s %s\n", e.time, e.kind.c_str(), e.detail.c_str());
    return 0;
}

// ---- bench -------------------------------------------------------------------
// Per-frame cost of the unified runtime for one schema: median / p95 of the
// controller and of the body step, with the active (dynamic) voxel counts.
int cmd_bench(const std::string& schema_path, double voxel) {
    using clock = std::chrono::steady_clock;
    const std::string schema = std::filesystem::absolute(schema_path).string();
    const AnatomySchema probe = load_anatomy_schema(schema);
    const bool q = probe.name == "quaternius_humanoid";
    const std::string knee = q ? "left_knee" : "knee_L", knee2 = q ? "right_knee" : "knee_R", elbow = q ? "right_elbow" : "elbow_R";
    auto doc = [&](const std::string& events, double duration) {
        std::string d = "{\"name\":\"bench\",\"schema\":\"" + schema + "\",\"duration\":" + std::to_string(duration) + ",\"fps\":60,";
        if (voxel > 0.0) d += "\"voxel_size\":" + std::to_string(voxel) + ",";
        return Json::parse(d + "\"events\":[" + events + "]}");
    };
    auto stat = [](std::vector<double> v, double p) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
    };
    const std::string walk = "{\"t\":0.2,\"intent\":{\"kind\":\"walk\"}}";
    struct Scene { const char* name; std::string events; double duration, from; };
    const Scene scenes[] = {
        {"intact_walk", walk, 4.0, 0.5},
        {"damaged_walk", walk + ",{\"t\":1.5,\"damage\":{\"type\":\"crush\",\"articulation\":\"" + knee + "\",\"along\":-0.5,\"offset\":[0,0,0.05],\"radius\":0.07,\"energy\":" + (q ? "400" : "250") + "}}", 4.5, 1.6},
        {"dynamic_fall", walk + ",{\"t\":1.5,\"damage\":{\"type\":\"sever\",\"articulation\":\"" + knee + "\",\"along\":-0.5,\"radius\":0.16}},{\"t\":1.5,\"damage\":{\"type\":\"sever\",\"articulation\":\"" + knee2 + "\",\"along\":-0.5,\"radius\":0.16}}", 3.5, 1.6},
        {"settled_sleeping", "{\"t\":0.3,\"damage\":{\"type\":\"sever\",\"articulation\":\"" + elbow + "\",\"along\":0.4,\"radius\":0.08}}", 6.0, 4.5},
    };
    std::printf("schema\tvoxel_m\tvoxels\tscene\tframes\tcontrol_ms_median\tcontrol_ms_p95\tphysics_ms_median\tphysics_ms_p95\tdynamic_voxels_median\tdynamic_voxels_max\tislands\n");
    for (const Scene& sc : scenes) {
        Scenario s(doc(sc.events, sc.duration), ".");
        s.run();
        std::vector<double> c, ph, dyn;
        for (const auto& f : s.frames())
            if (f.time >= sc.from) { c.push_back(f.control_ms); ph.push_back(f.physics_ms); dyn.push_back(static_cast<double>(f.dynamic_voxels)); }
        std::printf("%s\t%.3f\t%zu\t%s\t%zu\t%.3f\t%.3f\t%.3f\t%.3f\t%.0f\t%.0f\t%zu\n", probe.name.c_str(), s.bound().schema.voxel_size, s.runtime().body().voxel_count(), sc.name, c.size(),
                    stat(c, 0.5), stat(c, 0.95), stat(ph, 0.5), stat(ph, 0.95), stat(dyn, 0.5), stat(dyn, 0.999), s.runtime().islands().size());
        std::fflush(stdout);
    }
    std::printf("\nschema\tentities\tvoxels_total\tscene\tframes\tframe_ms_median\tframe_ms_p95\tper_entity_ms_median\n");
    for (const int n : {1, 10, 50}) {
        std::vector<std::unique_ptr<Scenario>> crowd;
        for (int i = 0; i < n; ++i) crowd.push_back(std::make_unique<Scenario>(doc("{\"t\":" + std::to_string(0.2 + 0.013 * i) + ",\"intent\":{\"kind\":\"walk\"}}", 3.0), "."));
        std::vector<double> ms;
        std::size_t voxels = 0;
        for (const auto& e : crowd) voxels += e->runtime().body().voxel_count();
        for (int f = 0; f < 180; ++f) {
            const auto t0 = clock::now();
            for (const auto& e : crowd) e->advance();
            const double dt = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
            if (f >= 30) ms.push_back(dt);
        }
        std::printf("%s\t%d\t%zu\tintact_walk\t%zu\t%.3f\t%.3f\t%.3f\n", probe.name.c_str(), n, voxels, ms.size(), stat(ms, 0.5), stat(ms, 0.95), stat(ms, 0.5) / n);
        std::fflush(stdout);
    }
    return 0;
}

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        if (args.size() >= 2 && args[0] == "joints") return cmd_joints(args[1]);
        if (args.size() >= 2 && args[0] == "import") return cmd_import(args[1], args.size() >= 3 ? std::stod(args[2]) : 0.0);
        if (args.size() >= 2 && args[0] == "capability") return cmd_capability(args[1], args.size() >= 3 ? std::stod(args[2]) : 0.0);
        if (args.size() >= 2 && args[0] == "run") return cmd_run(args);
        if (args.size() >= 2 && args[0] == "bench") return cmd_bench(args[1], args.size() >= 3 ? std::stod(args[2]) : 0.0);
        if (args.size() >= 2 && args[0] == "export-procedural-rig") {
            const RigAsset rig = build_procedural_rig();
            write_rig_glb(rig, args[1]);
            std::printf("wrote %s digest %s\n", args[1].c_str(), hex64(rig_digest(rig)).c_str());
            return 0;
        }
        std::fprintf(stderr, "usage: sarx_unified joints <schema.json>\n");
        std::fprintf(stderr, "       sarx_unified bench <schema.json> [voxel_m]\n");
        return 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "sarx_unified: %s\n", e.what());
        return 1;
    }
}
