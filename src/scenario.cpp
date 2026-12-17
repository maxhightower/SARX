#include "sarx/scenario.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace sarx {
namespace {

Vec3 vec3(const Json& j, const char* what) {
    const auto& a = j.items(what);
    if (a.size() != 3) throw JsonError(std::string(what) + " must have 3 numbers");
    return {a[0].as_number(what), a[1].as_number(what), a[2].as_number(what)};
}
Vec3 vec3_or(const Json& o, const std::string& key, const Vec3& fallback) {
    const Json* j = o.find(key);
    return j ? vec3(*j, key.c_str()) : fallback;
}
Vec3 rot(const JointTransform& x, const Vec3& v) {
    return {x.m[0] * v.x + x.m[3] * v.y + x.m[6] * v.z, x.m[1] * v.x + x.m[4] * v.y + x.m[7] * v.z,
            x.m[2] * v.x + x.m[5] * v.y + x.m[8] * v.z};
}
double now_ms() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

} // namespace

AnatomyDamage Scenario::make_damage(const Json& spec, const BoundAnatomy& bound, const std::vector<JointTransform>& joints) {
    const std::string type = spec.at("type").as_string("damage.type");
    Vec3 point{}, axis{0, 1, 0};
    JointTransform x{};
    if (spec.bool_or("world", false)) {
        point = vec3(spec.at("center"), "damage.center");
    } else {
        const int ai = bound.find_articulation(spec.at("articulation").as_string("damage.articulation"));
        if (ai < 0) throw JsonError("damage.articulation '" + spec.at("articulation").as_string() + "' is not in the anatomy schema");
        const BoundArticulation& art = bound.articulations[static_cast<std::size_t>(ai)];
        const double along = spec.number_or("along", 0.0);
        const Vec3 end = along < 0.0 ? art.path_origin : (art.distal_joint >= 0 ? art.distal_rest : art.path_end);
        axis = normalized(along < 0.0 ? art.pivot - art.path_origin : end - art.pivot);
        point = art.pivot + (end - art.pivot) * std::abs(along) + vec3_or(spec, "offset", {});
        const int frame = along < 0.0 ? art.parent_joint : art.joint;
        if (frame >= 0 && frame < static_cast<int>(joints.size())) x = joints[static_cast<std::size_t>(frame)];
    }
    auto dir = [&](const std::string& key, const Vec3& fallback) { return normalized(rot(x, vec3_or(spec, key, fallback))); };
    const Vec3 c = x.apply(point);
    if (type == "cut") {
        // A straight blade (edge direction, length) pushed along `travel`
        // from `start` metres before the anchor to `depth` metres past it.
        const Vec3 edge = dir("edge", {1, 0, 0}), travel = dir("travel", {0, 0, -1});
        const double len = spec.number_or("length", 0.3), start = spec.number_or("start", 0.15), depth = spec.number_or("depth", 0.0);
        BladeStroke s;
        const int n = 8;
        for (int i = 0; i <= n; ++i) {
            const Vec3 p = c + travel * (-start + (start + depth) * static_cast<double>(i) / n);
            s.poses.push_back({p - edge * (0.5 * len), p + edge * (0.5 * len)});
        }
        s.energy = spec.number_or("energy", 1.0e5);
        s.sharpness = spec.number_or("sharpness", 1.0);
        s.wedge = spec.number_or("wedge", 0.15);
        s.momentum_transfer = spec.number_or("momentum_transfer", 0.0);
        return AnatomyDamage::make_blade(s);
    }
    if (type == "sever") {
        CutDiskDamage d;
        d.center = c;
        d.normal = dir("normal", axis);
        d.radius = spec.number_or("radius", 0.12);
        d.energy = spec.number_or("energy", 1.0e6);
        d.sharpness = spec.number_or("sharpness", 1.0);
        return AnatomyDamage::make_disk(d);
    }
    if (type == "crush") {
        CrushDamage d;
        d.center = c;
        d.radius = spec.number_or("radius", 0.06);
        d.energy = spec.number_or("energy", 200.0);
        d.core_fraction = spec.number_or("core_fraction", 0.0);
        d.impulse = rot(x, vec3_or(spec, "impulse", {}));
        return AnatomyDamage::make_crush(d);
    }
    if (type == "bullet") {
        BulletShot b;
        b.direction = dir("direction", {0, 0, -1});
        b.origin = c - b.direction * spec.number_or("standoff", 1.0);
        b.speed = spec.number_or("speed", b.speed);
        b.mass = spec.number_or("mass", b.mass);
        b.radius = spec.number_or("radius", b.radius);
        return AnatomyDamage::make_bullet(b);
    }
    throw JsonError("damage.type '" + type + "' is not one of cut, sever, crush, bullet");
}

std::unique_ptr<Scenario> Scenario::load(const std::string& path) {
    const auto slash = path.find_last_of("/\\");
    return std::make_unique<Scenario>(Json::parse_file(path), slash == std::string::npos ? std::string(".") : path.substr(0, slash));
}

Scenario::Scenario(const Json& doc, const std::string& base_dir) : doc_(doc) {
    name_ = doc.string_or("name", "scenario");
    std::string schema_path = doc.at("schema").as_string("schema");
    // Absolute on POSIX ("/...") or Windows ("C:..."); otherwise relative to the scenario file.
    const bool absolute = !schema_path.empty() && (schema_path[0] == '/' || schema_path[0] == '\\' || (schema_path.size() > 1 && schema_path[1] == ':'));
    if (!schema_path.empty() && !absolute) schema_path = base_dir + "/" + schema_path;
    AnatomySchema schema = load_anatomy_schema(schema_path);
    if (doc.number_or("voxel_size", 0.0) > 0.0) schema.voxel_size = doc.number_or("voxel_size", 0.0);
    const RigAsset rig = load_schema_rig(schema);
    bound_ = std::make_unique<BoundAnatomy>(bind_rig_anatomy(rig, schema));
    AnatomicalRuntimeConfig rc;
    rc.pose_substeps = static_cast<int>(doc.number_or("pose_substeps", 2));
    runtime_ = std::make_unique<AnatomicalRuntime>(*bound_, rc);
    ControllerConfig cc;
    if (const Json* c = doc.find("controller")) {
        cc.adapt = c->bool_or("adapt", cc.adapt);
        cc.step_length = c->number_or("step_length", cc.step_length);
    }
    controller_ = std::make_unique<AdaptiveController>(*bound_, *runtime_, cc);
    dt_ = 1.0 / doc.number_or("fps", 60.0);
    frame_count_ = static_cast<std::size_t>(std::llround(doc.number_or("duration", 5.0) / dt_));
    if (const Json* ev = doc.find("events"))
        for (const Json& e : ev->items("events")) {
            Event out;
            out.t = e.at("t").as_number("event.t");
            out.label = e.string_or("label", "");
            out.body = e;
            events_.push_back(std::move(out));
        }
    std::stable_sort(events_.begin(), events_.end(), [](const Event& a, const Event& b) { return a.t < b.t; });
    last_pose_ = controller_->motor().joint_transforms();
}

void Scenario::advance() {
    if (done()) return;
    ScenarioFrame f;
    f.index = frame_;
    const double t = static_cast<double>(frame_) * dt_;
    for (Event& e : events_) {
        if (e.fired || e.t > t + 1e-9) continue;
        e.fired = true;
        std::string label = e.label;
        if (const Json* in = e.body.find("intent")) {
            Intent intent;
            const std::string kind = in->at("kind").as_string("intent.kind");
            if (kind == "walk") intent.kind = IntentKind::Walk;
            else if (kind == "reach") intent.kind = IntentKind::Reach;
            else if (kind == "stand") intent.kind = IntentKind::Stand;
            else throw JsonError("intent.kind '" + kind + "' is not stand, walk or reach");
            intent.speed_scale = in->number_or("speed", 1.0);
            intent.turn_rate = in->number_or("turn_rate", 0.0);
            intent.arm = in->string_or("arm", "");
            intent.payload = in->number_or("payload", 0.0);
            if (intent.kind == IntentKind::Reach) {
                // Reach targets are given relative to the current root.
                const Vec3 rel = vec3(in->at("target"), "intent.target");
                const MotorRoot& root = controller_->motor().root();
                intent.target = root.position + rotate(axis_angle({0, 1, 0}, root.yaw), rel);
                reach_target_ = intent.target;
            }
            controller_->set_intent(intent);
            if (label.empty()) label = "intent:" + kind;
        }
        if (const Json* dmg = e.body.find("damage")) {
            const bool passive = controller_->status().mode == ControlMode::Falling || controller_->status().mode == ControlMode::Down;
            if (!passive) last_pose_ = controller_->motor().joint_transforms();
            damage_results_.push_back(runtime_->apply_damage(make_damage(*dmg, *bound_, last_pose_)));
            if (label.empty()) label = "damage:" + dmg->at("type").as_string();
        }
        f.fired.push_back(label);
    }
    const double t0 = now_ms();
    controller_->update(dt_);
    const double t1 = now_ms();
    runtime_->step(dt_);
    const double t2 = now_ms();

    const ControllerStatus& st = controller_->status();
    const MotorSkeleton& m = controller_->motor();
    f.time = t + dt_;
    f.tick = runtime_->tick();
    f.mode = st.mode;
    f.stance = st.stance_chain;
    f.swing = st.swing_chain;
    f.reach = st.reach_chain;
    f.root = m.root().position;
    f.yaw = m.root().yaw;
    f.com = m.center_of_mass();
    f.balance_margin = st.balance_margin;
    f.height_ratio = st.root_height_ratio;
    f.speed = st.speed;
    f.distance = st.distance;
    f.stride_scale = st.stride_scale;
    f.reach_error = st.reach_error;
    f.replans = st.replans;
    f.dynamic_voxels = runtime_->body().dynamic_voxel_count();
    f.islands = runtime_->islands().size();
    for (const auto& r : runtime_->region_states()) f.attached_voxels += r.attached_voxels;
    f.control_ms = t1 - t0;
    f.physics_ms = t2 - t1;
    for (int d = 0; d < static_cast<int>(m.dof_count()); ++d) {
        const MotorDofState& s = m.dof(d);
        f.angle.push_back(s.angle);
        f.target.push_back(s.target);
        f.torque.push_back(s.torque);
        f.load.push_back(s.load);
        f.limit_positive.push_back(s.limit_positive);
        f.limit_negative.push_back(s.limit_negative);
    }
    for (const auto& c : controller_->capability().chains) {
        f.chain_support.push_back(c.support_capacity);
        f.chain_motor.push_back(c.motor_capacity);
    }
    frames_.push_back(std::move(f));
    ++frame_;
}

std::string Scenario::tsv(bool timing) const {
    const MotorSkeleton& m = controller_->motor();
    std::string out = "frame\ttime\ttick\tmode\tstance\tswing\treach\troot_x\troot_y\troot_z\tyaw\tcom_x\tcom_y\tcom_z\tbalance_margin\theight_ratio"
                      "\tspeed\tdistance\tstride_scale\treach_error\treplans\tattached_voxels\tdynamic_voxels\tislands";
    if (timing) out += "\tcontrol_ms\tphysics_ms";
    for (std::size_t c = 0; c < m.chain_count(); ++c)
        out += "\t" + m.chain_name(static_cast<int>(c)) + ".support\t" + m.chain_name(static_cast<int>(c)) + ".motor";
    for (int d = 0; d < static_cast<int>(m.dof_count()); ++d)
        for (const char* k : {"angle", "target", "torque", "load", "avail_pos", "avail_neg"}) out += "\t" + m.dof_name(d) + "." + k;
    out += "\tevents\n";
    char buf[96];
    auto num = [&](double v) { std::snprintf(buf, sizeof buf, "\t%.6g", v); out += buf; };
    auto chain = [&](int c) { return c >= 0 ? m.chain_name(c) : std::string("-"); };
    for (const ScenarioFrame& f : frames_) {
        std::snprintf(buf, sizeof buf, "%zu\t%.6f\t%llu\t", f.index, f.time, static_cast<unsigned long long>(f.tick));
        out += buf;
        out += control_mode_name(f.mode);
        out += "\t" + chain(f.stance) + "\t" + chain(f.swing) + "\t" + chain(f.reach);
        for (const double v : {f.root.x, f.root.y, f.root.z, f.yaw, f.com.x, f.com.y, f.com.z, f.balance_margin, f.height_ratio, f.speed,
                               f.distance, f.stride_scale, f.reach_error})
            num(v);
        std::snprintf(buf, sizeof buf, "\t%zu\t%zu\t%zu\t%zu", f.replans, f.attached_voxels, f.dynamic_voxels, f.islands);
        out += buf;
        if (timing) { num(f.control_ms); num(f.physics_ms); }
        for (std::size_t c = 0; c < f.chain_support.size(); ++c) { num(f.chain_support[c]); num(f.chain_motor[c]); }
        for (std::size_t d = 0; d < f.angle.size(); ++d)
            for (const double v : {f.angle[d], f.target[d], f.torque[d], f.load[d], f.limit_positive[d], f.limit_negative[d]}) num(v);
        out += "\t";
        for (std::size_t i = 0; i < f.fired.size(); ++i) out += (i ? "|" : "") + f.fired[i];
        out += "\n";
    }
    return out;
}

Json Scenario::summary() const {
    Json j = Json::object();
    const ControllerStatus& st = controller_->status();
    j.set("name", name_).set("frames", frames_.size()).set("dt", dt_)
        .set("voxels", runtime_->body().voxel_count()).set("voxel_size", runtime_->body().voxel_size())
        .set("binding_digest", hex64(bound_->report.digest))
        .set("final_mode", control_mode_name(st.mode)).set("final_reason", st.reason).set("action_result", st.action_result)
        .set("distance", st.distance).set("foot_slip_max", st.foot_slip).set("replans", st.replans)
        .set("state_digest", hex64(runtime_->state_digest())).set("topology_digest", hex64(runtime_->topology_digest()))
        .set("islands", runtime_->islands().size()).set("anatomy_events", runtime_->events().size());
    std::vector<double> c, p;
    for (const auto& f : frames_) { c.push_back(f.control_ms); p.push_back(f.physics_ms); }
    auto stat = [](std::vector<double> v, double q) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[std::min(v.size() - 1, static_cast<std::size_t>(q * static_cast<double>(v.size())))];
    };
    Json timing = Json::object();
    timing.set("control_ms_median", stat(c, 0.5)).set("control_ms_p95", stat(c, 0.95)).set("physics_ms_median", stat(p, 0.5)).set("physics_ms_p95", stat(p, 0.95));
    j.set("timing", timing);
    Json ev = Json::array();
    for (const auto& e : controller_->events()) {
        Json o = Json::object();
        o.set("time", e.time).set("tick", e.tick).set("kind", e.kind).set("detail", e.detail);
        ev.push(std::move(o));
    }
    j.set("controller_events", ev);
    Json dm = Json::array();
    for (const auto& r : damage_results_) {
        Json o = Json::object();
        o.set("command_id", r.command_id).set("bonds_parted", r.bonds_parted).set("bonds_damaged", r.bonds_damaged)
            .set("voxels_destroyed", r.voxels_destroyed).set("islands_created", r.islands_created).set("voxels_released", r.voxels_released);
        dm.push(std::move(o));
    }
    j.set("damage", dm);
    j.set("capability", controller_->capability().to_json());
    return j;
}

} // namespace sarx
