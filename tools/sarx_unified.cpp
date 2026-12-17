// sarx_unified: the single SARX-1..4 runtime executable.
//   sarx_unified joints  <schema.json>            list rig joints (rest world)
#include "sarx/rig_binding.hpp"

#include <cstdio>
#include <exception>
#include <string>
#include <vector>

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

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        if (args.size() >= 2 && args[0] == "joints") return cmd_joints(args[1]);
        if (args.size() >= 2 && args[0] == "import") return cmd_import(args[1], args.size() >= 3 ? std::stod(args[2]) : 0.0);
        std::fprintf(stderr, "usage: sarx_unified joints <schema.json>\n");
        return 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "sarx_unified: %s\n", e.what());
        return 1;
    }
}
