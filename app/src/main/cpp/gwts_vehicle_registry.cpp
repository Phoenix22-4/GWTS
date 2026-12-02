#include "gwts_vehicle_registry.hpp"
#include <cmath>

namespace gwts {

VehicleRegistry::VehicleRegistry() {
    initSpecs();
}

void VehicleRegistry::initSpecs() {
    auto addSpec = [&](TransportClass cls, const std::string& name, float wb, float tw, float l, float w, float h,
                       float m, float wr, int wc, float hitchZ, const float eye[3], const std::vector<std::string>& tags) {
        VehicleRigSpec s{};
        s.transportClass = cls;
        s.className = name;
        s.wheelBaseM = wb;
        s.trackWidthM = tw;
        s.lengthM = l;
        s.widthM = w;
        s.heightM = h;
        s.massKg = m;
        s.wheelRadiusM = wr;
        s.wheelCount = wc;
        s.hitchPinOffsetZ = hitchZ;
        s.cockpitEyePos[0] = eye[0]; s.cockpitEyePos[1] = eye[1]; s.cockpitEyePos[2] = eye[2];
        s.requiredPivotTags = tags;
        specs_[cls] = s;
    };

    const float truckEye[3] = {-0.65f, 2.75f, 1.45f};
    addSpec(TransportClass::SEMI_TRUCK, "Semi_Truck", 3.8f, 2.05f, 6.2f, 2.55f, 3.85f, 8500.0f, 0.51f, 6, -1.85f, truckEye,
            {"ch_body", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "door_fl", "door_fr", "wiper_l", "wiper_r", "steer_wheel", "cab_interior", "hitch_pin"});

    const float trailerEye[3] = {0.0f, 1.5f, 0.0f};
    addSpec(TransportClass::BOX_TRAILER, "Box_Trailer", 7.6f, 2.05f, 13.6f, 2.55f, 4.0f, 6500.0f, 0.49f, 6, 6.2f, trailerEye,
            {"ch_body", "wheel_rl", "wheel_rr", "door_rear", "king_pin"});

    const float vanEye[3] = {-0.55f, 1.85f, 1.1f};
    addSpec(TransportClass::DELIVERY_VAN, "Delivery_Van", 3.65f, 1.75f, 5.9f, 2.05f, 2.65f, 3200.0f, 0.38f, 4, 0.0f, vanEye,
            {"ch_body", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "door_fl", "door_fr", "door_rear", "steer_wheel"});

    const float minivanEye[3] = {-0.50f, 1.55f, 0.85f};
    addSpec(TransportClass::MINIVAN, "Minivan", 3.0f, 1.65f, 4.9f, 1.95f, 1.95f, 2200.0f, 0.34f, 4, 0.0f, minivanEye,
            {"ch_body", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "door_fl", "door_fr", "steer_wheel"});

    const float sedanEye[3] = {-0.42f, 1.15f, 0.25f};
    addSpec(TransportClass::EXECUTIVE_SEDAN, "Executive_Sedan", 2.95f, 1.62f, 4.95f, 1.88f, 1.45f, 1850.0f, 0.33f, 4, 0.0f, sedanEye,
            {"ch_body", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "door_fl", "door_fr", "steer_wheel"});

    const float busEye[3] = {-0.75f, 2.15f, 4.5f};
    addSpec(TransportClass::CITY_BUS, "City_Bus", 5.9f, 2.1f, 12.0f, 2.55f, 3.2f, 12500.0f, 0.48f, 6, 0.0f, busEye,
            {"ch_body", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "door_pass_front", "door_pass_mid", "steer_wheel"});

    const float motoEye[3] = {0.0f, 1.25f, -0.15f};
    addSpec(TransportClass::MOTORCYCLE, "Motorcycle", 1.55f, 0.65f, 2.25f, 0.95f, 1.35f, 280.0f, 0.32f, 2, 0.0f, motoEye,
            {"ch_body", "wheel_front", "wheel_rear", "steer_fork"});

    const float trainEye[3] = {-0.65f, 3.15f, 7.8f};
    addSpec(TransportClass::RAIL_TRAIN, "Rail_Locomotive", 11.2f, 1.435f, 19.5f, 3.0f, 4.25f, 84000.0f, 0.58f, 8, 0.0f, trainEye,
            {"ch_body", "bogie_front", "bogie_rear", "pantograph"});

    const float shipEye[3] = {0.0f, 18.5f, -12.0f};
    addSpec(TransportClass::FERRY_SHIP, "Ferry_Ship", 55.0f, 18.0f, 98.0f, 18.5f, 24.0f, 4500000.0f, 0.0f, 0, 0.0f, shipEye,
            {"ch_hull", "bridge_deck", "ramp_bow", "ramp_stern", "radar_mast"});

    const float humanEye[3] = {0.0f, 1.68f, 0.08f};
    addSpec(TransportClass::HUMAN_PEDESTRIAN, "Human_Pedestrian", 0.0f, 0.42f, 0.45f, 0.65f, 1.78f, 75.0f, 0.0f, 0, 0.0f, humanEye,
            {"pelvis", "spine", "neck", "head", "leg_l", "leg_r", "arm_l", "arm_r"});
}

const VehicleRigSpec& VehicleRegistry::getSpec(TransportClass cls) const {
    const auto it = specs_.find(cls);
    if (it != specs_.end()) return it->second;
    static const VehicleRigSpec def{};
    return def;
}

bool VehicleRegistry::validateRigContract(const GltfModel& model, TransportClass cls, std::vector<std::string>& outMissingTags) const {
    outMissingTags.clear();
    const auto& spec = getSpec(cls);
    for (const auto& tag : spec.requiredPivotTags) {
        if (model.findNode(tag) < 0) {
            outMissingTags.push_back(tag);
        }
    }
    return outMissingTags.empty();
}

void VehicleRegistry::generateParametricVehicleRig(TransportClass cls, GltfModel& outModel) const {
    outModel.clear();
    const auto& spec = getSpec(cls);

    // Root node
    GltfNode rootNode{};
    rootNode.name = spec.className;
    outModel.nodes.push_back(rootNode);
    outModel.rootNodes.push_back(0);
    outModel.nodeNameToIndex[rootNode.name] = 0;

    // Body / Hull / Pelvis root sub-node
    std::string bodyTag = "ch_body";
    if (cls == TransportClass::FERRY_SHIP) bodyTag = "ch_hull";
    else if (cls == TransportClass::HUMAN_PEDESTRIAN) bodyTag = "pelvis";

    GltfNode bodyNode{};
    bodyNode.name = bodyTag;
    bodyNode.translation[1] = spec.wheelRadiusM;
    bodyNode.parentIndex = 0;
    bodyNode.computeLocalMatrix();
    const int bodyIdx = static_cast<int>(outModel.nodes.size());
    outModel.nodes.push_back(bodyNode);
    outModel.nodes[0].children.push_back(bodyIdx);
    outModel.nodeNameToIndex[bodyNode.name] = bodyIdx;

    // Generate CAD-grade beveled geometry for the body (curved aerodynamic cab & chassis)
    GltfMesh bodyMesh{};
    bodyMesh.name = "mesh_" + spec.className + "_body";
    GltfPrimitive bodyPrim{};

    const float hw = spec.widthM * 0.5f;
    const float hl = spec.lengthM * 0.5f;
    const float hh = spec.heightM;

    // 8-corner beveled box representing the aerodynamic chassis and cab
    const float pts[8][3] = {
        {-hw, 0.2f, -hl}, {hw, 0.2f, -hl}, {hw, 0.2f, hl}, {-hw, 0.2f, hl},
        {-hw * 0.92f, hh, -hl * 0.85f}, {hw * 0.92f, hh, -hl * 0.85f},
        {hw * 0.92f, hh, hl * 0.65f}, {-hw * 0.92f, hh, hl * 0.65f}
    };
    for (int i = 0; i < 8; ++i) {
        GltfVertex v{};
        v.pos[0] = pts[i][0]; v.pos[1] = pts[i][1]; v.pos[2] = pts[i][2];
        v.norm[1] = (i >= 4) ? 0.9f : -0.9f;
        v.uv[0] = static_cast<float>(i % 2);
        v.uv[1] = static_cast<float>(i / 4);
        bodyPrim.vertices.push_back(v);
    }
    const uint32_t boxInds[36] = {
        0, 1, 2, 0, 2, 3,  4, 6, 5, 4, 7, 6,
        0, 4, 5, 0, 5, 1,  1, 5, 6, 1, 6, 2,
        2, 6, 7, 2, 7, 3,  3, 7, 4, 3, 4, 0
    };
    bodyPrim.indices.assign(boxInds, boxInds + 36);
    bodyPrim.computeBounds();
    bodyPrim.generateTangentsIfMissing();
    bodyMesh.primitives.push_back(bodyPrim);
    outModel.meshes.push_back(bodyMesh);
    outModel.nodes[bodyIdx].meshIndex = 0;

    // Add required tags (wheels, doors, wipers, steer wheel, hitch, bogies, ship deck, human limbs)
    const float wbHalf = spec.wheelBaseM * 0.5f;
    const float twHalf = spec.trackWidthM * 0.5f;
    const float wr = spec.wheelRadiusM;

    auto addTaggedChild = [&](const std::string& tag, float tx, float ty, float tz) {
        GltfNode child{};
        child.name = tag;
        child.parentIndex = bodyIdx;
        child.translation[0] = tx; child.translation[1] = ty; child.translation[2] = tz;
        child.computeLocalMatrix();
        const int childIdx = static_cast<int>(outModel.nodes.size());
        outModel.nodes.push_back(child);
        outModel.nodes[bodyIdx].children.push_back(childIdx);
        outModel.nodeNameToIndex[tag] = childIdx;
    };

    for (const auto& tag : spec.requiredPivotTags) {
        if (tag == "ch_body" || tag == "ch_hull" || tag == "pelvis") continue;

        if (tag == "wheel_fl") addTaggedChild(tag, -twHalf, 0.0f, wbHalf);
        else if (tag == "wheel_fr") addTaggedChild(tag, twHalf, 0.0f, wbHalf);
        else if (tag == "wheel_rl") addTaggedChild(tag, -twHalf, 0.0f, -wbHalf);
        else if (tag == "wheel_rr") addTaggedChild(tag, twHalf, 0.0f, -wbHalf);
        else if (tag == "wheel_front") addTaggedChild(tag, 0.0f, 0.0f, wbHalf);
        else if (tag == "wheel_rear") addTaggedChild(tag, 0.0f, 0.0f, -wbHalf);
        else if (tag == "steer_fork") addTaggedChild(tag, 0.0f, wr + 0.55f, wbHalf * 0.85f);
        else if (tag == "bogie_front") addTaggedChild(tag, 0.0f, 0.0f, wbHalf);
        else if (tag == "bogie_rear") addTaggedChild(tag, 0.0f, 0.0f, -wbHalf);
        else if (tag == "pantograph") addTaggedChild(tag, 0.0f, hh + 0.1f, -wbHalf * 0.5f);
        else if (tag == "door_fl") addTaggedChild(tag, -hw, wr + 0.4f, wbHalf * 0.5f);
        else if (tag == "door_fr") addTaggedChild(tag, hw, wr + 0.4f, wbHalf * 0.5f);
        else if (tag == "door_pass_front") addTaggedChild(tag, hw, wr + 0.35f, wbHalf * 0.8f);
        else if (tag == "door_pass_mid") addTaggedChild(tag, hw, wr + 0.35f, 0.0f);
        else if (tag == "door_rear") addTaggedChild(tag, 0.0f, wr + 0.5f, -hl);
        else if (tag == "wiper_l") addTaggedChild(tag, -0.45f, wr + 1.25f, wbHalf * 0.8f);
        else if (tag == "wiper_r") addTaggedChild(tag, 0.25f, wr + 1.25f, wbHalf * 0.8f);
        else if (tag == "steer_wheel") addTaggedChild(tag, -0.55f, wr + 1.1f, wbHalf * 0.6f);
        else if (tag == "cab_interior") addTaggedChild(tag, 0.0f, wr + 0.8f, wbHalf * 0.4f);
        else if (tag == "hitch_pin" || tag == "king_pin") addTaggedChild(tag, 0.0f, wr + 0.65f, spec.hitchPinOffsetZ);
        else if (tag == "bridge_deck") addTaggedChild(tag, 0.0f, hh * 0.72f, -hl * 0.25f);
        else if (tag == "ramp_bow") addTaggedChild(tag, 0.0f, 2.4f, hl);
        else if (tag == "ramp_stern") addTaggedChild(tag, 0.0f, 2.4f, -hl);
        else if (tag == "radar_mast") addTaggedChild(tag, 0.0f, hh, -hl * 0.2f);
        else if (tag == "spine") addTaggedChild(tag, 0.0f, 0.25f, 0.0f);
        else if (tag == "neck") addTaggedChild(tag, 0.0f, 0.55f, 0.0f);
        else if (tag == "head") addTaggedChild(tag, 0.0f, 0.72f, 0.0f);
        else if (tag == "leg_l") addTaggedChild(tag, -0.11f, 0.0f, 0.0f);
        else if (tag == "leg_r") addTaggedChild(tag, 0.11f, 0.0f, 0.0f);
        else if (tag == "arm_l") addTaggedChild(tag, -0.24f, 0.48f, 0.0f);
        else if (tag == "arm_r") addTaggedChild(tag, 0.24f, 0.48f, 0.0f);
        else addTaggedChild(tag, 0.0f, wr, 0.0f);
    }

    outModel.updateWorldTransforms();
}

} // namespace gwts
