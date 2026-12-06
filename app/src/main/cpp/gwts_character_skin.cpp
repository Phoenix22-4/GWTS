#include "gwts_character_skin.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace gwts {

CharacterSkinRig::CharacterSkinRig() {
    parentIndices.fill(-1);
    for (auto& m : bonePaletteMatrices) Mat4f::setIdentity(m.data());

    auto setBone = [&](HumanBoneId id, HumanBoneId parent, float lx, float ly, float lz) {
        const int idx = static_cast<int>(id);
        parentIndices[idx] = (id == HumanBoneId::PELVIS) ? -1 : static_cast<int>(parent);
        restLocalPos[idx] = {lx, ly, lz};
    };

    setBone(HumanBoneId::PELVIS, HumanBoneId::PELVIS, 0.0f, 0.90f, 0.0f);
    setBone(HumanBoneId::SPINE, HumanBoneId::PELVIS, 0.0f, 0.16f, 0.0f);
    setBone(HumanBoneId::CHEST, HumanBoneId::SPINE, 0.0f, 0.24f, 0.0f);
    setBone(HumanBoneId::NECK, HumanBoneId::CHEST, 0.0f, 0.17f, 0.0f);
    setBone(HumanBoneId::HEAD, HumanBoneId::NECK, 0.0f, 0.09f, 0.0f);

    setBone(HumanBoneId::CLAVICLE_L, HumanBoneId::CHEST, 0.0f, 0.13f, -0.10f);
    setBone(HumanBoneId::UPPER_ARM_L, HumanBoneId::CLAVICLE_L, 0.0f, -0.02f, -0.14f);
    setBone(HumanBoneId::FOREARM_L, HumanBoneId::UPPER_ARM_L, 0.0f, -0.28f, 0.0f);
    setBone(HumanBoneId::HAND_L, HumanBoneId::FOREARM_L, 0.0f, -0.25f, 0.0f);

    setBone(HumanBoneId::CLAVICLE_R, HumanBoneId::CHEST, 0.0f, 0.13f, 0.10f);
    setBone(HumanBoneId::UPPER_ARM_R, HumanBoneId::CLAVICLE_R, 0.0f, -0.02f, 0.14f);
    setBone(HumanBoneId::FOREARM_R, HumanBoneId::UPPER_ARM_R, 0.0f, -0.28f, 0.0f);
    setBone(HumanBoneId::HAND_R, HumanBoneId::FOREARM_R, 0.0f, -0.25f, 0.0f);

    setBone(HumanBoneId::THIGH_L, HumanBoneId::PELVIS, 0.0f, -0.04f, -0.10f);
    setBone(HumanBoneId::SHIN_L, HumanBoneId::THIGH_L, 0.0f, -0.43f, 0.0f);
    setBone(HumanBoneId::FOOT_L, HumanBoneId::SHIN_L, 0.0f, -0.42f, 0.0f);
    setBone(HumanBoneId::TOE_L, HumanBoneId::FOOT_L, 0.11f, -0.01f, 0.0f);

    setBone(HumanBoneId::THIGH_R, HumanBoneId::PELVIS, 0.0f, -0.04f, 0.10f);
    setBone(HumanBoneId::SHIN_R, HumanBoneId::THIGH_R, 0.0f, -0.43f, 0.0f);
    setBone(HumanBoneId::FOOT_R, HumanBoneId::SHIN_R, 0.0f, -0.42f, 0.0f);
    setBone(HumanBoneId::TOE_R, HumanBoneId::FOOT_R, 0.11f, -0.01f, 0.0f);

    setBone(HumanBoneId::UMBRELLA_PROP, HumanBoneId::HAND_R, 0.04f, 0.02f, 0.0f);

    for (int i = 0; i < kActiveBoneCount; ++i) {
        if (parentIndices[i] < 0) {
            restWorldPos[i] = restLocalPos[i];
        } else {
            const Vec3f& pw = restWorldPos[parentIndices[i]];
            restWorldPos[i] = {pw.x + restLocalPos[i].x, pw.y + restLocalPos[i].y, pw.z + restLocalPos[i].z};
        }
    }

    initArchetype(0, true);
}

void CharacterSkinRig::addLimbCapsuleBox(float minX, float minY, float minZ,
                                         float maxX, float maxY, float maxZ,
                                         float r, float g, float b, float meta,
                                         uint8_t boneA, float weightA,
                                         uint8_t boneB, float weightB,
                                         bool isHeadPart) {
    struct Face {
        float nx, ny, nz;
        float p[4][3];
    };
    const Face faces[6] = {
        { 1, 0, 0, {{maxX, minY, minZ}, {maxX, maxY, minZ}, {maxX, maxY, maxZ}, {maxX, minY, maxZ}}},
        {-1, 0, 0, {{minX, minY, maxZ}, {minX, maxY, maxZ}, {minX, maxY, minZ}, {minX, minY, minZ}}},
        { 0, 1, 0, {{minX, maxY, minZ}, {minX, maxY, maxZ}, {maxX, maxY, maxZ}, {maxX, maxY, minZ}}},
        { 0,-1, 0, {{minX, minY, maxZ}, {minX, minY, minZ}, {maxX, minY, minZ}, {maxX, minY, maxZ}}},
        { 0, 0, 1, {{minX, minY, maxZ}, {maxX, minY, maxZ}, {maxX, maxY, maxZ}, {minX, maxY, maxZ}}},
        { 0, 0,-1, {{maxX, minY, minZ}, {minX, minY, minZ}, {minX, maxY, minZ}, {maxX, maxY, minZ}}}
    };

    const float wSum = std::max(1e-4f, weightA + weightB);
    const float wa = weightA / wSum;
    const float wb = weightB / wSum;

    for (const auto& f : faces) {
        const int32_t baseIdx = static_cast<int32_t>(verts_.size());
        for (int k = 0; k < 4; ++k) {
            SkinnedHumanVertex v{};
            v.px = f.p[k][0];
            v.py = f.p[k][1];
            v.pz = f.p[k][2];
            v.nx = f.nx;
            v.ny = f.ny;
            v.nz = f.nz;
            v.r = r;
            v.g = g;
            v.b = b;
            v.meta = meta;
            v.joints[0] = boneA;
            v.joints[1] = boneB;
            v.joints[2] = 0;
            v.joints[3] = 0;
            v.weights[0] = wa;
            v.weights[1] = wb;
            v.weights[2] = 0.0f;
            v.weights[3] = 0.0f;
            v.isHeadPart = isHeadPart;
            verts_.push_back(v);
        }
        indices_.push_back(baseIdx + 0);
        indices_.push_back(baseIdx + 1);
        indices_.push_back(baseIdx + 2);
        indices_.push_back(baseIdx + 0);
        indices_.push_back(baseIdx + 2);
        indices_.push_back(baseIdx + 3);
    }
}

void CharacterSkinRig::initArchetype(int32_t outfitId, bool includeCap) {
    verts_.clear();
    indices_.clear();

    struct Palette { float jr, jg, jb, vr, vg, vb, pr, pg, pb; };
    static const Palette kOutfits[6] = {
        {0.12f, 0.20f, 0.34f, 0.96f, 0.56f, 0.10f, 0.14f, 0.24f, 0.44f}, // 0: Driver Hi-Vis Orange + Navy
        {0.18f, 0.22f, 0.28f, 0.86f, 0.88f, 0.14f, 0.16f, 0.18f, 0.22f}, // 1: Dockworker Neon Yellow
        {0.22f, 0.26f, 0.34f, 0.22f, 0.26f, 0.34f, 0.15f, 0.18f, 0.24f}, // 2: Commuter Charcoal Coat
        {0.58f, 0.24f, 0.22f, 0.58f, 0.24f, 0.22f, 0.14f, 0.22f, 0.36f}, // 3: Burgundy Jacket + Denim
        {0.16f, 0.40f, 0.36f, 0.16f, 0.40f, 0.36f, 0.24f, 0.22f, 0.20f}, // 4: Teal Parka + Chinos
        {0.34f, 0.32f, 0.28f, 0.14f, 0.36f, 0.70f, 0.16f, 0.24f, 0.38f}  // 5: Blue Logistics Polo
    };
    const Palette& p = kOutfits[std::abs(outfitId) % 6];

    // Pelvis & Spine & Chest (y = 0.84 .. 1.44)
    addLimbCapsuleBox(-0.11f, 0.84f, -0.18f, 0.11f, 1.00f, 0.18f, p.pr, p.pg, p.pb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::PELVIS), 0.85f, static_cast<uint8_t>(HumanBoneId::SPINE), 0.15f, false);
    addLimbCapsuleBox(-0.12f, 1.00f, -0.19f, 0.12f, 1.24f, 0.19f, p.vr, p.vg, p.vb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::SPINE), 0.70f, static_cast<uint8_t>(HumanBoneId::CHEST), 0.30f, false);
    addLimbCapsuleBox(-0.13f, 1.24f, -0.22f, 0.13f, 1.45f, 0.22f, p.vr, p.vg, p.vb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::CHEST), 0.85f, static_cast<uint8_t>(HumanBoneId::SPINE), 0.15f, false);
    if (outfitId % 6 == 0 || outfitId % 6 == 1) {
        addLimbCapsuleBox(-0.135f, 1.07f, -0.20f, 0.135f, 1.13f, 0.20f, 0.92f, 0.96f, 0.98f, 0.0f,
                          static_cast<uint8_t>(HumanBoneId::SPINE), 0.5f, static_cast<uint8_t>(HumanBoneId::CHEST), 0.5f, false);
    }

    // Neck & Head + Optional Eurotrans Cap (marked isHeadPart for clean 1st-person culling)
    addLimbCapsuleBox(-0.055f, 1.45f, -0.055f, 0.055f, 1.54f, 0.055f, 0.84f, 0.65f, 0.51f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::NECK), 0.80f, static_cast<uint8_t>(HumanBoneId::CHEST), 0.20f, true);
    addLimbCapsuleBox(-0.095f, 1.54f, -0.095f, 0.105f, 1.72f, 0.095f, 0.88f, 0.70f, 0.56f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::HEAD), 0.90f, static_cast<uint8_t>(HumanBoneId::NECK), 0.10f, true);
    if (includeCap) {
        addLimbCapsuleBox(-0.105f, 1.69f, -0.105f, 0.115f, 1.78f, 0.105f, 0.14f, 0.44f, 0.82f, 0.0f,
                          static_cast<uint8_t>(HumanBoneId::HEAD), 1.0f, 0, 0.0f, true);
        addLimbCapsuleBox( 0.105f, 1.68f, -0.09f,  0.20f,  1.71f, 0.09f,  0.12f, 0.36f, 0.70f, 0.0f,
                          static_cast<uint8_t>(HumanBoneId::HEAD), 1.0f, 0, 0.0f, true);
    } else {
        addLimbCapsuleBox(-0.10f, 1.68f, -0.10f, 0.105f, 1.76f, 0.10f, 0.18f, 0.14f, 0.11f, 0.0f,
                          static_cast<uint8_t>(HumanBoneId::HEAD), 1.0f, 0, 0.0f, true);
    }

    // Left Arm (UpperArmL -> ForearmL -> HandL)
    addLimbCapsuleBox(-0.055f, 1.15f, -0.295f, 0.055f, 1.43f, -0.195f, p.jr, p.jg, p.jb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::UPPER_ARM_L), 0.85f, static_cast<uint8_t>(HumanBoneId::CHEST), 0.15f, false);
    addLimbCapsuleBox(-0.048f, 0.90f, -0.290f, 0.048f, 1.15f, -0.200f, p.jr, p.jg, p.jb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::FOREARM_L), 0.85f, static_cast<uint8_t>(HumanBoneId::UPPER_ARM_L), 0.15f, false);
    addLimbCapsuleBox(-0.042f, 0.81f, -0.280f, 0.052f, 0.90f, -0.208f, 0.86f, 0.68f, 0.54f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::HAND_L), 0.90f, static_cast<uint8_t>(HumanBoneId::FOREARM_L), 0.10f, false);

    // Right Arm (UpperArmR -> ForearmR -> HandR)
    addLimbCapsuleBox(-0.055f, 1.15f, 0.195f, 0.055f, 1.43f, 0.295f, p.jr, p.jg, p.jb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::UPPER_ARM_R), 0.85f, static_cast<uint8_t>(HumanBoneId::CHEST), 0.15f, false);
    addLimbCapsuleBox(-0.048f, 0.90f, 0.200f, 0.048f, 1.15f, 0.290f, p.jr, p.jg, p.jb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::FOREARM_R), 0.85f, static_cast<uint8_t>(HumanBoneId::UPPER_ARM_R), 0.15f, false);
    addLimbCapsuleBox(-0.042f, 0.81f, 0.208f, 0.052f, 0.90f, 0.280f, 0.86f, 0.68f, 0.54f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::HAND_R), 0.90f, static_cast<uint8_t>(HumanBoneId::FOREARM_R), 0.10f, false);

    // Left Leg (ThighL -> ShinL -> Boot/FootL)
    addLimbCapsuleBox(-0.075f, 0.45f, -0.175f, 0.075f, 0.86f, -0.025f, p.pr, p.pg, p.pb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::THIGH_L), 0.85f, static_cast<uint8_t>(HumanBoneId::PELVIS), 0.15f, false);
    addLimbCapsuleBox(-0.062f, 0.085f, -0.160f, 0.062f, 0.45f, -0.040f, p.pr, p.pg, p.pb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::SHIN_L), 0.85f, static_cast<uint8_t>(HumanBoneId::THIGH_L), 0.15f, false);
    addLimbCapsuleBox(-0.075f, 0.00f, -0.165f, 0.175f, 0.085f, -0.035f, 0.11f, 0.10f, 0.09f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::FOOT_L), 0.92f, static_cast<uint8_t>(HumanBoneId::SHIN_L), 0.08f, false);

    // Right Leg (ThighR -> ShinR -> Boot/FootR)
    addLimbCapsuleBox(-0.075f, 0.45f, 0.025f, 0.075f, 0.86f, 0.175f, p.pr, p.pg, p.pb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::THIGH_R), 0.85f, static_cast<uint8_t>(HumanBoneId::PELVIS), 0.15f, false);
    addLimbCapsuleBox(-0.062f, 0.085f, 0.040f, 0.062f, 0.45f, 0.160f, p.pr, p.pg, p.pb, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::SHIN_R), 0.85f, static_cast<uint8_t>(HumanBoneId::THIGH_R), 0.15f, false);
    addLimbCapsuleBox(-0.075f, 0.00f, 0.035f, 0.175f, 0.085f, 0.165f, 0.11f, 0.10f, 0.09f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::FOOT_R), 0.92f, static_cast<uint8_t>(HumanBoneId::SHIN_R), 0.08f, false);

    // Optional Rain Umbrella attached to UMBRELLA_PROP (socketed cleanly on right hand)
    addLimbCapsuleBox(-0.02f, 0.84f, 0.22f, 0.02f, 1.58f, 0.26f, 0.18f, 0.20f, 0.24f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::UMBRELLA_PROP), 1.0f, 0, 0.0f, false);
    addLimbCapsuleBox(-0.44f, 1.56f, -0.20f, 0.44f, 1.65f, 0.68f, 0.14f, 0.36f, 0.68f, 0.0f,
                      static_cast<uint8_t>(HumanBoneId::UMBRELLA_PROP), 1.0f, 0, 0.0f, false);
}

void CharacterSkinRig::mulMat4(const float a[16], const float b[16], float out[16]) {
    float r[16]{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            r[col * 4 + row] =
                a[0 * 4 + row] * b[col * 4 + 0] +
                a[1 * 4 + row] * b[col * 4 + 1] +
                a[2 * 4 + row] * b[col * 4 + 2] +
                a[3 * 4 + row] * b[col * 4 + 3];
        }
    }
    std::memcpy(out, r, sizeof(r));
}

void CharacterSkinRig::makeRotXYZ(float rx, float ry, float rz, float tx, float ty, float tz, float out[16]) {
    const float cx = std::cos(rx), sx = std::sin(rx);
    const float cy = std::cos(ry), sy = std::sin(ry);
    const float cz = std::cos(rz), sz = std::sin(rz);

    // Column-major Rz * Ry * Rx
    out[0]  = cy * cz;
    out[1]  = cy * sz;
    out[2]  = -sy;
    out[3]  = 0.0f;

    out[4]  = sx * sy * cz - cx * sz;
    out[5]  = sx * sy * sz + cx * cz;
    out[6]  = sx * cy;
    out[7]  = 0.0f;

    out[8]  = cx * sy * cz + sx * sz;
    out[9]  = cx * sy * sz - sx * cz;
    out[10] = cx * cy;
    out[11] = 0.0f;

    out[12] = tx;
    out[13] = ty;
    out[14] = tz;
    out[15] = 1.0f;
}

void CharacterSkinRig::evaluateBonePalette(CharacterAnimState animState,
                                           float gaitPhase01,
                                           float moveSpeedMps,
                                           const HumanBonePoseOverride* ikOverride) {
    std::array<std::array<float, 16>, kMaxPaletteBones> localM{};
    std::array<std::array<float, 16>, kMaxPaletteBones> worldM{};

    const float ph = gaitPhase01 * 6.283185307f;
    float strideAmp = 0.0f;
    float kneeBendAmp = 0.08f;
    float armSwingAmp = 0.0f;
    float bobY = 0.0f;
    float leanPitch = 0.0f;

    switch (animState) {
        case CharacterAnimState::WALK:
            strideAmp = 0.42f * std::clamp(moveSpeedMps / 1.6f, 0.25f, 1.15f);
            kneeBendAmp = 0.55f;
            armSwingAmp = strideAmp * 0.78f;
            bobY = std::abs(std::sin(ph)) * 0.032f;
            leanPitch = 0.05f;
            break;
        case CharacterAnimState::SPRINT:
            strideAmp = 0.72f * std::clamp(moveSpeedMps / 5.2f, 0.65f, 1.15f);
            kneeBendAmp = 0.92f;
            armSwingAmp = strideAmp * 0.95f;
            bobY = std::abs(std::sin(ph)) * 0.055f;
            leanPitch = 0.16f;
            break;
        case CharacterAnimState::STAIR_CLIMB:
            strideAmp = 0.52f;
            kneeBendAmp = 1.05f;
            armSwingAmp = 0.48f;
            bobY = 0.04f * std::abs(std::sin(ph));
            leanPitch = 0.18f;
            break;
        case CharacterAnimState::SEATED_DRIVE:
            strideAmp = 0.0f;
            kneeBendAmp = 0.0f;
            armSwingAmp = 0.0f;
            bobY = -0.34f;
            leanPitch = 0.06f;
            break;
        case CharacterAnimState::IDLE:
        default:
            bobY = 0.005f * std::sin(ph * 0.5f);
            break;
    }

    float hipL = -std::sin(ph) * strideAmp;
    float kneeL = std::max(0.0f, std::cos(ph)) * kneeBendAmp;
    float ankleL = -kneeL * 0.35f;

    float hipR = std::sin(ph) * strideAmp;
    float kneeR = std::max(0.0f, -std::cos(ph)) * kneeBendAmp;
    float ankleR = -kneeR * 0.35f;

    float shPitchL = std::sin(ph) * armSwingAmp;
    float shRollL = 0.0f;
    float elbowL = (animState == CharacterAnimState::SPRINT) ? -1.15f : -0.25f - 0.18f * std::max(0.0f, std::sin(ph));
    float shPitchR = -std::sin(ph) * armSwingAmp;
    float shRollR = 0.0f;
    float elbowR = (animState == CharacterAnimState::SPRINT) ? -1.15f : -0.25f - 0.18f * std::max(0.0f, -std::sin(ph));

    float spinePitch = leanPitch;
    float headYaw = 0.0f;
    float headPitch = 0.0f;
    float pelvisShiftY = bobY;

    if (animState == CharacterAnimState::SEATED_DRIVE) {
        hipL = 1.28f; kneeL = -1.25f; ankleL = 0.15f;
        hipR = 1.28f; kneeR = -1.25f; ankleR = 0.15f;
        shPitchL = 0.92f; elbowL = -0.58f;
        shPitchR = 0.92f; elbowR = -0.58f;
    }

    if (ikOverride != nullptr) {
        pelvisShiftY += ikOverride->pelvisOffsetY;
        spinePitch += ikOverride->spinePitchRad;
        headYaw += ikOverride->headYawRad;
        headPitch += ikOverride->headPitchRad;
        if (std::abs(ikOverride->hipLRad) > 1e-4f || std::abs(ikOverride->kneeLRad) > 1e-4f) {
            hipL = ikOverride->hipLRad;
            kneeL = ikOverride->kneeLRad;
            ankleL = ikOverride->ankleLRad;
        }
        if (std::abs(ikOverride->hipRRad) > 1e-4f || std::abs(ikOverride->kneeRRad) > 1e-4f) {
            hipR = ikOverride->hipRRad;
            kneeR = ikOverride->kneeRRad;
            ankleR = ikOverride->ankleRRad;
        }
        if (std::abs(ikOverride->shoulderPitchLRad) > 1e-4f || std::abs(ikOverride->elbowLRad) > 1e-4f) {
            shPitchL = ikOverride->shoulderPitchLRad;
            shRollL = ikOverride->shoulderRollLRad;
            elbowL = ikOverride->elbowLRad;
        }
        if (std::abs(ikOverride->shoulderPitchRRad) > 1e-4f || std::abs(ikOverride->elbowRRad) > 1e-4f) {
            shPitchR = ikOverride->shoulderPitchRRad;
            shRollR = ikOverride->shoulderRollRRad;
            elbowR = ikOverride->elbowRRad;
        }
        if (ikOverride->hasUmbrella) {
            shPitchR = 0.88f;
            elbowR = -0.82f;
        }
    }

    for (int i = 0; i < kMaxPaletteBones; ++i) {
        Mat4f::setIdentity(localM[i].data());
        Mat4f::setIdentity(worldM[i].data());
        Mat4f::setIdentity(bonePaletteMatrices[i].data());
    }

    for (int i = 0; i < kActiveBoneCount; ++i) {
        float rx = 0.0f, ry = 0.0f, rz = 0.0f;
        float tx = restLocalPos[i].x;
        float ty = restLocalPos[i].y;
        float tz = restLocalPos[i].z;

        // Character faces +X, right arm is +Z, left arm is -Z -> Z rotation pitches forward/backward (+Z bends forward)
        switch (static_cast<HumanBoneId>(i)) {
            case HumanBoneId::PELVIS:      ty += pelvisShiftY; break;
            case HumanBoneId::SPINE:       rz = -spinePitch * 0.5f; break;
            case HumanBoneId::CHEST:       rz = -spinePitch * 0.5f; break;
            case HumanBoneId::HEAD:        ry = headYaw; rz = -headPitch; break;
            case HumanBoneId::UPPER_ARM_L: rx = shRollL; rz = shPitchL; break;
            case HumanBoneId::FOREARM_L:   rz = -elbowL; break;
            case HumanBoneId::UPPER_ARM_R: rx = shRollR; rz = shPitchR; break;
            case HumanBoneId::FOREARM_R:   rz = -elbowR; break;
            case HumanBoneId::THIGH_L:     rz = hipL; break;
            case HumanBoneId::SHIN_L:      rz = -kneeL; break;
            case HumanBoneId::FOOT_L:      rz = ankleL; break;
            case HumanBoneId::THIGH_R:     rz = hipR; break;
            case HumanBoneId::SHIN_R:      rz = -kneeR; break;
            case HumanBoneId::FOOT_R:      rz = ankleR; break;
            case HumanBoneId::UMBRELLA_PROP: rz = -0.25f; break;
            default: break;
        }
        makeRotXYZ(rx, ry, rz, tx, ty, tz, localM[i].data());

        const int p = parentIndices[i];
        if (p < 0) {
            std::memcpy(worldM[i].data(), localM[i].data(), 16 * sizeof(float));
        } else {
            mulMat4(worldM[p].data(), localM[i].data(), worldM[i].data());
        }

        // Skin matrix = worldM[i] * inverse(restWorldTransform[i])
        float invBind[16];
        Mat4f::setIdentity(invBind);
        invBind[12] = -restWorldPos[i].x;
        invBind[13] = -restWorldPos[i].y;
        invBind[14] = -restWorldPos[i].z;
        mulMat4(worldM[i].data(), invBind, bonePaletteMatrices[i].data());
    }
}

void CharacterSkinRig::buildSkinnedRichMesh(bool hideHead, bool showUmbrella, RichMeshData& outMesh) const {
    outMesh.vertices10.clear();
    outMesh.indices.clear();
    outMesh.vertices10.reserve(verts_.size() * 10);
    outMesh.indices.reserve(indices_.size());

    const size_t triVerts = verts_.size();
    std::vector<int32_t> remap(triVerts, -1);

    for (size_t i = 0; i < triVerts; ++i) {
        const SkinnedHumanVertex& v = verts_[i];
        if (hideHead && v.isHeadPart) continue;
        if (!showUmbrella && v.joints[0] == static_cast<uint8_t>(HumanBoneId::UMBRELLA_PROP)) continue;

        float sx = 0.0f, sy = 0.0f, sz = 0.0f;
        float snx = 0.0f, sny = 0.0f, snz = 0.0f;
        for (int k = 0; k < 2; ++k) {
            const float w = v.weights[k];
            if (w <= 1e-5f) continue;
            const float* m = bonePaletteMatrices[v.joints[k] % kMaxPaletteBones].data();
            sx += w * (m[0] * v.px + m[4] * v.py + m[8]  * v.pz + m[12]);
            sy += w * (m[1] * v.px + m[5] * v.py + m[9]  * v.pz + m[13]);
            sz += w * (m[2] * v.px + m[6] * v.py + m[10] * v.pz + m[14]);

            snx += w * (m[0] * v.nx + m[4] * v.ny + m[8]  * v.nz);
            sny += w * (m[1] * v.nx + m[5] * v.ny + m[9]  * v.nz);
            snz += w * (m[2] * v.nx + m[6] * v.ny + m[10] * v.nz);
        }
        const float nLen = std::sqrt(snx * snx + sny * sny + snz * snz);
        if (nLen > 1e-5f) {
            snx /= nLen; sny /= nLen; snz /= nLen;
        } else {
            sny = 1.0f;
        }

        remap[i] = static_cast<int32_t>(outMesh.vertices10.size() / 10);
        outMesh.vertices10.push_back(sx);
        outMesh.vertices10.push_back(sy);
        outMesh.vertices10.push_back(sz);
        outMesh.vertices10.push_back(snx);
        outMesh.vertices10.push_back(sny);
        outMesh.vertices10.push_back(snz);
        outMesh.vertices10.push_back(v.r);
        outMesh.vertices10.push_back(v.g);
        outMesh.vertices10.push_back(v.b);
        outMesh.vertices10.push_back(v.meta);
    }

    for (size_t i = 0; i + 2 < indices_.size(); i += 3) {
        const int32_t a = remap[indices_[i + 0]];
        const int32_t b = remap[indices_[i + 1]];
        const int32_t c = remap[indices_[i + 2]];
        if (a >= 0 && b >= 0 && c >= 0) {
            outMesh.indices.push_back(a);
            outMesh.indices.push_back(b);
            outMesh.indices.push_back(c);
        }
    }

    outMesh.vertexCount = static_cast<int32_t>(outMesh.vertices10.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(outMesh.indices.size());
}

bool CharacterSkinRig::verifyBoneOrthonormality() const {
    for (int i = 0; i < kActiveBoneCount; ++i) {
        const float* m = bonePaletteMatrices[i].data();
        for (int j = 0; j < 16; ++j) {
            if (!std::isfinite(m[j])) return false;
        }
        const float l0 = std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
        const float l1 = std::sqrt(m[4] * m[4] + m[5] * m[5] + m[6] * m[6]);
        const float l2 = std::sqrt(m[8] * m[8] + m[9] * m[9] + m[10] * m[10]);
        if (std::abs(l0 - 1.0f) > 0.02f || std::abs(l1 - 1.0f) > 0.02f || std::abs(l2 - 1.0f) > 0.02f) {
            return false;
        }
    }
    return true;
}

} // namespace gwts
