#pragma once

#include "gwts_math.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

enum class HumanBoneId : int32_t {
    PELVIS = 0,
    SPINE = 1,
    CHEST = 2,
    NECK = 3,
    HEAD = 4,
    CLAVICLE_L = 5,
    UPPER_ARM_L = 6,
    FOREARM_L = 7,
    HAND_L = 8,
    CLAVICLE_R = 9,
    UPPER_ARM_R = 10,
    FOREARM_R = 11,
    HAND_R = 12,
    THIGH_L = 13,
    SHIN_L = 14,
    FOOT_L = 15,
    THIGH_R = 16,
    SHIN_R = 17,
    FOOT_R = 18,
    TOE_L = 19,
    TOE_R = 20,
    UMBRELLA_PROP = 21,
    COUNT = 22
};

enum class CharacterAnimState : int32_t {
    IDLE = 0,
    WALK = 1,
    SPRINT = 2,
    STAIR_CLIMB = 3,
    SEATED_DRIVE = 4
};

struct HumanBonePoseOverride {
    float pelvisOffsetY = 0.0f;
    float spinePitchRad = 0.0f;
    float headYawRad = 0.0f;
    float headPitchRad = 0.0f;
    float hipLRad = 0.0f;
    float kneeLRad = 0.0f;
    float ankleLRad = 0.0f;
    float hipRRad = 0.0f;
    float kneeRRad = 0.0f;
    float ankleRRad = 0.0f;
    float shoulderPitchLRad = 0.0f;
    float shoulderRollLRad = 0.0f;
    float elbowLRad = 0.0f;
    float shoulderPitchRRad = 0.0f;
    float shoulderRollRRad = 0.0f;
    float elbowRRad = 0.0f;
    bool hasUmbrella = false;
};

struct SkinnedHumanVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b, meta;
    uint8_t joints[4];
    float weights[4];
    bool isHeadPart = false;
};

class CharacterSkinRig {
public:
    static constexpr int32_t kMaxPaletteBones = 32;
    static constexpr int32_t kActiveBoneCount = static_cast<int32_t>(HumanBoneId::COUNT);

    std::array<int32_t, kMaxPaletteBones> parentIndices{};
    std::array<Vec3f, kMaxPaletteBones> restLocalPos{};
    std::array<Vec3f, kMaxPaletteBones> restWorldPos{};
    std::array<std::array<float, 16>, kMaxPaletteBones> bonePaletteMatrices{};

    CharacterSkinRig();

    void initArchetype(int32_t outfitId, bool includeCap = true);

    void evaluateBonePalette(CharacterAnimState animState,
                             float gaitPhase01,
                             float moveSpeedMps,
                             const HumanBonePoseOverride* ikOverride = nullptr);

    void buildSkinnedRichMesh(bool hideHead, bool showUmbrella, RichMeshData& outMesh) const;

    const std::vector<SkinnedHumanVertex>& templateVertices() const { return verts_; }
    const std::vector<int32_t>& templateIndices() const { return indices_; }
    bool verifyBoneOrthonormality() const;

private:
    std::vector<SkinnedHumanVertex> verts_;
    std::vector<int32_t> indices_;

    void addLimbCapsuleBox(float minX, float minY, float minZ,
                           float maxX, float maxY, float maxZ,
                           float r, float g, float b, float meta,
                           uint8_t boneA, float weightA,
                           uint8_t boneB, float weightB,
                           bool isHeadPart);

    static void mulMat4(const float a[16], const float b[16], float out[16]);
    static void makeRotXYZ(float rx, float ry, float rz, float tx, float ty, float tz, float out[16]);
};

} // namespace gwts
