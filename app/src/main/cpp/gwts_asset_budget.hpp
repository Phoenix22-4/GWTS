#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace gwts {

struct CellAssetBudget {
    int cellX = 0;
    int cellZ = 0;
    size_t meshletBytes = 0;
    size_t ktx2VramBytes = 0;
    int drawCallCount = 0;
    int physicsColliderCount = 0;
};

class AssetBudgetValidator {
public:
    static constexpr size_t kMaxNeighborhoodVramBytes = 280 * 1024 * 1024; // 280 MB
    static constexpr int kMaxNeighborhoodDrawCalls = 400;

    static AssetBudgetValidator& instance() {
        static AssetBudgetValidator v;
        return v;
    }

    void recordCellBudget(int cx, int cz, size_t meshBytes, size_t vramBytes, int drawCalls, int colliders);
    bool validateNeighborhood(int centerCx, int centerCz, size_t& outVram, int& outDrawCalls) const;
    std::string generateAuditReportJson() const;

private:
    std::unordered_map<int64_t, CellAssetBudget> cellBudgets_;
    int64_t cellKey(int cx, int cz) const { return (static_cast<int64_t>(cx) << 32) | (static_cast<int64_t>(cz) & 0xFFFFFFFF); }
};

} // namespace gwts
