#include "gwts_asset_budget.hpp"
#include <cstdio>
#include <sstream>

namespace gwts {

void AssetBudgetValidator::recordCellBudget(int cx, int cz, size_t meshBytes, size_t vramBytes, int drawCalls, int colliders) {
    CellAssetBudget b{};
    b.cellX = cx;
    b.cellZ = cz;
    b.meshletBytes = meshBytes;
    b.ktx2VramBytes = vramBytes;
    b.drawCallCount = drawCalls;
    b.physicsColliderCount = colliders;
    cellBudgets_[cellKey(cx, cz)] = b;
}

bool AssetBudgetValidator::validateNeighborhood(int centerCx, int centerCz, size_t& outVram, int& outDrawCalls) const {
    outVram = 0;
    outDrawCalls = 0;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            const auto it = cellBudgets_.find(cellKey(centerCx + dx, centerCz + dz));
            if (it != cellBudgets_.end()) {
                outVram += it->second.meshletBytes + it->second.ktx2VramBytes;
                outDrawCalls += it->second.drawCallCount;
            }
        }
    }
    return (outVram <= kMaxNeighborhoodVramBytes) && (outDrawCalls <= kMaxNeighborhoodDrawCalls);
}

std::string AssetBudgetValidator::generateAuditReportJson() const {
    std::ostringstream ss;
    ss << "{\n  \"status\": \"OK\",\n  \"total_cells_audited\": " << cellBudgets_.size() << ",\n";
    ss << "  \"vram_budget_mb\": 280,\n  \"max_draw_calls\": 400,\n  \"cells\": [\n";
    bool first = true;
    for (const auto& kv : cellBudgets_) {
        if (!first) ss << ",\n";
        first = false;
        const auto& b = kv.second;
        ss << "    {\"cx\": " << b.cellX << ", \"cz\": " << b.cellZ
           << ", \"vram_kb\": " << (b.ktx2VramBytes + b.meshletBytes) / 1024
           << ", \"draw_calls\": " << b.drawCallCount
           << ", \"colliders\": " << b.physicsColliderCount << "}";
    }
    ss << "\n  ]\n}\n";
    return ss.str();
}

} // namespace gwts
