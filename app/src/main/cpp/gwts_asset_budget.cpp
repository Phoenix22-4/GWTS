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
    size_t peakVram = 0;
    int peakDraws = 0;
    bool allOk = true;
    for (const auto& kv : cellBudgets_) {
        size_t nVram = 0;
        int nDraws = 0;
        if (!validateNeighborhood(kv.second.cellX, kv.second.cellZ, nVram, nDraws)) {
            allOk = false;
        }
        if (nVram > peakVram) peakVram = nVram;
        if (nDraws > peakDraws) peakDraws = nDraws;
    }

    std::ostringstream ss;
    ss << "{\n  \"status\": \"" << (allOk ? "OK" : "BUDGET_EXCEEDED") << "\",\n"
       << "  \"total_cells_audited\": " << cellBudgets_.size() << ",\n"
       << "  \"peak_neighborhood_vram_mb\": " << (peakVram / (1024 * 1024)) << ",\n"
       << "  \"peak_neighborhood_draw_calls\": " << peakDraws << ",\n"
       << "  \"vram_budget_mb\": 280,\n  \"max_draw_calls\": 400,\n  \"cells\": [\n";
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
