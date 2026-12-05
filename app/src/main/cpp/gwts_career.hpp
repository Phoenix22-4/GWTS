#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_vehicle_registry.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace gwts {

enum class CareerScreenMode : int32_t {
    SPLASH_HOME = 0,
    COMPANY_SETUP = 1,
    SHOWROOM = 2,
    IN_WORLD = 3,
    PICKUP_JOB_BOARD = 4
};

struct ShowroomVehicleItem {
    FleetVehicleClass vehicleClass = FleetVehicleClass::SEMI_TRUCK;
    const char* title = "Scania S730 V8";
    const char* category = "HEAVY TRACTOR";
    int32_t priceEur = 135000;
    int32_t powerHp = 730;
    int32_t torqueNm = 3500;
    int32_t payloadTons = 26;
    int32_t topSpeedKmh = 95;
};

struct FreightJobOffer {
    int32_t id = 0;
    const char* cargoName = "Automotive Parts";
    const char* originName = "Company HQ Yard";
    const char* destinationName = "Calais Seaport";
    double destX = -6050.0;
    double destZ = -50.0;
    float massTons = 18.5f;
    float distanceKm = 6.4f;
    int32_t payoutEur = 14800;
    int32_t rewardXp = 420;
};

struct CareerHudRects {
    // Home splash
    HudRect homePlayBtn;

    // Company setup
    HudRect companyPanel;
    HudRect companyPresetBtn[6];
    HudRect companyEmblemBtn[16];
    HudRect companyKeyBtn[28]; // A-Z, SPACE, BKSP
    HudRect companyConfirmBtn;

    // Showroom
    HudRect showroomPanel;
    HudRect showroomPrevBtn;
    HudRect showroomNextBtn;
    HudRect showroomActionBtn;
    HudRect showroomBackBtn;

    // In-World HQ Pickup prompt & Job Board
    HudRect pickupPromptBtn;
    HudRect showroomQuickBtn;
    HudRect jobBoardPanel;
    HudRect jobCardBtn[5];
    HudRect jobCloseBtn;

    // Blinkers / Lights / Horn / Wiper quick Zuuks-Wanda strip
    HudRect blinkerLeftBtn;
    HudRect hazardBtn;
    HudRect blinkerRightBtn;
    HudRect lightsQuickBtn;
    HudRect hornBtn;
};

class GwtsCareerSystem {
public:
    static constexpr double kHqSpawnX = -525.0;
    static constexpr double kHqSpawnZ = 210.0;
    static constexpr double kPickupBayX = -485.0;
    static constexpr double kPickupBayZ = 210.0;
    static constexpr double kShowroomTurntableX = -295.0;
    static constexpr double kShowroomTurntableZ = 210.0;

    CareerScreenMode screenMode = CareerScreenMode::SPLASH_HOME;
    std::string companyName = "EUROTRANS LOGISTICS";
    int32_t selectedEmblemId = 0;
    int64_t balanceEur = 180000;
    int32_t xp = 0;
    int32_t level = 1;
    int32_t jobsCompleted = 0;
    bool companyFounded = false;
    uint32_t ownedMask = 0;
    int32_t showroomIndex = 4; // Highlights Scania S730 V8 first (affordable with €180,000!)

    bool insidePickupBay = false;
    bool hasActiveJob = false;
    FreightJobOffer activeJob{};
    bool jobCompletionBannerVisible = false;
    float jobCompletionTimerSec = 0.0f;
    int32_t lastCompletedPayout = 0;

    // Zuuks/Wanda cockpit signal switches
    bool leftBlinkerOn = false;
    bool rightBlinkerOn = false;
    bool hazardOn = false;
    bool hornHeld = false;

    GwtsCareerSystem();

    const std::vector<ShowroomVehicleItem>& catalog() const { return catalog_; }
    const std::vector<FreightJobOffer>& jobOffers() const { return offers_; }
    bool isVehicleOwned(FleetVehicleClass cls) const;
    void markVehicleOwned(FleetVehicleClass cls);

    void updateProximityAndDeliveries(double playerX, double playerZ, double speedMps, double dtSec);
    void generateOffers();

    static CareerHudRects computeLayout(const SlateHudLayout& base);
    static void drawVectorEmblem(NativeSlateBatcher& batcher, float cx, float cy, float radius,
                                 int32_t emblemId, float accentR, float accentG, float accentB);
    static void emblemPalette(int32_t emblemId, float& r, float& g, float& b);

    void renderCareerOverlay(NativeSlateBatcher& batcher, const SlateHudLayout& base,
                             const CareerHudRects& rects, double simTimeSec,
                             double playerX, double playerZ, float playerYawRad,
                             FleetVehicleClass activeClass, bool headlightsOn, bool highBeamOn) const;

private:
    std::vector<ShowroomVehicleItem> catalog_;
    std::vector<FreightJobOffer> offers_;
};

} // namespace gwts
