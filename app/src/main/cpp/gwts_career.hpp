#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_vehicle_registry.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace gwts {

enum class CareerScreenMode : int32_t {
    SPLASH_HOME = 0,
    COMPANY_SETUP = 1,
    SHOWROOM = 2,
    IN_WORLD = 3,
    PICKUP_JOB_BOARD = 4,
    HOME_HUB = 5,
    EUROPE_MAP_MODAL = 6
};

enum class ShowroomFilterTab : int32_t {
    ALL_ROAD = 0, // Road vehicles only (excludes FERRY_SHIP and AIRPLANE!)
    TRUCKS = 1,
    VANS = 2,
    CARS = 3,
    BUSES = 4,
    MOTO = 5,
    AIR_SEA = 6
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
    const char* facilityKind = "DEPOT";
    double destX = -6050.0;
    double destZ = -50.0;
    float massTons = 18.5f;
    float distanceKm = 6.4f;
    int32_t payoutEur = 14800;
    int32_t rewardXp = 420;
};

struct EuropeCityHub {
    const char* name;
    const char* country;
    const char* regionDesc;
    float mapNormX; // Normalized 0..1 on Europe map canvas
    float mapNormY;
    double worldX;
    double worldZ;
    double bayX;
    double bayZ;
};

struct CareerHudRects {
    // 1. Splash Home (img_splash_transit + Google/Guest/Resume actions)
    HudRect homeResumeBtn;
    HudRect homeGoogleBtn;
    HudRect homeGuestBtn;
    HudRect homePlayBtn; // Compatibility alias for primary CTA

    // 2. Onboarding Setup Wizard (Step 0: Driver, Step 1: Company, Step 2: Europe Map HQ)
    HudRect companyPanel;
    HudRect setupDriverBoxBtn;
    HudRect setupAgeMinusBtn;
    HudRect setupAgePlusBtn;
    HudRect setupCountryBtn[6];
    HudRect companyPresetBtn[6];
    HudRect companyEmblemBtn[16];
    HudRect companyKeyBtn[29]; // 3-row QWERTY (Q..P / A..L / Z..M - SPC <)
    HudRect setupCityBtn[11];
    HudRect setupBackBtn;
    HudRect setupNextBtn;
    HudRect companyConfirmBtn;

    // 3. ETS2 Main Career Home Hub
    HudRect homeHubDriveBtn;
    HudRect homeHubShowroomBtn;
    HudRect homeHubMapBtn;
    HudRect homeHubJobsBtn;
    HudRect homeHubSettingsBtn;
    HudRect homeHubGoogleBtn;

    // 4. Showroom (with Ground-Only category filter pills)
    HudRect showroomPanel;
    HudRect showroomCatBtn[7];
    HudRect showroomPrevBtn;
    HudRect showroomNextBtn;
    HudRect showroomActionBtn;
    HudRect showroomBackBtn;

    // 5. Pan-European Interactive Map Modal
    HudRect europeMapPanel;
    HudRect europeMapCanvas;
    HudRect europeMapCityBtn[11];
    HudRect europeMapTravelBtn;
    HudRect europeMapCloseBtn;

    // 6. In-World HQ Pickup prompt & Job Board
    HudRect pickupPromptBtn;
    HudRect showroomQuickBtn;
    HudRect jobBoardPanel;
    HudRect jobCardBtn[5];
    HudRect jobCloseBtn;

    // 7. Blinkers / Ignition / Wiper / Lights / Horn quick Zuuks-Wanda cockpit strip
    HudRect blinkerLeftBtn;
    HudRect hazardBtn;
    HudRect blinkerRightBtn;
    HudRect engineStartBtn;
    HudRect wiperQuickBtn;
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
    static constexpr int32_t kEuropeCityCount = 11;
    static constexpr int32_t kDefaultCityIndex = 6; // Metro Central

    CareerScreenMode screenMode = CareerScreenMode::SPLASH_HOME;
    ShowroomFilterTab showroomFilterTab = ShowroomFilterTab::ALL_ROAD;

    // Driver & Company Identity (ETS2 career save fields)
    std::string driverName = "ALEX MERCER";
    int32_t driverAge = 28;
    std::string driverCountry = "GERMANY";
    std::string hiringCompany = "EUROTRANS LOGISTICS";
    std::string companyName = "EUROTRANS LOGISTICS";
    int32_t startingCityIndex = kDefaultCityIndex;
    int32_t setupStep = 0;       // 0=Driver, 1=Company/Emblem, 2=Starting City Map
    int32_t setupTextTarget = 0; // 0=driverName, 1=companyName

    int32_t selectedEmblemId = 0;
    int64_t balanceEur = 180000;
    int32_t xp = 0;
    int32_t level = 1;
    int32_t jobsCompleted = 0;
    bool companyFounded = false;
    uint32_t ownedMask = 0;
    int32_t showroomIndex = 4; // Scania S730 V8 4x2

    // Cloud Auth & Save status mirrored from Kotlin CareerCloudBridge
    bool googleSignedIn = false;
    std::string googleUid;
    std::string googleDisplayName;
    bool hasSavedCareer = false;
    int32_t selectedMapCityIndex = kDefaultCityIndex;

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
    static const std::array<EuropeCityHub, kEuropeCityCount>& europeCities();
    const EuropeCityHub& currentCity() const;
    double activeHqX() const;
    double activeHqZ() const;
    double activePickupBayX() const;
    double activePickupBayZ() const;

    std::vector<int32_t> filteredShowroomIndices() const;
    void setShowroomFilter(ShowroomFilterTab tab);
    void cycleShowroom(int32_t delta);

    bool isVehicleOwned(FleetVehicleClass cls) const;
    void markVehicleOwned(FleetVehicleClass cls);
    void resetProgress();

    std::string toSaveJson(double wx, double wy, double wz, double yawDeg,
                           int32_t activeCls, int32_t steerMode,
                           bool pedalSwap, bool invertY, double steerSens,
                           int32_t fpsMode, int32_t camPass, int32_t weatherPreset,
                           int32_t transMode = 0) const;

    bool applySaveJson(const std::string& json,
                       double& outWx, double& outWy, double& outWz, double& outYawDeg,
                       int32_t& outActiveCls, int32_t& outSteerMode,
                       bool& outPedalSwap, bool& outInvertY, double& outSteerSens,
                       int32_t& outFpsMode, int32_t& outCamPass, int32_t& outWeatherPreset,
                       int32_t* outTransMode = nullptr);

    void updateProximityAndDeliveries(double playerX, double playerZ, double speedMps, double dtSec);
    void generateOffers();

    static CareerHudRects computeLayout(const SlateHudLayout& base);
    static void drawVectorEmblem(NativeSlateBatcher& batcher, float cx, float cy, float radius,
                                 int32_t emblemId, float accentR, float accentG, float accentB);
    static void emblemPalette(int32_t emblemId, float& r, float& g, float& b);

    void renderCareerOverlay(NativeSlateBatcher& batcher, const SlateHudLayout& base,
                             const CareerHudRects& rects, double simTimeSec,
                             double playerX, double playerZ, float playerYawRad,
                             FleetVehicleClass activeClass, bool headlightsOn, bool highBeamOn,
                             bool engineIgnitionOn = true, bool engineCranking = false,
                             int32_t wiperModeInt = 0) const;

private:
    std::vector<ShowroomVehicleItem> catalog_;
    std::vector<FreightJobOffer> offers_;
};

} // namespace gwts
