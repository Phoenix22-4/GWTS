package com.example.gwts.career

import androidx.annotation.Keep
import com.google.firebase.Timestamp
import com.google.firebase.firestore.DocumentId
import com.google.firebase.firestore.FieldValue
import com.google.firebase.firestore.IgnoreExtraProperties

enum class SteeringModeOption(val nativeOrdinal: Int, val displayLabel: String) {
    TILT(0, "Tilt Steer"),
    BUTTONS(1, "Left / Right"),
    JOYSTICK(2, "Virtual Joystick");

    companion object {
        fun safeParse(raw: String?): SteeringModeOption =
            entries.firstOrNull { it.name == raw } ?: BUTTONS
    }
}

enum class CompanyEmblem(val title: String) {
    LION_GOLD("Alpine Lion"),
    EAGLE_BLUE("Euro Express"),
    CROWN_AMBER("Royal Haulage"),
    ANCHOR_TEAL("Baltic Freight"),
    COMPASS_RED("Continental Star");

    companion object {
        fun safeParse(raw: String?): CompanyEmblem =
            entries.firstOrNull { it.name == raw } ?: LION_GOLD
    }
}

enum class JobStatus(val wireValue: String) {
    ACTIVE("active"),
    COMPLETED("completed"),
    CANCELLED("cancelled");

    companion object {
        fun safeParse(raw: String?): JobStatus =
            entries.firstOrNull { it.wireValue == raw } ?: ACTIVE
    }
}

enum class VehicleClassSpec(
    val id: Int,
    val title: String,
    val subtitle: String,
    val maxSpeedKmh: Int,
    val category: String
) {
    SEMI_TRUCK(0, "Scania R730 V8", "6x4 Heavy Tractor + Semi-Trailer", 95, "Heavy Freight"),
    DELIVERY_VAN(1, "Sprinter Cargo 419", "High-Roof Urban Express Van", 130, "Express Van"),
    MINIVAN(2, "Multivan Touring", "Executive Shuttle MPV", 155, "Passenger"),
    SEDAN(3, "Autobahn GT Sedan", "Executive Touring Saloon", 210, "Executive"),
    CITY_BUS(4, "EuroLiner City 12M", "Low-Floor Intercity Coach", 100, "Mass Transit"),
    MOTORCYCLE(5, "AlpenSport 1000", "Lean-Angle Superbike", 240, "Two-Wheeler"),
    FREIGHT_TRAIN(6, "Vectron EU Rail", "Dual-Voltage Electric Locomotive", 140, "Rail Freight"),
    FERRY_SHIP(7, "Channel Ro-Ro Ferry", "Cross-Sea Roll-On Ferry", 52, "Maritime"),
    REGIONAL_PLANE(8, "ATR-72 Regional", "Twin-Turboprop Regional Airliner", 460, "Aviation");

    companion object {
        fun fromId(id: Int): VehicleClassSpec =
            entries.firstOrNull { it.id == id } ?: SEMI_TRUCK
    }
}

@Keep
@IgnoreExtraProperties
data class DriverCareerProfile(
    val userId: String = "",
    val driverName: String = "",
    val companyName: String = "",
    val companyEmblem: String = CompanyEmblem.LION_GOLD.name,
    val homeCityId: String = "paris",
    val activeVehicleClass: Int = 0,
    val bankEur: Long = 18500L,
    val xp: Long = 0L,
    val level: Int = 1,
    val odometerKm: Double = 0.0,
    val worldX: Double = 0.0,
    val worldY: Double = 14.0,
    val worldZ: Double = 0.0,
    val yawRad: Double = 0.0,
    val fuelRatio: Double = 1.0,
    val steerMode: String = SteeringModeOption.BUTTONS.name,
    val pedalSwapLeftRight: Boolean = false,
    val invertYAxis: Boolean = false,
    val steerSensitivity: Double = 1.0,
    val steerNonLinearity: Double = 0.25,
    val steerDeadzone: Double = 0.04,
    val autoCenterSpeed: Double = 1.2,
    val targetFpsMode: Int = 1,
    val cameraPassMode: Int = 0,
    val createdAt: Timestamp? = null,
    val updatedAt: Timestamp? = null
) {
    fun toCreateMap(uid: String): Map<String, Any> = mapOf(
        "userId" to uid,
        "driverName" to driverName.trim().take(32),
        "companyName" to companyName.trim().take(40),
        "companyEmblem" to CompanyEmblem.safeParse(companyEmblem).name,
        "homeCityId" to homeCityId.trim().take(32),
        "activeVehicleClass" to activeVehicleClass.coerceIn(0, 8),
        "bankEur" to bankEur.coerceIn(0L, 1_000_000_000L),
        "xp" to xp.coerceIn(0L, 100_000_000L),
        "level" to level.coerceIn(1, 200),
        "odometerKm" to odometerKm.coerceIn(0.0, 10_000_000.0),
        "worldX" to worldX.coerceIn(-50000.0, 50000.0),
        "worldY" to worldY.coerceIn(-500.0, 15000.0),
        "worldZ" to worldZ.coerceIn(-50000.0, 50000.0),
        "yawRad" to yawRad.coerceIn(-100.0, 100.0),
        "fuelRatio" to fuelRatio.coerceIn(0.0, 1.0),
        "steerMode" to SteeringModeOption.safeParse(steerMode).name,
        "pedalSwapLeftRight" to pedalSwapLeftRight,
        "invertYAxis" to invertYAxis,
        "steerSensitivity" to steerSensitivity.coerceIn(0.25, 3.0),
        "steerNonLinearity" to steerNonLinearity.coerceIn(0.0, 1.0),
        "steerDeadzone" to steerDeadzone.coerceIn(0.0, 0.25),
        "autoCenterSpeed" to autoCenterSpeed.coerceIn(0.1, 3.0),
        "targetFpsMode" to targetFpsMode.coerceIn(0, 2),
        "cameraPassMode" to cameraPassMode.coerceIn(0, 2),
        "createdAt" to FieldValue.serverTimestamp(),
        "updatedAt" to FieldValue.serverTimestamp()
    )
}

@Keep
@IgnoreExtraProperties
data class CareerJobRecord(
    @DocumentId val id: String = "",
    val userId: String = "",
    val originCityId: String = "paris",
    val destinationCityId: String = "berlin",
    val cargoTitle: String = "",
    val vehicleClass: Int = 0,
    val distanceKm: Double = 0.0,
    val payoutEur: Long = 0L,
    val status: String = JobStatus.ACTIVE.wireValue,
    val createdAt: Timestamp? = null,
    val updatedAt: Timestamp? = null
) {
    fun toCreateMap(uid: String): Map<String, Any> = mapOf(
        "userId" to uid,
        "originCityId" to originCityId.trim().take(32),
        "destinationCityId" to destinationCityId.trim().take(32),
        "cargoTitle" to cargoTitle.trim().take(80),
        "vehicleClass" to vehicleClass.coerceIn(0, 8),
        "distanceKm" to distanceKm.coerceIn(1.0, 25000.0),
        "payoutEur" to payoutEur.coerceIn(1L, 5_000_000L),
        "status" to JobStatus.ACTIVE.wireValue,
        "createdAt" to FieldValue.serverTimestamp(),
        "updatedAt" to FieldValue.serverTimestamp()
    )
}

data class EuropeCityHub(
    val id: String,
    val name: String,
    val country: String,
    val regionTag: String,
    val worldX: Double,
    val worldY: Double,
    val worldZ: Double,
    val hasPort: Boolean = false,
    val hasAirport: Boolean = false,
    val hasRailTerminal: Boolean = true,
    val description: String = ""
)

data class MapSplineRoute(
    val id: String,
    val name: String,
    val isRail: Boolean = false,
    val pointsXZ: List<Pair<Double, Double>>
)

data class FreightOffer(
    val offerId: String,
    val originCityId: String,
    val destinationCityId: String,
    val cargoTitle: String,
    val requiredVehicleClass: Int,
    val distanceKm: Double,
    val payoutEur: Long,
    val xpReward: Long,
    val deadlineLabel: String
)

/**
 * Thin Android JNI reader for the C++ CareerWorldEngine (gwts_career_world.cpp).
 * Falls back to bundled europe_world_catalog.json only under JVM unit tests where libgwts_engine.so is absent.
 */
object PanEuropeanCatalog {
    const val WORLD_HALF_EXTENT_M = 20000.0

    @Volatile
    private var initializedFromAssets = false

    @Volatile
    var cities: List<EuropeCityHub> = emptyList()
        private set

    @Volatile
    var starterCities: List<EuropeCityHub> = emptyList()
        private set

    @Volatile
    var mainlandPolygonXZ: List<Pair<Double, Double>> = emptyList()
        private set

    @Volatile
    var britishIslesPolygonXZ: List<Pair<Double, Double>> = emptyList()
        private set

    @Volatile
    var scandinaviaPolygonXZ: List<Pair<Double, Double>> = emptyList()
        private set

    @Volatile
    var mapRoutes: List<MapSplineRoute> = emptyList()
        private set

    private val starterIds = setOf("paris", "lisbon", "london", "berlin", "milan", "stockholm", "warsaw", "istanbul", "madrid")

    fun ensureLoaded(context: android.content.Context) {
        if (cities.isNotEmpty()) return
        synchronized(this) {
            if (cities.isNotEmpty()) return
            val json = if (com.example.gwts.bridge.GwtsNativeEngine.isNativeLoaded) {
                com.example.gwts.bridge.GwtsNativeEngine.nativeGetWorldCatalogJson()
            } else {
                context.assets.open("europe_world_catalog.json").bufferedReader().use { it.readText() }
            }
            parseCatalogJson(json)
            initializedFromAssets = true
        }
    }

    private fun parsePolygon(arr: org.json.JSONArray): List<Pair<Double, Double>> = buildList {
        for (i in 0 until arr.length()) {
            val pt = arr.getJSONArray(i)
            add(pt.getDouble(0) to pt.getDouble(1))
        }
    }

    private fun parseCatalogJson(raw: String) {
        val root = org.json.JSONObject(raw)
        val cArr = root.getJSONArray("cities")
        val loadedCities = buildList {
            for (i in 0 until cArr.length()) {
                val o = cArr.getJSONObject(i)
                add(
                    EuropeCityHub(
                        id = o.getString("id"),
                        name = o.getString("name"),
                        country = o.getString("country"),
                        regionTag = o.getString("regionTag"),
                        worldX = o.getDouble("worldX"),
                        worldY = o.getDouble("worldY"),
                        worldZ = o.getDouble("worldZ"),
                        hasPort = o.getBoolean("hasPort"),
                        hasAirport = o.getBoolean("hasAirport"),
                        hasRailTerminal = o.getBoolean("hasRailTerminal"),
                        description = o.getString("description")
                    )
                )
            }
        }
        cities = loadedCities
        starterCities = loadedCities.filter { it.id in starterIds }
        mainlandPolygonXZ = parsePolygon(root.getJSONArray("mainlandPolygonXZ"))
        britishIslesPolygonXZ = parsePolygon(root.getJSONArray("britishIslesPolygonXZ"))
        scandinaviaPolygonXZ = parsePolygon(root.getJSONArray("scandinaviaPolygonXZ"))

        val rArr = root.getJSONArray("mapRoutes")
        mapRoutes = buildList {
            for (i in 0 until rArr.length()) {
                val ro = rArr.getJSONObject(i)
                add(
                    MapSplineRoute(
                        id = ro.getString("id"),
                        name = ro.getString("name"),
                        isRail = ro.getBoolean("isRail"),
                        pointsXZ = parsePolygon(ro.getJSONArray("pointsXZ"))
                    )
                )
            }
        }
    }

    fun cityById(id: String): EuropeCityHub =
        cities.firstOrNull { it.id.equals(id, ignoreCase = true) }
            ?: cities.firstOrNull { it.id == "paris" }
            ?: EuropeCityHub("paris", "Paris / Metro", "France", "Ile-de-France", 0.0, 14.0, 0.0)

    fun nearestCity(x: Double, z: Double): EuropeCityHub =
        cities.minByOrNull { kotlin.math.hypot(it.worldX - x, it.worldZ - z) }
            ?: cityById("paris")

    fun generateFreightBoard(currentX: Double, currentZ: Double, level: Int): List<FreightOffer> {
        val raw = if (com.example.gwts.bridge.GwtsNativeEngine.isNativeLoaded) {
            com.example.gwts.bridge.GwtsNativeEngine.nativeGenerateFreightJson(currentX, currentZ, level)
        } else {
            return generateFallbackBoard(currentX, currentZ, level)
        }
        return parseFreightJson(raw)
    }

    private fun parseFreightJson(raw: String): List<FreightOffer> {
        val arr = org.json.JSONArray(raw)
        return buildList {
            for (i in 0 until arr.length()) {
                val o = arr.getJSONObject(i)
                add(
                    FreightOffer(
                        offerId = o.getString("offerId"),
                        originCityId = o.getString("originCityId"),
                        destinationCityId = o.getString("destinationCityId"),
                        cargoTitle = o.getString("cargoTitle"),
                        requiredVehicleClass = o.getInt("requiredVehicleClass"),
                        distanceKm = o.getDouble("distanceKm"),
                        payoutEur = o.getLong("payoutEur"),
                        xpReward = o.getLong("xpReward"),
                        deadlineLabel = o.getString("deadlineLabel")
                    )
                )
            }
        }
    }

    private fun generateFallbackBoard(currentX: Double, currentZ: Double, level: Int): List<FreightOffer> {
        val list = cities
        if (list.isEmpty()) return emptyList()
        val orig = nearestCity(currentX, currentZ)
        val dest = list.firstOrNull { it.id != orig.id } ?: orig
        val distKm = kotlin.math.hypot(dest.worldX - orig.worldX, dest.worldZ - orig.worldZ) / 1000.0
        return listOf(
            FreightOffer(
                offerId = "${orig.id}_${dest.id}_0",
                originCityId = orig.id,
                destinationCityId = dest.id,
                cargoTitle = "Pan-European Standard Freight",
                requiredVehicleClass = VehicleClassSpec.SEMI_TRUCK.id,
                distanceKm = kotlin.math.max(1.2, distKm),
                payoutEur = 2400L + (level * 150L),
                xpReward = 250L,
                deadlineLabel = "Cross-Border Contract"
            )
        )
    }

    data class CareerStepEvaluation(
        val bankEur: Long,
        val xp: Long,
        val level: Int,
        val fuelRatio: Double,
        val nearestCityId: String,
        val nearestCityName: String,
        val delivered: Boolean,
        val destCityName: String
    )

    fun evaluateCareerStep(
        liveX: Double,
        liveZ: Double,
        deltaKm: Double,
        prevFuelRatio: Double,
        engineFuelRatio: Double,
        prevBankEur: Long,
        prevXp: Long,
        activeDestCityId: String,
        activeJobDistKm: Double,
        activeJobPayoutEur: Long
    ): CareerStepEvaluation {
        if (com.example.gwts.bridge.GwtsNativeEngine.isNativeLoaded) {
            val json = com.example.gwts.bridge.GwtsNativeEngine.nativeEvaluateCareerStepJson(
                liveX = liveX,
                liveZ = liveZ,
                deltaKm = deltaKm,
                prevFuelRatio = prevFuelRatio,
                engineFuelRatio = engineFuelRatio,
                prevBankEur = prevBankEur,
                prevXp = prevXp,
                activeDestCityId = activeDestCityId,
                activeJobDistKm = activeJobDistKm,
                activeJobPayoutEur = activeJobPayoutEur
            )
            val obj = org.json.JSONObject(json)
            return CareerStepEvaluation(
                bankEur = obj.getLong("bankEur"),
                xp = obj.getLong("xp"),
                level = obj.getInt("level"),
                fuelRatio = obj.getDouble("fuelRatio"),
                nearestCityId = obj.getString("nearestCityId"),
                nearestCityName = obj.getString("nearestCityName"),
                delivered = obj.getBoolean("delivered"),
                destCityName = obj.optString("destCityName", "")
            )
        }
        val nearest = nearestCity(liveX, liveZ)
        return CareerStepEvaluation(
            bankEur = prevBankEur,
            xp = prevXp,
            level = (1 + (prevXp / 1500L).toInt()).coerceIn(1, 200),
            fuelRatio = if (engineFuelRatio in 0.02..1.0) engineFuelRatio else prevFuelRatio,
            nearestCityId = nearest.id,
            nearestCityName = nearest.name,
            delivered = false,
            destCityName = ""
        )
    }
}
