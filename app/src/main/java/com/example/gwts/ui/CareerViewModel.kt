package com.example.gwts.ui

import android.app.Application
import android.content.Context
import androidx.credentials.CredentialManager
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.InputActionType
import com.example.gwts.bridge.TelemetrySnapshot
import com.example.gwts.career.AuthManager
import com.example.gwts.career.CareerJobRecord
import com.example.gwts.career.CareerRepository
import com.example.gwts.career.CompanyEmblem
import com.example.gwts.career.DriverCareerProfile
import com.example.gwts.career.FreightOffer
import com.example.gwts.career.JobStatus
import com.example.gwts.career.PanEuropeanCatalog
import com.example.gwts.career.SteeringModeOption
import com.example.gwts.career.VehicleClassSpec
import com.google.firebase.Firebase
import com.google.firebase.auth.auth
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharingStarted
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.stateIn
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlin.math.hypot
import kotlin.math.roundToInt

enum class HubTab {
    OVERVIEW,
    WORLD_MAP,
    FREIGHT_MARKET,
    FLEET_GARAGE,
    CONTROLS
}

data class VehicleDashboardState(
    val speedKmh: Float = 0f,
    val engineRpm: Float = 600f,
    val redlineRpm: Float = 2200f,
    val fuelRatio: Float = 1.0f,
    val currentGear: Int = 1,
    val gearSelector: Int = 3,
    val parkingBrake: Boolean = false,
    val vehicleTitle: String = VehicleClassSpec.SEMI_TRUCK.title,
    val maxSpeedKmh: Int = VehicleClassSpec.SEMI_TRUCK.maxSpeedKmh,
    val regionName: String = "Paris / Metro",
    val isExpanded: Boolean = true
)

sealed interface CareerUiState {
    data object CheckingSession : CareerUiState
    data class NeedsOnboarding(
        val isSignedIn: Boolean = false,
        val emailHint: String = "",
        val isBusy: Boolean = false,
        val errorMessage: String? = null
    ) : CareerUiState

    data class Ready(
        val profile: DriverCareerProfile,
        val activeJob: CareerJobRecord?,
        val jobHistory: List<CareerJobRecord>,
        val freightBoard: List<FreightOffer>,
        val isGuestMode: Boolean = false,
        val selectedHubTab: HubTab = HubTab.OVERVIEW,
        val selectedMapCityId: String = profile.homeCityId,
        val statusBanner: String? = null,
        val isSaving: Boolean = false,
        val pendingGuestCloudChoice: Boolean = false
    ) : CareerUiState

    data class Error(val message: String) : CareerUiState
}

class CareerViewModel(application: Application) : AndroidViewModel(application) {

    val engineBridge = EngineBridge()
    private val repository = CareerRepository(application.applicationContext)
    private val credentialManager = CredentialManager.create(application.applicationContext)

    private val _uiState = MutableStateFlow<CareerUiState>(CareerUiState.CheckingSession)
    val uiState: StateFlow<CareerUiState> = _uiState.asStateFlow()

    private val _telemetry = MutableStateFlow(TelemetrySnapshot())
    val telemetry: StateFlow<TelemetrySnapshot> = _telemetry.asStateFlow()

    private val _isDrivingSession = MutableStateFlow(false)
    val isDrivingSession: StateFlow<Boolean> = _isDrivingSession.asStateFlow()

    private val _dashboardExpanded = MutableStateFlow(true)

    val dashboardState: StateFlow<VehicleDashboardState> = combine(
        _telemetry,
        _uiState,
        _dashboardExpanded
    ) { snap, state, expanded ->
        val ready = state as? CareerUiState.Ready
        val activeIdx = if (snap.activeVehicleDrivableIdx in 0..8) {
            snap.activeVehicleDrivableIdx
        } else {
            ready?.profile?.activeVehicleClass ?: 0
        }
        val spec = VehicleClassSpec.fromId(activeIdx)
        val liveFuel = if (snap.fuelRatio in 0.01f..1.0f && _isDrivingSession.value) {
            snap.fuelRatio
        } else {
            ready?.profile?.fuelRatio?.toFloat()?.coerceIn(0.02f, 1.0f) ?: snap.fuelRatio
        }
        VehicleDashboardState(
            speedKmh = snap.speedKmh.coerceAtLeast(0f),
            engineRpm = snap.engineRpm.coerceAtLeast(0f),
            redlineRpm = snap.redlineRpm.coerceAtLeast(1000f),
            fuelRatio = liveFuel,
            currentGear = snap.currentGear,
            gearSelector = snap.gearSelector,
            parkingBrake = snap.parkingBrake,
            vehicleTitle = spec.title,
            maxSpeedKmh = spec.maxSpeedKmh,
            regionName = snap.regionName,
            isExpanded = expanded
        )
    }.stateIn(
        scope = viewModelScope,
        started = SharingStarted.WhileSubscribed(5_000L),
        initialValue = VehicleDashboardState()
    )

    private var profileJob: Job? = null
    private var telemetryLoopJob: Job? = null
    private var lastSyncedEngineTripKm: Double = 0.0
    private var lastAutoCloudSaveMs: Long = 0L
    private var hasPushedInitialDriveState: Boolean = false

    init {
        PanEuropeanCatalog.ensureLoaded(application.applicationContext)
        startTelemetryMonitor()
    }

    fun toggleDashboardExpanded() {
        _dashboardExpanded.value = !_dashboardExpanded.value
    }

    fun startSessionCheck(context: Context) {
        if (_uiState.value !is CareerUiState.CheckingSession) return
        val currentUser = Firebase.auth.currentUser
        if (currentUser != null) {
            attachFirestoreListeners(currentUser.uid, currentUser.email ?: "")
            return
        }
        viewModelScope.launch {
            delay(950L)
            // Resume existing guest session immediately without forcing Google login
            val existingGuest = if (repository.isGuestActive()) repository.loadGuestProfile() else null
            if (existingGuest != null) {
                emitGuestReadyState(existingGuest, repository.loadGuestJobs(), banner = null)
                return@launch
            }
            AuthManager.attemptAutoSignIn(
                context = context,
                credentialManager = credentialManager,
                scope = viewModelScope,
                onAuthSuccess = {
                    val user = Firebase.auth.currentUser
                    if (user != null) {
                        attachFirestoreListeners(user.uid, user.email ?: "")
                    } else {
                        _uiState.value = CareerUiState.NeedsOnboarding(isSignedIn = false)
                    }
                },
                onUnauthenticated = {
                    _uiState.value = CareerUiState.NeedsOnboarding(isSignedIn = false)
                }
            )
        }
    }

    fun signInWithGoogle(context: Context) {
        val current = _uiState.value
        if (current is CareerUiState.NeedsOnboarding) {
            _uiState.value = current.copy(isBusy = true, errorMessage = null)
        }
        AuthManager.onGoogleSignInClicked(
            context = context,
            credentialManager = credentialManager,
            scope = viewModelScope,
            onAuthSuccess = {
                val user = Firebase.auth.currentUser
                if (user != null) {
                    attachFirestoreListeners(user.uid, user.email ?: "")
                } else {
                    _uiState.value = CareerUiState.NeedsOnboarding(
                        isSignedIn = false,
                        isBusy = false,
                        errorMessage = "Authentication completed without an active user session."
                    )
                }
            },
            onAuthError = { err ->
                _uiState.value = CareerUiState.NeedsOnboarding(
                    isSignedIn = Firebase.auth.currentUser != null,
                    isBusy = false,
                    errorMessage = err
                )
            },
            onAuthCancelled = {
                _uiState.value = CareerUiState.NeedsOnboarding(
                    isSignedIn = Firebase.auth.currentUser != null,
                    isBusy = false,
                    errorMessage = "Google Sign-In was cancelled. You can also continue as a Guest and link Google later."
                )
            }
        )
    }

    fun linkGuestToGoogle(context: Context) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        if (!current.isGuestMode) return
        _uiState.value = current.copy(isSaving = true, statusBanner = null)

        AuthManager.onGoogleSignInClicked(
            context = context,
            credentialManager = credentialManager,
            scope = viewModelScope,
            onAuthSuccess = {
                val user = Firebase.auth.currentUser
                if (user == null) {
                    (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                        _uiState.value = latest.copy(
                            isSaving = false,
                            statusBanner = "Google sign-in completed without an active user."
                        )
                    }
                    return@onGoogleSignInClicked
                }
                viewModelScope.launch {
                    val existingCloud = repository.fetchCareerProfileOnce(user.uid)
                    if (existingCloud == null) {
                        val migRes = repository.migrateGuestCareer(
                            guestProfile = current.profile,
                            guestJobs = current.jobHistory
                        )
                        if (migRes.isSuccess) {
                            repository.clearGuestSession()
                            attachFirestoreListeners(
                                uid = user.uid,
                                email = user.email ?: "",
                                initialBanner = "Guest career linked & synced to Google Cloud!"
                            )
                        } else {
                            (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                                _uiState.value = latest.copy(
                                    isSaving = false,
                                    statusBanner = migRes.exceptionOrNull()?.localizedMessage
                                        ?: "Failed to sync guest career to cloud."
                                )
                            }
                        }
                    } else {
                        (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                            _uiState.value = latest.copy(
                                isSaving = false,
                                pendingGuestCloudChoice = true
                            )
                        }
                    }
                }
            },
            onAuthError = { err ->
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        isSaving = false,
                        statusBanner = err
                    )
                }
            },
            onAuthCancelled = {
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        isSaving = false,
                        statusBanner = "Google linking cancelled. Still running in Guest Mode."
                    )
                }
            }
        )
    }

    fun resolveGuestCloudChoice(useGuestProgress: Boolean) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        val user = Firebase.auth.currentUser ?: return
        viewModelScope.launch {
            _uiState.value = current.copy(isSaving = true, pendingGuestCloudChoice = false)
            if (useGuestProgress) {
                val res = repository.migrateGuestCareer(current.profile, current.jobHistory)
                if (res.isFailure) {
                    (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                        _uiState.value = latest.copy(
                            isSaving = false,
                            statusBanner = res.exceptionOrNull()?.localizedMessage ?: "Cloud overwrite failed."
                        )
                    }
                    return@launch
                }
            }
            repository.clearGuestSession()
            attachFirestoreListeners(
                uid = user.uid,
                email = user.email ?: "",
                initialBanner = if (useGuestProgress) {
                    "Guest career saved to Google Cloud!"
                } else {
                    "Loaded your existing Google Cloud career."
                }
            )
        }
    }

    private fun attachFirestoreListeners(
        uid: String,
        email: String,
        initialBanner: String? = null
    ) {
        profileJob?.cancel()
        var bannerPending = initialBanner
        profileJob = viewModelScope.launch {
            combine(
                repository.observeCareerProfile(uid),
                repository.observeJobs(uid)
            ) { profile, jobs ->
                profile to jobs
            }.catch { error ->
                _uiState.value = CareerUiState.Error(
                    error.localizedMessage ?: "Failed to sync cloud career data."
                )
            }.collect { (profile, jobs) ->
                if (profile == null) {
                    _uiState.value = CareerUiState.NeedsOnboarding(
                        isSignedIn = true,
                        emailHint = email,
                        isBusy = false,
                        errorMessage = null
                    )
                } else {
                    val activeJob = jobs.firstOrNull {
                        it.status == JobStatus.ACTIVE.wireValue
                    }
                    val prev = _uiState.value as? CareerUiState.Ready
                    val board = PanEuropeanCatalog.generateFreightBoard(
                        currentX = profile.worldX,
                        currentZ = profile.worldZ,
                        level = profile.level
                    )
                    val banner = bannerPending ?: prev?.statusBanner
                    bannerPending = null
                    _uiState.value = CareerUiState.Ready(
                        profile = profile,
                        activeJob = activeJob,
                        jobHistory = jobs,
                        freightBoard = board,
                        isGuestMode = false,
                        selectedHubTab = prev?.selectedHubTab ?: HubTab.OVERVIEW,
                        selectedMapCityId = prev?.selectedMapCityId ?: profile.homeCityId,
                        statusBanner = banner,
                        isSaving = false
                    )
                }
            }
        }
    }

    private fun emitGuestReadyState(
        profile: DriverCareerProfile,
        jobs: List<CareerJobRecord>,
        banner: String?
    ) {
        val activeJob = jobs.firstOrNull { it.status == JobStatus.ACTIVE.wireValue }
        val prev = _uiState.value as? CareerUiState.Ready
        val board = PanEuropeanCatalog.generateFreightBoard(
            currentX = profile.worldX,
            currentZ = profile.worldZ,
            level = profile.level
        )
        _uiState.value = CareerUiState.Ready(
            profile = profile,
            activeJob = activeJob,
            jobHistory = jobs,
            freightBoard = board,
            isGuestMode = true,
            selectedHubTab = prev?.selectedHubTab ?: HubTab.OVERVIEW,
            selectedMapCityId = prev?.selectedMapCityId ?: profile.homeCityId,
            statusBanner = banner ?: prev?.statusBanner,
            isSaving = false
        )
    }

    fun retryCloudSync(context: Context) {
        val user = Firebase.auth.currentUser
        if (user != null) {
            _uiState.value = CareerUiState.CheckingSession
            attachFirestoreListeners(user.uid, user.email ?: "")
        } else if (repository.isGuestActive()) {
            val guest = repository.loadGuestProfile()
            if (guest != null) {
                emitGuestReadyState(guest, repository.loadGuestJobs(), banner = null)
            } else {
                _uiState.value = CareerUiState.NeedsOnboarding(isSignedIn = false)
            }
        } else {
            _uiState.value = CareerUiState.NeedsOnboarding(isSignedIn = false)
            startSessionCheck(context)
        }
    }

    fun createCareerProfile(
        driverName: String,
        companyName: String,
        emblem: CompanyEmblem,
        starterCityId: String,
        forceGuestMode: Boolean = false
    ) {
        val uid = if (forceGuestMode) null else Firebase.auth.currentUser?.uid
        val cleanDriver = driverName.trim()
        val cleanCompany = companyName.trim()
        if (cleanDriver.length < 2 || cleanCompany.length < 2) {
            _uiState.value = CareerUiState.NeedsOnboarding(
                isSignedIn = Firebase.auth.currentUser != null,
                emailHint = Firebase.auth.currentUser?.email ?: "",
                errorMessage = "Enter at least 2 characters for both Driver Name and Company Name."
            )
            return
        }

        val city = PanEuropeanCatalog.cityById(starterCityId)
        val newProfile = DriverCareerProfile(
            userId = uid ?: CareerRepository.GUEST_USER_ID,
            driverName = cleanDriver.take(32),
            companyName = cleanCompany.take(40),
            companyEmblem = emblem.name,
            homeCityId = city.id,
            activeVehicleClass = VehicleClassSpec.SEMI_TRUCK.id,
            bankEur = 25000L,
            xp = 0L,
            level = 1,
            odometerKm = 0.0,
            worldX = city.worldX,
            worldY = city.worldY,
            worldZ = city.worldZ,
            yawRad = 0.0,
            fuelRatio = 1.0,
            steerMode = SteeringModeOption.BUTTONS.name,
            pedalSwapLeftRight = false,
            invertYAxis = false,
            steerSensitivity = 1.0,
            steerNonLinearity = 0.30,
            steerDeadzone = 0.08,
            autoCenterSpeed = 1.6,
            targetFpsMode = 1,
            cameraPassMode = 0
        )

        if (uid.isNullOrBlank()) {
            repository.saveGuestProfile(newProfile)
            repository.saveGuestJobs(emptyList())
            emitGuestReadyState(
                profile = newProfile,
                jobs = emptyList(),
                banner = "Playing in Guest Mode. Link Google anytime from the Hub for cloud backup."
            )
            return
        }

        val current = _uiState.value as? CareerUiState.NeedsOnboarding
        if (current != null) {
            _uiState.value = current.copy(isBusy = true, errorMessage = null)
        }
        viewModelScope.launch {
            val res = repository.createCareerProfile(newProfile)
            if (res.isFailure) {
                _uiState.value = CareerUiState.NeedsOnboarding(
                    isSignedIn = true,
                    emailHint = Firebase.auth.currentUser?.email ?: "",
                    isBusy = false,
                    errorMessage = res.exceptionOrNull()?.localizedMessage ?: "Failed to save profile."
                )
            }
        }
    }

    fun selectHubTab(tab: HubTab) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        _uiState.value = current.copy(selectedHubTab = tab, statusBanner = null)
    }

    fun selectMapCity(cityId: String) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        _uiState.value = current.copy(selectedMapCityId = cityId)
    }

    fun fastTravelInHubToCity(cityId: String) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        val city = PanEuropeanCatalog.cityById(cityId)
        if (current.isGuestMode) {
            val updated = current.profile.copy(
                worldX = city.worldX,
                worldY = city.worldY,
                worldZ = city.worldZ,
                yawRad = 0.0,
                homeCityId = city.id
            )
            repository.saveGuestProfile(updated)
            hasPushedInitialDriveState = false
            emitGuestReadyState(
                profile = updated,
                jobs = current.jobHistory,
                banner = "Relocated fleet HQ dispatch to ${city.name}. Press DRIVE to launch."
            )
            (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                _uiState.value = latest.copy(selectedMapCityId = city.id)
            }
            return
        }

        viewModelScope.launch {
            _uiState.value = current.copy(isSaving = true, statusBanner = null)
            val res = repository.saveWorldProgress(
                worldX = city.worldX,
                worldY = city.worldY,
                worldZ = city.worldZ,
                yawRad = 0.0,
                fuelRatio = current.profile.fuelRatio,
                odometerKm = current.profile.odometerKm,
                activeVehicleClass = current.profile.activeVehicleClass,
                bankEur = current.profile.bankEur,
                xp = current.profile.xp,
                level = current.profile.level,
                homeCityId = city.id
            )
            if (res.isSuccess) {
                hasPushedInitialDriveState = false
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        selectedMapCityId = city.id,
                        statusBanner = "Relocated fleet HQ dispatch to ${city.name}. Press DRIVE to launch.",
                        isSaving = false
                    )
                }
            } else {
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        statusBanner = res.exceptionOrNull()?.localizedMessage ?: "Failed to relocate.",
                        isSaving = false
                    )
                }
            }
        }
    }

    fun selectActiveVehicleClass(vehicleId: Int) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        val clamped = vehicleId.coerceIn(0, 8)
        val spec = VehicleClassSpec.fromId(clamped)
        if (current.isGuestMode) {
            val updated = current.profile.copy(activeVehicleClass = clamped)
            repository.saveGuestProfile(updated)
            hasPushedInitialDriveState = false
            emitGuestReadyState(
                profile = updated,
                jobs = current.jobHistory,
                banner = "${spec.title} deployed to active bay."
            )
            return
        }

        viewModelScope.launch {
            _uiState.value = current.copy(isSaving = true)
            val res = repository.saveWorldProgress(
                worldX = current.profile.worldX,
                worldY = current.profile.worldY,
                worldZ = current.profile.worldZ,
                yawRad = current.profile.yawRad,
                fuelRatio = current.profile.fuelRatio,
                odometerKm = current.profile.odometerKm,
                activeVehicleClass = clamped,
                bankEur = current.profile.bankEur,
                xp = current.profile.xp,
                level = current.profile.level,
                homeCityId = current.profile.homeCityId
            )
            if (res.isSuccess) {
                hasPushedInitialDriveState = false
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        statusBanner = "${spec.title} deployed to active bay.",
                        isSaving = false
                    )
                }
            }
        }
    }

    fun acceptFreightOffer(offer: FreightOffer) {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        if (current.activeJob != null) {
            _uiState.value = current.copy(
                statusBanner = "Finish or cancel your active contract before accepting another."
            )
            return
        }
        val origin = PanEuropeanCatalog.cityById(offer.originCityId)

        if (current.isGuestMode) {
            val savedJob = repository.addGuestJob(
                CareerJobRecord(
                    userId = CareerRepository.GUEST_USER_ID,
                    originCityId = offer.originCityId,
                    destinationCityId = offer.destinationCityId,
                    cargoTitle = offer.cargoTitle,
                    vehicleClass = offer.requiredVehicleClass,
                    distanceKm = offer.distanceKm,
                    payoutEur = offer.payoutEur,
                    status = JobStatus.ACTIVE.wireValue
                )
            )
            val updatedProfile = current.profile.copy(
                worldX = origin.worldX,
                worldY = origin.worldY,
                worldZ = origin.worldZ,
                yawRad = 0.0,
                fuelRatio = 1.0,
                activeVehicleClass = offer.requiredVehicleClass,
                homeCityId = origin.id
            )
            repository.saveGuestProfile(updatedProfile)
            hasPushedInitialDriveState = false
            val updatedJobs = listOf(savedJob) + current.jobHistory
            emitGuestReadyState(
                profile = updatedProfile,
                jobs = updatedJobs,
                banner = "Contract signed: ${offer.cargoTitle}. Ready in ${origin.name}!"
            )
            (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                _uiState.value = latest.copy(selectedHubTab = HubTab.OVERVIEW)
            }
            return
        }

        val uid = Firebase.auth.currentUser?.uid ?: return
        val record = CareerJobRecord(
            userId = uid,
            originCityId = offer.originCityId,
            destinationCityId = offer.destinationCityId,
            cargoTitle = offer.cargoTitle,
            vehicleClass = offer.requiredVehicleClass,
            distanceKm = offer.distanceKm,
            payoutEur = offer.payoutEur,
            status = JobStatus.ACTIVE.wireValue
        )
        viewModelScope.launch {
            _uiState.value = current.copy(isSaving = true, statusBanner = null)
            val res = repository.acceptFreightJob(record)
            if (res.isSuccess) {
                repository.saveWorldProgress(
                    worldX = origin.worldX,
                    worldY = origin.worldY,
                    worldZ = origin.worldZ,
                    yawRad = 0.0,
                    fuelRatio = 1.0,
                    odometerKm = current.profile.odometerKm,
                    activeVehicleClass = offer.requiredVehicleClass,
                    bankEur = current.profile.bankEur,
                    xp = current.profile.xp,
                    level = current.profile.level,
                    homeCityId = origin.id
                )
                hasPushedInitialDriveState = false
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        selectedHubTab = HubTab.OVERVIEW,
                        statusBanner = "Contract signed: ${offer.cargoTitle}. Ready in ${origin.name}!",
                        isSaving = false
                    )
                }
            } else {
                (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                    _uiState.value = latest.copy(
                        statusBanner = res.exceptionOrNull()?.localizedMessage ?: "Failed to accept contract.",
                        isSaving = false
                    )
                }
            }
        }
    }

    fun cancelActiveJob() {
        val current = _uiState.value as? CareerUiState.Ready ?: return
        val job = current.activeJob ?: return
        if (current.isGuestMode) {
            val updatedJobs = repository.updateGuestJobStatus(job.id, JobStatus.CANCELLED)
            emitGuestReadyState(
                profile = current.profile,
                jobs = updatedJobs,
                banner = "Active freight contract cancelled."
            )
            return
        }
        viewModelScope.launch {
            _uiState.value = current.copy(isSaving = true)
            repository.updateJobStatus(job.id, JobStatus.CANCELLED)
            (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                _uiState.value = latest.copy(
                    statusBanner = "Active freight contract cancelled.",
                    isSaving = false
                )
            }
        }
    }

    fun saveControlSettings(
        steerMode: SteeringModeOption,
        pedalSwapLeftRight: Boolean,
        invertYAxis: Boolean,
        steerSensitivity: Double,
        steerNonLinearity: Double,
        steerDeadzone: Double,
        autoCenterSpeed: Double,
        targetFpsMode: Int,
        cameraPassMode: Int
    ) {
        val current = _uiState.value as? CareerUiState.Ready
        if (current != null && current.isGuestMode) {
            val updated = current.profile.copy(
                steerMode = steerMode.name,
                pedalSwapLeftRight = pedalSwapLeftRight,
                invertYAxis = invertYAxis,
                steerSensitivity = steerSensitivity.coerceIn(0.25, 3.0),
                steerNonLinearity = steerNonLinearity.coerceIn(0.0, 1.0),
                steerDeadzone = steerDeadzone.coerceIn(0.0, 0.25),
                autoCenterSpeed = autoCenterSpeed.coerceIn(0.1, 3.0),
                targetFpsMode = targetFpsMode.coerceIn(0, 2),
                cameraPassMode = cameraPassMode.coerceIn(0, 2)
            )
            repository.saveGuestProfile(updated)
            emitGuestReadyState(
                profile = updated,
                jobs = current.jobHistory,
                banner = "Control preferences saved locally."
            )
            pushControlSettingsToEngine(
                steerMode = steerMode,
                pedalSwap = pedalSwapLeftRight,
                invertY = invertYAxis,
                sens = steerSensitivity,
                nonLin01 = steerNonLinearity,
                deadzone = steerDeadzone,
                autoCenter = autoCenterSpeed,
                fpsMode = targetFpsMode,
                camPassMode = cameraPassMode
            )
            return
        }

        viewModelScope.launch {
            repository.updateControlSettings(
                steerMode = steerMode,
                pedalSwapLeftRight = pedalSwapLeftRight,
                invertYAxis = invertYAxis,
                steerSensitivity = steerSensitivity,
                steerNonLinearity = steerNonLinearity,
                steerDeadzone = steerDeadzone,
                autoCenterSpeed = autoCenterSpeed,
                targetFpsMode = targetFpsMode,
                cameraPassMode = cameraPassMode
            )
            pushControlSettingsToEngine(
                steerMode = steerMode,
                pedalSwap = pedalSwapLeftRight,
                invertY = invertYAxis,
                sens = steerSensitivity,
                nonLin01 = steerNonLinearity,
                deadzone = steerDeadzone,
                autoCenter = autoCenterSpeed,
                fpsMode = targetFpsMode,
                camPassMode = cameraPassMode
            )
        }
    }

    fun beginDrivingSession() {
        val ready = _uiState.value as? CareerUiState.Ready ?: return
        val p = ready.profile
        hasPushedInitialDriveState = false
        syncCareerStateToEngine(p)
        _isDrivingSession.value = true
    }

    fun syncCareerStateToEngine(p: DriverCareerProfile) {
        if (!hasPushedInitialDriveState) {
            hasPushedInitialDriveState = true
            engineBridge.inputRing.tryPush(
                InputActionType.SET_FLEET_CLASS,
                arg0 = 0.0,
                intArg = p.activeVehicleClass.coerceIn(0, 8)
            )
            val headingInt = (((Math.toDegrees(p.yawRad).roundToInt() % 360) + 360) % 360) + 1
            engineBridge.inputRing.tryPush(
                InputActionType.TELEPORT,
                arg0 = p.worldX,
                arg1 = p.worldY,
                arg2 = p.worldZ,
                intArg = headingInt
            )
            engineBridge.inputRing.tryPush(
                InputActionType.SET_FUEL_RATIO,
                arg0 = p.fuelRatio.coerceIn(0.02, 1.0)
            )
        }
        pushControlSettingsToEngine(
            steerMode = SteeringModeOption.safeParse(p.steerMode),
            pedalSwap = p.pedalSwapLeftRight,
            invertY = p.invertYAxis,
            sens = p.steerSensitivity,
            nonLin01 = p.steerNonLinearity,
            deadzone = p.steerDeadzone,
            autoCenter = p.autoCenterSpeed,
            fpsMode = p.targetFpsMode,
            camPassMode = p.cameraPassMode
        )
    }

    private fun pushControlSettingsToEngine(
        steerMode: SteeringModeOption,
        pedalSwap: Boolean,
        invertY: Boolean,
        sens: Double,
        nonLin01: Double,
        deadzone: Double,
        autoCenter: Double,
        fpsMode: Int,
        camPassMode: Int
    ) {
        val modeBits = (steerMode.nativeOrdinal and 0xF) or
            ((if (pedalSwap) 1 else 0) shl 8) or
            ((if (invertY) 1 else 0) shl 9)
        engineBridge.inputRing.tryPush(
            InputActionType.APPLY_CONTROL_MODES,
            intArg = modeBits
        )
        val nativeNonLin = 1.0 + nonLin01.coerceIn(0.0, 1.0) * 2.0
        engineBridge.inputRing.tryPush(
            InputActionType.APPLY_CONTROL_TUNING,
            arg0 = sens.coerceIn(0.25, 2.5),
            arg1 = nativeNonLin,
            arg2 = deadzone.coerceIn(0.0, 0.25),
            intArg = (autoCenter.coerceIn(0.5, 3.0) * 100.0).roundToInt()
        )
        engineBridge.inputRing.tryPush(InputActionType.SET_TARGET_FPS_MODE, intArg = fpsMode.coerceIn(0, 2))
        engineBridge.inputRing.tryPush(InputActionType.SET_CAMERA_PASS_MODE, intArg = camPassMode.coerceIn(0, 2))
    }

    fun exitDriveAndSaveCareer(onSavedAndExited: () -> Unit = {}) {
        if (!_isDrivingSession.value) return
        engineBridge.inputRing.tryPush(InputActionType.ACK_EXIT_TO_HUB)
        _isDrivingSession.value = false
        val snap = _telemetry.value
        val ready = _uiState.value as? CareerUiState.Ready
        if (ready == null) {
            onSavedAndExited()
            return
        }
        viewModelScope.launch {
            persistTelemetrySnapshot(ready, snap, saveSettingsToo = true)
            onSavedAndExited()
        }
    }

    private fun startTelemetryMonitor() {
        telemetryLoopJob?.cancel()
        telemetryLoopJob = viewModelScope.launch {
            while (isActive) {
                val snap = engineBridge.readLatestTelemetry()
                _telemetry.value = snap

                if (_isDrivingSession.value) {
                    if (snap.exitToHubRequested) {
                        exitDriveAndSaveCareer()
                    } else {
                        val ready = _uiState.value as? CareerUiState.Ready
                        val nowMs = System.currentTimeMillis()
                        if (ready != null && nowMs - lastAutoCloudSaveMs >= 20_000L) {
                            lastAutoCloudSaveMs = nowMs
                            persistTelemetrySnapshot(ready, snap, saveSettingsToo = false)
                        }
                    }
                }
                delay(100L)
            }
        }
    }

    private suspend fun persistTelemetrySnapshot(
        ready: CareerUiState.Ready,
        snap: TelemetrySnapshot,
        saveSettingsToo: Boolean
    ) {
        val currentEngineTripKm = snap.tripDistanceKm.toDouble().coerceAtLeast(0.0)
        val deltaKm = (currentEngineTripKm - lastSyncedEngineTripKm).coerceAtLeast(0.0)
        lastSyncedEngineTripKm = currentEngineTripKm

        val p = ready.profile
        val newOdometerKm = (p.odometerKm + deltaKm).coerceIn(0.0, 10_000_000.0)
        val liveX = snap.camWorldX
        val liveY = snap.groundY.toDouble().coerceIn(-500.0, 15000.0)
        val liveZ = snap.camWorldZ

        var updatedJobs = ready.jobHistory
        val job = ready.activeJob
        val eval = PanEuropeanCatalog.evaluateCareerStep(
            liveX = liveX,
            liveZ = liveZ,
            deltaKm = deltaKm,
            prevFuelRatio = p.fuelRatio,
            engineFuelRatio = snap.fuelRatio.toDouble(),
            prevBankEur = p.bankEur,
            prevXp = p.xp,
            activeDestCityId = job?.destinationCityId ?: "",
            activeJobDistKm = job?.distanceKm ?: 0.0,
            activeJobPayoutEur = job?.payoutEur ?: 0L
        )

        var newBank = eval.bankEur
        var newXp = eval.xp
        var newLevel = eval.level
        val newFuel = eval.fuelRatio
        var banner: String? = null

        if (job != null && eval.delivered) {
            val completeOk = if (ready.isGuestMode) {
                updatedJobs = repository.updateGuestJobStatus(job.id, JobStatus.COMPLETED)
                true
            } else {
                repository.updateJobStatus(job.id, JobStatus.COMPLETED).isSuccess
            }
            if (completeOk) {
                banner = "Delivery completed in ${eval.destCityName}! +€${job.payoutEur}"
            } else {
                newBank = p.bankEur
                newXp = p.xp
                newLevel = p.level
            }
        }

        val liveVehicleClass = snap.activeVehicleDrivableIdx.coerceIn(0, 8)
        val clampedYaw = snap.playerYawRad.toDouble().coerceIn(-100.0, 100.0)

        if (ready.isGuestMode) {
            val steerOpt = SteeringModeOption.entries.firstOrNull {
                it.nativeOrdinal == snap.steeringMode
            } ?: SteeringModeOption.safeParse(p.steerMode)
            val nonLin01 = ((snap.steeringNonLinearity - 1.0) / 2.0).coerceIn(0.0, 1.0)
            val updated = p.copy(
                worldX = liveX,
                worldY = liveY,
                worldZ = liveZ,
                yawRad = clampedYaw,
                fuelRatio = newFuel,
                odometerKm = newOdometerKm,
                activeVehicleClass = liveVehicleClass,
                bankEur = newBank,
                xp = newXp,
                level = newLevel,
                homeCityId = eval.nearestCityId,
                steerMode = if (saveSettingsToo) steerOpt.name else p.steerMode,
                pedalSwapLeftRight = if (saveSettingsToo) snap.pedalSwapLeftRight else p.pedalSwapLeftRight,
                invertYAxis = if (saveSettingsToo) snap.invertYAxis else p.invertYAxis,
                steerSensitivity = if (saveSettingsToo) snap.steeringSensitivity.toDouble() else p.steerSensitivity,
                steerNonLinearity = if (saveSettingsToo) nonLin01 else p.steerNonLinearity,
                steerDeadzone = if (saveSettingsToo) snap.deadzone.toDouble() else p.steerDeadzone,
                autoCenterSpeed = if (saveSettingsToo) snap.autoCenterSpeed.toDouble() else p.autoCenterSpeed,
                targetFpsMode = if (saveSettingsToo) snap.targetFpsMode.ordinal else p.targetFpsMode,
                cameraPassMode = if (saveSettingsToo) snap.cameraPassMode.ordinal else p.cameraPassMode
            )
            repository.saveGuestProfile(updated)
            emitGuestReadyState(updated, updatedJobs, banner)
            return
        }

        repository.saveWorldProgress(
            worldX = liveX,
            worldY = liveY,
            worldZ = liveZ,
            yawRad = clampedYaw,
            fuelRatio = newFuel,
            odometerKm = newOdometerKm,
            activeVehicleClass = liveVehicleClass,
            bankEur = newBank,
            xp = newXp,
            level = newLevel,
            homeCityId = eval.nearestCityId
        )

        if (saveSettingsToo) {
            val steerOpt = SteeringModeOption.entries.firstOrNull {
                it.nativeOrdinal == snap.steeringMode
            } ?: SteeringModeOption.safeParse(p.steerMode)
            val nonLin01 = ((snap.steeringNonLinearity - 1.0) / 2.0).coerceIn(0.0, 1.0)
            repository.updateControlSettings(
                steerMode = steerOpt,
                pedalSwapLeftRight = snap.pedalSwapLeftRight,
                invertYAxis = snap.invertYAxis,
                steerSensitivity = snap.steeringSensitivity.toDouble(),
                steerNonLinearity = nonLin01,
                steerDeadzone = snap.deadzone.toDouble(),
                autoCenterSpeed = snap.autoCenterSpeed.toDouble(),
                targetFpsMode = snap.targetFpsMode.ordinal,
                cameraPassMode = snap.cameraPassMode.ordinal
            )
        }

        if (banner != null) {
            (_uiState.value as? CareerUiState.Ready)?.let { latest ->
                _uiState.value = latest.copy(statusBanner = banner)
            }
        }
    }

    fun signOut() {
        profileJob?.cancel()
        profileJob = null
        _isDrivingSession.value = false
        hasPushedInitialDriveState = false

        val ready = _uiState.value as? CareerUiState.Ready
        if (ready?.isGuestMode == true) {
            repository.clearGuestSession()
            _uiState.value = CareerUiState.NeedsOnboarding(isSignedIn = false)
            return
        }

        AuthManager.signOut(
            credentialManager = credentialManager,
            scope = viewModelScope,
            onBeforeSignOut = {
                if (ready != null) {
                    persistTelemetrySnapshot(ready, _telemetry.value, saveSettingsToo = true)
                }
            },
            onSignOutComplete = {
                _uiState.value = CareerUiState.NeedsOnboarding(isSignedIn = false)
            }
        )
    }

    fun dismissBanner() {
        val ready = _uiState.value as? CareerUiState.Ready ?: return
        _uiState.value = ready.copy(statusBanner = null)
    }

    override fun onCleared() {
        telemetryLoopJob?.cancel()
        profileJob?.cancel()
        super.onCleared()
    }
}
