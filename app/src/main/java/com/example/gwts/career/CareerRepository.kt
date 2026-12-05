package com.example.gwts.career

import android.app.Activity
import android.content.Context
import android.util.Log
import androidx.credentials.ClearCredentialStateRequest
import androidx.credentials.CredentialManager
import androidx.credentials.CustomCredential
import androidx.credentials.GetCredentialRequest
import androidx.credentials.exceptions.GetCredentialCancellationException
import com.example.R
import com.google.android.libraries.identity.googleid.GetGoogleIdOption
import com.google.android.libraries.identity.googleid.GetSignInWithGoogleOption
import com.google.android.libraries.identity.googleid.GoogleIdTokenCredential
import com.google.android.libraries.identity.googleid.GoogleIdTokenCredential.Companion.TYPE_GOOGLE_ID_TOKEN_CREDENTIAL
import com.google.firebase.Firebase
import com.google.firebase.auth.GoogleAuthProvider
import com.google.firebase.auth.auth
import com.google.firebase.firestore.DocumentSnapshot
import com.google.firebase.firestore.FieldValue
import com.google.firebase.firestore.FirebaseFirestore
import com.google.firebase.firestore.FirebaseFirestoreException
import com.google.firebase.firestore.Query
import com.google.firebase.firestore.snapshots
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.NonCancellable
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.flow.emitAll
import kotlinx.coroutines.flow.flow
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch
import kotlinx.coroutines.tasks.await
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject

enum class OperationType(val value: String) {
    CREATE("create"),
    UPDATE("update"),
    DELETE("delete"),
    LIST("list"),
    GET("get"),
    WRITE("write"),
}

fun handleFirestoreError(
    exception: Throwable,
    operationType: OperationType,
    path: String?
): String {
    val causes = generateSequence(exception) { it.cause }
    val rootError = causes.firstOrNull { it is FirebaseFirestoreException }
        ?: causes.firstOrNull { it !is CancellationException }
        ?: exception

    val currentUser = try {
        Firebase.auth.currentUser
    } catch (_: Throwable) {
        null
    }

    val providerInfoList = currentUser?.providerData?.map { provider ->
        JSONObject().apply {
            put("providerId", provider.providerId)
            put("email", provider.email)
        }
    } ?: emptyList()

    val authInfoJson = JSONObject().apply {
        put("userId", currentUser?.uid)
        put("email", currentUser?.email)
        put("emailVerified", currentUser?.isEmailVerified)
        put("tenantId", currentUser?.tenantId)
        put("providerInfo", JSONArray(providerInfoList))
    }

    val errorInfoJson = JSONObject().apply {
        put("error", rootError.message ?: rootError.toString())
        put("operationType", operationType.value)
        put("path", path)
        put("authInfo", authInfoJson)
    }

    val jsonString = errorInfoJson.toString()
    Log.e("FirestoreError", "Firestore Error: $jsonString")
    return jsonString
}

object AuthManager {
    private const val TAG = "Auth"

    fun attemptAutoSignIn(
        context: Context,
        credentialManager: CredentialManager,
        scope: CoroutineScope,
        onAuthSuccess: () -> Unit,
        onUnauthenticated: () -> Unit
    ) {
        if (Firebase.auth.currentUser != null) {
            onAuthSuccess()
            return
        }
        val clientId = try {
            context.getString(R.string.default_web_client_id)
        } catch (_: Exception) {
            onUnauthenticated()
            return
        }
        val googleIdOption = GetGoogleIdOption.Builder()
            .setFilterByAuthorizedAccounts(true)
            .setServerClientId(clientId)
            .setAutoSelectEnabled(true)
            .build()
        val request = GetCredentialRequest.Builder()
            .addCredentialOption(googleIdOption)
            .build()

        scope.launch {
            try {
                val activity = context as? Activity
                val cred = credentialManager.getCredential(activity ?: context, request).credential
                if (cred is CustomCredential && cred.type == TYPE_GOOGLE_ID_TOKEN_CREDENTIAL) {
                    val token = GoogleIdTokenCredential.createFrom(cred.data).idToken
                    Firebase.auth.signInWithCredential(GoogleAuthProvider.getCredential(token, null)).await()
                    onAuthSuccess()
                } else {
                    onUnauthenticated()
                }
            } catch (_: Exception) {
                onUnauthenticated()
            }
        }
    }

    fun onGoogleSignInClicked(
        context: Context,
        credentialManager: CredentialManager,
        scope: CoroutineScope,
        onAuthSuccess: () -> Unit,
        onAuthError: (String) -> Unit,
        onAuthCancelled: () -> Unit = {}
    ) {
        val clientId = try {
            context.getString(R.string.default_web_client_id)
        } catch (_: Exception) {
            onAuthError("Google Sign-In configuration missing: default_web_client_id not found")
            return
        }
        val signInOption = GetSignInWithGoogleOption.Builder(serverClientId = clientId).build()
        val request = GetCredentialRequest.Builder()
            .addCredentialOption(signInOption)
            .build()

        scope.launch {
            try {
                val activity = context as? Activity
                val cred = credentialManager.getCredential(activity ?: context, request).credential
                if (cred is CustomCredential && cred.type == TYPE_GOOGLE_ID_TOKEN_CREDENTIAL) {
                    val token = GoogleIdTokenCredential.createFrom(cred.data).idToken
                    Firebase.auth.signInWithCredential(GoogleAuthProvider.getCredential(token, null)).await()
                    onAuthSuccess()
                } else {
                    onAuthError("Unexpected credential type returned by Credential Manager")
                }
            } catch (e: GetCredentialCancellationException) {
                Log.w(TAG, "Google Sign-In flow cancelled or dismissed: ${e.message}", e)
                onAuthCancelled()
            } catch (e: Exception) {
                Log.e(TAG, "Google Sign-In failed", e)
                onAuthError(e.localizedMessage ?: "Google Sign-In failed")
            }
        }
    }

    fun signOut(
        credentialManager: CredentialManager,
        scope: CoroutineScope,
        onBeforeSignOut: suspend () -> Unit = {},
        onSignOutComplete: () -> Unit = {}
    ) {
        scope.launch {
            withContext(NonCancellable) {
                try {
                    onBeforeSignOut()
                } catch (_: Exception) {
                }
                try {
                    credentialManager.clearCredentialState(ClearCredentialStateRequest())
                } catch (e: Exception) {
                    Log.w(TAG, "Failed to clear credential state: ${e.message}")
                } finally {
                    Firebase.auth.signOut()
                    onSignOutComplete()
                }
            }
        }
    }
}

class CareerRepository(
    private val db: FirebaseFirestore,
    private val appContext: Context? = null
) {

    constructor(context: Context) : this(
        db = FirebaseFirestore.getInstance(
            context.applicationContext.getString(R.string.firestore_database_id)
        ),
        appContext = context.applicationContext
    )

    private val auth = Firebase.auth
    private val guestPrefs by lazy {
        appContext?.getSharedPreferences("gwts_guest_career", Context.MODE_PRIVATE)
    }

    fun isGuestActive(): Boolean =
        guestPrefs?.getBoolean("is_guest_active", false) == true && loadGuestProfile() != null

    fun saveGuestProfile(profile: DriverCareerProfile) {
        val prefs = guestPrefs ?: return
        val json = org.json.JSONObject().apply {
            put("userId", GUEST_USER_ID)
            put("driverName", profile.driverName.trim().take(32))
            put("companyName", profile.companyName.trim().take(40))
            put("companyEmblem", CompanyEmblem.safeParse(profile.companyEmblem).name)
            put("homeCityId", profile.homeCityId.trim().take(32))
            put("activeVehicleClass", profile.activeVehicleClass.coerceIn(0, 8))
            put("bankEur", profile.bankEur.coerceIn(0L, 1_000_000_000L))
            put("xp", profile.xp.coerceIn(0L, 100_000_000L))
            put("level", profile.level.coerceIn(1, 200))
            put("odometerKm", profile.odometerKm.coerceIn(0.0, 10_000_000.0))
            put("worldX", profile.worldX.coerceIn(-50000.0, 50000.0))
            put("worldY", profile.worldY.coerceIn(-500.0, 15000.0))
            put("worldZ", profile.worldZ.coerceIn(-50000.0, 50000.0))
            put("yawRad", profile.yawRad.coerceIn(-100.0, 100.0))
            put("fuelRatio", profile.fuelRatio.coerceIn(0.02, 1.0))
            put("steerMode", SteeringModeOption.safeParse(profile.steerMode).name)
            put("pedalSwapLeftRight", profile.pedalSwapLeftRight)
            put("invertYAxis", profile.invertYAxis)
            put("steerSensitivity", profile.steerSensitivity.coerceIn(0.25, 3.0))
            put("steerNonLinearity", profile.steerNonLinearity.coerceIn(0.0, 1.0))
            put("steerDeadzone", profile.steerDeadzone.coerceIn(0.0, 0.25))
            put("autoCenterSpeed", profile.autoCenterSpeed.coerceIn(0.1, 3.0))
            put("targetFpsMode", profile.targetFpsMode.coerceIn(0, 2))
            put("cameraPassMode", profile.cameraPassMode.coerceIn(0, 2))
        }
        prefs.edit().putBoolean("is_guest_active", true).putString("guest_profile_json", json.toString()).apply()
    }

    fun loadGuestProfile(): DriverCareerProfile? {
        val raw = guestPrefs?.getString("guest_profile_json", null) ?: return null
        return try {
            val obj = org.json.JSONObject(raw)
            val driver = obj.optString("driverName", "")
            val company = obj.optString("companyName", "")
            if (driver.isBlank() || company.isBlank()) return null
            DriverCareerProfile(
                userId = GUEST_USER_ID,
                driverName = driver,
                companyName = company,
                companyEmblem = CompanyEmblem.safeParse(obj.optString("companyEmblem")).name,
                homeCityId = obj.optString("homeCityId", "paris"),
                activeVehicleClass = obj.optInt("activeVehicleClass", 0).coerceIn(0, 8),
                bankEur = obj.optLong("bankEur", 25000L),
                xp = obj.optLong("xp", 0L),
                level = obj.optInt("level", 1).coerceIn(1, 200),
                odometerKm = obj.optDouble("odometerKm", 0.0),
                worldX = obj.optDouble("worldX", 0.0),
                worldY = obj.optDouble("worldY", 14.0),
                worldZ = obj.optDouble("worldZ", 0.0),
                yawRad = obj.optDouble("yawRad", 0.0),
                fuelRatio = obj.optDouble("fuelRatio", 1.0).coerceIn(0.02, 1.0),
                steerMode = SteeringModeOption.safeParse(obj.optString("steerMode")).name,
                pedalSwapLeftRight = obj.optBoolean("pedalSwapLeftRight", false),
                invertYAxis = obj.optBoolean("invertYAxis", false),
                steerSensitivity = obj.optDouble("steerSensitivity", 1.0),
                steerNonLinearity = obj.optDouble("steerNonLinearity", 0.30),
                steerDeadzone = obj.optDouble("steerDeadzone", 0.08),
                autoCenterSpeed = obj.optDouble("autoCenterSpeed", 1.6),
                targetFpsMode = obj.optInt("targetFpsMode", 1).coerceIn(0, 2),
                cameraPassMode = obj.optInt("cameraPassMode", 0).coerceIn(0, 2)
            )
        } catch (_: Exception) {
            null
        }
    }

    fun loadGuestJobs(): List<CareerJobRecord> {
        val raw = guestPrefs?.getString("guest_jobs_json", null) ?: return emptyList()
        return try {
            val arr = org.json.JSONArray(raw)
            buildList {
                for (i in 0 until arr.length()) {
                    val o = arr.optJSONObject(i) ?: continue
                    add(
                        CareerJobRecord(
                            id = o.optString("id", "guest_job_$i"),
                            userId = GUEST_USER_ID,
                            originCityId = o.optString("originCityId", "paris"),
                            destinationCityId = o.optString("destinationCityId", "berlin"),
                            cargoTitle = o.optString("cargoTitle", ""),
                            vehicleClass = o.optInt("vehicleClass", 0).coerceIn(0, 8),
                            distanceKm = o.optDouble("distanceKm", 100.0),
                            payoutEur = o.optLong("payoutEur", 500L),
                            status = JobStatus.safeParse(o.optString("status")).wireValue
                        )
                    )
                }
            }
        } catch (_: Exception) {
            emptyList()
        }
    }

    fun saveGuestJobs(jobs: List<CareerJobRecord>) {
        val prefs = guestPrefs ?: return
        val arr = org.json.JSONArray()
        jobs.take(25).forEach { job ->
            arr.put(
                org.json.JSONObject().apply {
                    put("id", job.id)
                    put("originCityId", job.originCityId)
                    put("destinationCityId", job.destinationCityId)
                    put("cargoTitle", job.cargoTitle)
                    put("vehicleClass", job.vehicleClass.coerceIn(0, 8))
                    put("distanceKm", job.distanceKm)
                    put("payoutEur", job.payoutEur)
                    put("status", JobStatus.safeParse(job.status).wireValue)
                }
            )
        }
        prefs.edit().putString("guest_jobs_json", arr.toString()).apply()
    }

    fun addGuestJob(job: CareerJobRecord): CareerJobRecord {
        val existing = loadGuestJobs().toMutableList()
        val saved = job.copy(
            id = if (job.id.isBlank()) "guest_job_${System.currentTimeMillis()}" else job.id,
            userId = GUEST_USER_ID
        )
        existing.add(0, saved)
        saveGuestJobs(existing)
        return saved
    }

    fun updateGuestJobStatus(jobId: String, status: JobStatus): List<CareerJobRecord> {
        val updated = loadGuestJobs().map { if (it.id == jobId) it.copy(status = status.wireValue) else it }
        saveGuestJobs(updated)
        return updated
    }

    fun clearGuestSession() {
        guestPrefs?.edit()?.clear()?.apply()
    }

    companion object {
        const val GUEST_USER_ID = "guest_local"
    }

    private fun requireUserId(): String {
        val uid = auth.currentUser?.uid
        if (uid.isNullOrBlank()) {
            throw IllegalStateException("Google Sign-In required before accessing career cloud save.")
        }
        return uid
    }

    fun observeCareerProfile(userId: String): Flow<DriverCareerProfile?> = flow {
        if (userId.isBlank() || auth.currentUser?.uid != userId) {
            emit(null)
            return@flow
        }
        val path = "users/$userId"
        emitAll(
            db.collection("users").document(userId)
                .snapshots()
                .map { snapshot ->
                    if (snapshot.exists()) {
                        snapshot.toObject(
                            DriverCareerProfile::class.java,
                            DocumentSnapshot.ServerTimestampBehavior.ESTIMATE
                        )
                    } else {
                        null
                    }
                }
                .catch { error ->
                    val firestoreError = generateSequence(error) { it.cause }
                        .filterIsInstance<FirebaseFirestoreException>()
                        .firstOrNull()
                    if (firestoreError == null && error is CancellationException) throw error
                    val ex = firestoreError ?: (error as? Exception)
                    if (ex != null && auth.currentUser?.uid == userId) {
                        handleFirestoreError(ex, OperationType.GET, path)
                    }
                    throw error
                }
        )
    }

    fun observeJobs(userId: String): Flow<List<CareerJobRecord>> = flow {
        if (userId.isBlank() || auth.currentUser?.uid != userId) {
            emit(emptyList())
            return@flow
        }
        val path = "users/$userId/jobs"
        emitAll(
            db.collection("users").document(userId).collection("jobs")
                .orderBy("createdAt", Query.Direction.DESCENDING)
                .limit(25)
                .snapshots()
                .map { snapshot ->
                    snapshot.toObjects(
                        CareerJobRecord::class.java,
                        DocumentSnapshot.ServerTimestampBehavior.ESTIMATE
                    )
                }
                .catch { error ->
                    val firestoreError = generateSequence(error) { it.cause }
                        .filterIsInstance<FirebaseFirestoreException>()
                        .firstOrNull()
                    if (firestoreError == null && error is CancellationException) throw error
                    val ex = firestoreError ?: (error as? Exception)
                    if (ex != null && auth.currentUser?.uid == userId) {
                        handleFirestoreError(ex, OperationType.LIST, path)
                    }
                    throw error
                }
        )
    }

    suspend fun createCareerProfile(profile: DriverCareerProfile): Result<Unit> {
        var docPath = "users/${auth.currentUser?.uid ?: "unauthenticated"}"
        return try {
            val uid = requireUserId()
            require(profile.driverName.trim().length in 2..32) {
                "Driver name must be 2 to 32 characters"
            }
            require(profile.companyName.trim().length in 2..40) {
                "Company name must be 2 to 40 characters"
            }
            val docRef = db.collection("users").document(uid)
            docPath = docRef.path
            docRef.set(profile.toCreateMap(uid)).await()
            Result.success(Unit)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.CREATE, docPath)
            Result.failure(e)
        }
    }

    suspend fun saveWorldProgress(
        worldX: Double,
        worldY: Double,
        worldZ: Double,
        yawRad: Double,
        fuelRatio: Double,
        odometerKm: Double,
        activeVehicleClass: Int,
        bankEur: Long,
        xp: Long,
        level: Int,
        homeCityId: String
    ): Result<Unit> {
        var docPath = "users/${auth.currentUser?.uid ?: "unauthenticated"}"
        return try {
            val uid = requireUserId()
            val docRef = db.collection("users").document(uid)
            docPath = docRef.path
            docRef.update(
                mapOf(
                    "worldX" to worldX.coerceIn(-50000.0, 50000.0),
                    "worldY" to worldY.coerceIn(-500.0, 15000.0),
                    "worldZ" to worldZ.coerceIn(-50000.0, 50000.0),
                    "yawRad" to yawRad.coerceIn(-100.0, 100.0),
                    "fuelRatio" to fuelRatio.coerceIn(0.0, 1.0),
                    "odometerKm" to odometerKm.coerceIn(0.0, 10_000_000.0),
                    "activeVehicleClass" to activeVehicleClass.coerceIn(0, 8),
                    "bankEur" to bankEur.coerceIn(0L, 1_000_000_000L),
                    "xp" to xp.coerceIn(0L, 100_000_000L),
                    "level" to level.coerceIn(1, 200),
                    "homeCityId" to homeCityId.trim().take(32),
                    "updatedAt" to FieldValue.serverTimestamp()
                )
            ).await()
            Result.success(Unit)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.UPDATE, docPath)
            Result.failure(e)
        }
    }

    suspend fun updateControlSettings(
        steerMode: SteeringModeOption,
        pedalSwapLeftRight: Boolean,
        invertYAxis: Boolean,
        steerSensitivity: Double,
        steerNonLinearity: Double,
        steerDeadzone: Double,
        autoCenterSpeed: Double,
        targetFpsMode: Int,
        cameraPassMode: Int
    ): Result<Unit> {
        var docPath = "users/${auth.currentUser?.uid ?: "unauthenticated"}"
        return try {
            val uid = requireUserId()
            val docRef = db.collection("users").document(uid)
            docPath = docRef.path
            docRef.update(
                mapOf(
                    "steerMode" to steerMode.name,
                    "pedalSwapLeftRight" to pedalSwapLeftRight,
                    "invertYAxis" to invertYAxis,
                    "steerSensitivity" to steerSensitivity.coerceIn(0.25, 3.0),
                    "steerNonLinearity" to steerNonLinearity.coerceIn(0.0, 1.0),
                    "steerDeadzone" to steerDeadzone.coerceIn(0.0, 0.25),
                    "autoCenterSpeed" to autoCenterSpeed.coerceIn(0.1, 3.0),
                    "targetFpsMode" to targetFpsMode.coerceIn(0, 2),
                    "cameraPassMode" to cameraPassMode.coerceIn(0, 2),
                    "updatedAt" to FieldValue.serverTimestamp()
                )
            ).await()
            Result.success(Unit)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.UPDATE, docPath)
            Result.failure(e)
        }
    }

    suspend fun acceptFreightJob(job: CareerJobRecord): Result<String> {
        var docPath = "users/${auth.currentUser?.uid ?: "unauthenticated"}/jobs"
        return try {
            val uid = requireUserId()
            require(job.cargoTitle.trim().length in 2..80) { "Invalid cargo title" }
            val docRef = db.collection("users").document(uid).collection("jobs").document()
            docPath = docRef.path
            docRef.set(job.toCreateMap(uid)).await()
            Result.success(docRef.id)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.CREATE, docPath)
            Result.failure(e)
        }
    }

    suspend fun updateJobStatus(jobId: String, status: JobStatus): Result<Unit> {
        var docPath = "users/${auth.currentUser?.uid ?: "unauthenticated"}/jobs/$jobId"
        return try {
            val uid = requireUserId()
            require(jobId.isNotBlank()) { "Job ID required" }
            val docRef = db.collection("users").document(uid).collection("jobs").document(jobId)
            docPath = docRef.path
            docRef.update(
                mapOf(
                    "status" to status.wireValue,
                    "updatedAt" to FieldValue.serverTimestamp()
                )
            ).await()
            Result.success(Unit)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.UPDATE, docPath)
            Result.failure(e)
        }
    }

    suspend fun fetchCareerProfileOnce(userId: String): DriverCareerProfile? {
        if (userId.isBlank() || auth.currentUser?.uid != userId) return null
        val path = "users/$userId"
        return try {
            val snap = db.collection("users").document(userId).get().await()
            if (snap.exists()) {
                snap.toObject(
                    DriverCareerProfile::class.java,
                    DocumentSnapshot.ServerTimestampBehavior.ESTIMATE
                )
            } else {
                null
            }
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.GET, path)
            null
        }
    }

    suspend fun migrateGuestCareer(
        guestProfile: DriverCareerProfile,
        guestJobs: List<CareerJobRecord>
    ): Result<Unit> {
        var docPath = "users/${auth.currentUser?.uid ?: "unauthenticated"}"
        return try {
            val uid = requireUserId()
            val userRef = db.collection("users").document(uid)
            docPath = userRef.path
            userRef.set(guestProfile.copy(userId = uid).toCreateMap(uid)).await()

            guestJobs.take(20).forEach { job ->
                val jobRef = userRef.collection("jobs").document()
                docPath = jobRef.path
                val payload = mapOf(
                    "userId" to uid,
                    "originCityId" to job.originCityId.trim().take(32),
                    "destinationCityId" to job.destinationCityId.trim().take(32),
                    "cargoTitle" to job.cargoTitle.trim().take(80),
                    "vehicleClass" to job.vehicleClass.coerceIn(0, 8),
                    "distanceKm" to job.distanceKm.coerceIn(1.0, 25000.0),
                    "payoutEur" to job.payoutEur.coerceIn(1L, 5_000_000L),
                    "status" to JobStatus.safeParse(job.status).wireValue,
                    "createdAt" to FieldValue.serverTimestamp(),
                    "updatedAt" to FieldValue.serverTimestamp()
                )
                jobRef.set(payload).await()
            }
            Result.success(Unit)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.CREATE, docPath)
            Result.failure(e)
        }
    }
}
