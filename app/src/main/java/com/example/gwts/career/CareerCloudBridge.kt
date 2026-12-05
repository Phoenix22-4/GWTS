package com.example.gwts.career

import android.app.Activity
import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Rect
import android.graphics.Typeface
import android.util.Log
import androidx.annotation.Keep
import androidx.credentials.ClearCredentialStateRequest
import androidx.credentials.CredentialManager
import androidx.credentials.CustomCredential
import androidx.credentials.GetCredentialRequest
import androidx.credentials.exceptions.GetCredentialCancellationException
import com.example.R
import com.example.gwts.bridge.GwtsNativeEngine
import com.google.android.gms.tasks.Task
import com.google.android.libraries.identity.googleid.GetGoogleIdOption
import com.google.android.libraries.identity.googleid.GetSignInWithGoogleOption
import com.google.android.libraries.identity.googleid.GoogleIdTokenCredential
import com.google.android.libraries.identity.googleid.GoogleIdTokenCredential.Companion.TYPE_GOOGLE_ID_TOKEN_CREDENTIAL
import com.google.firebase.Firebase
import com.google.firebase.FirebaseApp
import com.google.firebase.Timestamp
import com.google.firebase.auth.FirebaseAuth
import com.google.firebase.auth.GoogleAuthProvider
import com.google.firebase.auth.auth
import com.google.firebase.firestore.DocumentId
import com.google.firebase.firestore.DocumentSnapshot
import com.google.firebase.firestore.FieldValue
import com.google.firebase.firestore.FirebaseFirestore
import com.google.firebase.firestore.FirebaseFirestoreException
import com.google.firebase.firestore.IgnoreExtraProperties
import com.google.firebase.firestore.ServerTimestamp
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.NonCancellable
import kotlinx.coroutines.launch
import kotlinx.coroutines.suspendCancellableCoroutine
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import kotlin.coroutines.resume
import kotlin.coroutines.resumeWithException

enum class OperationType(val value: String) {
    CREATE("create"),
    UPDATE("update"),
    DELETE("delete"),
    LIST("list"),
    GET("get"),
    WRITE("write"),
}

@Keep
@IgnoreExtraProperties
data class CareerSaveRecord(
    @DocumentId val id: String = "",
    val uid: String = "",
    val driverName: String = "DRIVER",
    val driverAge: Long = 28L,
    val driverCountry: String = "GERMANY",
    val hiringCompany: String = "EUROTRANS LOGISTICS",
    val companyName: String = "EUROTRANS LOGISTICS",
    val startingCity: String = "Metro Central",
    val emblemId: Long = 0L,
    val balanceEur: Long = 180000L,
    val xp: Long = 0L,
    val level: Long = 1L,
    val jobsCompleted: Long = 0L,
    val ownedMask: Long = 0L,
    val activeVehicleClass: Long = 0L,
    val worldX: Double = -525.0,
    val worldY: Double = 14.0,
    val worldZ: Double = 210.0,
    val worldYawDeg: Double = 0.0,
    val steeringMode: Long = 2L,
    val pedalSwap: Boolean = false,
    val invertY: Boolean = false,
    val steeringSensitivity: Double = 1.0,
    val targetFpsMode: Long = 1L,
    val cameraPassMode: Long = 0L,
    val weatherPreset: Long = 0L,
    @ServerTimestamp val createdAt: Timestamp? = null,
    @ServerTimestamp val updatedAt: Timestamp? = null,
) {
    fun toNativeJson(companyFounded: Boolean = true): String {
        return JSONObject().apply {
            put("companyFounded", companyFounded)
            put("driverName", driverName)
            put("driverAge", driverAge.toInt())
            put("driverCountry", driverCountry)
            put("hiringCompany", hiringCompany)
            put("companyName", companyName)
            put("startingCity", startingCity)
            put("emblemId", emblemId.toInt())
            put("balanceEur", balanceEur)
            put("xp", xp.toInt())
            put("level", level.toInt())
            put("jobsCompleted", jobsCompleted.toInt())
            put("ownedMask", ownedMask.toInt())
            put("activeVehicleClass", activeVehicleClass.toInt())
            put("worldX", worldX)
            put("worldY", worldY)
            put("worldZ", worldZ)
            put("worldYawDeg", worldYawDeg)
            put("steeringMode", steeringMode.toInt())
            put("pedalSwap", pedalSwap)
            put("invertY", invertY)
            put("steeringSensitivity", steeringSensitivity)
            put("targetFpsMode", targetFpsMode.toInt())
            put("cameraPassMode", cameraPassMode.toInt())
            put("weatherPreset", weatherPreset.toInt())
        }.toString()
    }

    fun toMutableFieldMap(): Map<String, Any> {
        return mapOf(
            "driverName" to driverName.trim().ifEmpty { "DRIVER" }.take(48),
            "driverAge" to driverAge.coerceIn(18L, 99L),
            "driverCountry" to driverCountry.trim().ifEmpty { "GERMANY" }.take(48),
            "hiringCompany" to hiringCompany.trim().ifEmpty { "EUROTRANS LOGISTICS" }.take(64),
            "companyName" to companyName.trim().ifEmpty { "EUROTRANS LOGISTICS" }.take(64),
            "startingCity" to startingCity.trim().ifEmpty { "Metro Central" }.take(48),
            "emblemId" to emblemId.coerceIn(0L, 15L),
            "balanceEur" to balanceEur.coerceIn(0L, 1_000_000_000L),
            "xp" to xp.coerceIn(0L, 100_000_000L),
            "level" to level.coerceIn(1L, 999L),
            "jobsCompleted" to jobsCompleted.coerceIn(0L, 1_000_000L),
            "ownedMask" to ownedMask.coerceIn(0L, 65535L),
            "activeVehicleClass" to activeVehicleClass.coerceIn(0L, 9L),
            "worldX" to worldX.coerceIn(-40000.0, 40000.0),
            "worldY" to worldY.coerceIn(-500.0, 10000.0),
            "worldZ" to worldZ.coerceIn(-40000.0, 40000.0),
            "worldYawDeg" to worldYawDeg.coerceIn(-360.0, 360.0),
            "steeringMode" to steeringMode.coerceIn(0L, 2L),
            "pedalSwap" to pedalSwap,
            "invertY" to invertY,
            "steeringSensitivity" to steeringSensitivity.coerceIn(0.25, 3.0),
            "targetFpsMode" to targetFpsMode.coerceIn(0L, 2L),
            "cameraPassMode" to cameraPassMode.coerceIn(0L, 2L),
            "weatherPreset" to weatherPreset.coerceIn(0L, 5L),
            "updatedAt" to FieldValue.serverTimestamp(),
        )
    }

    companion object {
        fun fromJson(json: String, uid: String): CareerSaveRecord {
            val obj = JSONObject(json)
            return CareerSaveRecord(
                uid = uid,
                driverName = obj.optString("driverName", "DRIVER").trim().ifEmpty { "DRIVER" }.take(48),
                driverAge = obj.optLong("driverAge", 28L).coerceIn(18L, 99L),
                driverCountry = obj.optString("driverCountry", "GERMANY").trim().ifEmpty { "GERMANY" }.take(48),
                hiringCompany = obj.optString("hiringCompany", "EUROTRANS LOGISTICS").trim().ifEmpty { "EUROTRANS LOGISTICS" }.take(64),
                companyName = obj.optString("companyName", "EUROTRANS LOGISTICS").trim().ifEmpty { "EUROTRANS LOGISTICS" }.take(64),
                startingCity = obj.optString("startingCity", "Metro Central").trim().ifEmpty { "Metro Central" }.take(48),
                emblemId = obj.optLong("emblemId", 0L).coerceIn(0L, 15L),
                balanceEur = obj.optLong("balanceEur", 180000L).coerceIn(0L, 1_000_000_000L),
                xp = obj.optLong("xp", 0L).coerceIn(0L, 100_000_000L),
                level = obj.optLong("level", 1L).coerceIn(1L, 999L),
                jobsCompleted = obj.optLong("jobsCompleted", 0L).coerceIn(0L, 1_000_000L),
                ownedMask = obj.optLong("ownedMask", 0L).coerceIn(0L, 65535L),
                activeVehicleClass = obj.optLong("activeVehicleClass", 0L).coerceIn(0L, 9L),
                worldX = obj.optDouble("worldX", -525.0).coerceIn(-40000.0, 40000.0),
                worldY = obj.optDouble("worldY", 14.0).coerceIn(-500.0, 10000.0),
                worldZ = obj.optDouble("worldZ", 210.0).coerceIn(-40000.0, 40000.0),
                worldYawDeg = obj.optDouble("worldYawDeg", 0.0).coerceIn(-360.0, 360.0),
                steeringMode = obj.optLong("steeringMode", 2L).coerceIn(0L, 2L),
                pedalSwap = obj.optBoolean("pedalSwap", false),
                invertY = obj.optBoolean("invertY", false),
                steeringSensitivity = obj.optDouble("steeringSensitivity", 1.0).coerceIn(0.25, 3.0),
                targetFpsMode = obj.optLong("targetFpsMode", 1L).coerceIn(0L, 2L),
                cameraPassMode = obj.optLong("cameraPassMode", 0L).coerceIn(0L, 2L),
                weatherPreset = obj.optLong("weatherPreset", 0L).coerceIn(0L, 5L),
            )
        }
    }
}

class CareerCloudBridge(
    private val activity: Activity,
    private val scope: CoroutineScope,
    private val rendererHandleProvider: () -> Long,
) {
    private val appContext: Context = activity.applicationContext
    private val credentialManager: CredentialManager? by lazy {
        runCatching { CredentialManager.create(appContext) }.getOrNull()
    }
    private fun ensureFirebaseApp(): Boolean {
        if (FirebaseApp.getApps(appContext).isNotEmpty()) return true
        return runCatching { FirebaseApp.initializeApp(appContext) != null }.getOrDefault(false)
    }
    private val auth: FirebaseAuth? by lazy {
        if (ensureFirebaseApp()) runCatching { Firebase.auth }.getOrNull() else null
    }
    private val db: FirebaseFirestore? by lazy {
        if (ensureFirebaseApp()) {
            runCatching {
                FirebaseFirestore.getInstance(appContext.getString(R.string.firestore_database_id))
            }.getOrNull()
        } else {
            null
        }
    }
    private val localSaveFile: File = File(appContext.filesDir, LOCAL_CAREER_FILE)

    fun initializeAsync() {
        scope.launch(Dispatchers.IO) {
            uploadSplashTexture()
            uploadFontAtlas()
            val localJson = readLocalSaveJson()
            val currentUser = auth?.currentUser
            if (currentUser != null) {
                syncUserAndCareerToNative(localJson)
            } else {
                val silentSuccess = attemptAutoSignInInternal()
                if (silentSuccess) {
                    syncUserAndCareerToNative(readLocalSaveJson())
                } else {
                    pushAuthStateToNative(hasSave = localJson != null)
                    if (localJson != null) {
                        val handle = rendererHandleProvider()
                        if (handle != 0L) {
                            GwtsNativeEngine.nativeApplyCareerJson(handle, localJson)
                        }
                    }
                }
            }
        }
    }

    fun handleNativeAction(action: String) {
        when {
            action == "GOOGLE_SIGNIN" -> launchInteractiveGoogleSignIn()
            action == "SIGN_OUT" -> performSignOut()
            action == "RESET_CAREER" -> performResetCareer()
            action.startsWith("SAVE_CAREER:") -> {
                val json = action.removePrefix("SAVE_CAREER:")
                scope.launch(Dispatchers.IO) {
                    saveCareerJson(json)
                }
            }
        }
    }

    fun saveOnPause() {
        val handle = rendererHandleProvider()
        if (handle == 0L) return
        val json = GwtsNativeEngine.nativeRequestCareerSnapshotJson(handle)
        if (json.isNotBlank()) {
            scope.launch(Dispatchers.IO) {
                saveCareerJson(json)
            }
        }
    }

    private fun uploadSplashTexture() {
        val handle = rendererHandleProvider()
        if (handle == 0L) return
        val opts = BitmapFactory.Options().apply {
            inPreferredConfig = Bitmap.Config.ARGB_8888
            inSampleSize = 2
        }
        val decoded = BitmapFactory.decodeResource(
            appContext.resources,
            R.drawable.img_splash_transit_1796370431609,
            opts
        ) ?: return
        val maxW = 1024
        val maxH = 576
        val aspect = decoded.width.toFloat() / decoded.height.coerceAtLeast(1).toFloat()
        val targetW = maxW.coerceAtMost((maxH * aspect).toInt().coerceAtLeast(1))
        val targetH = (targetW / aspect).toInt().coerceAtLeast(1)
        val scaled = if (decoded.width > targetW || decoded.height > targetH) {
            Bitmap.createScaledBitmap(decoded, targetW, targetH, true).also {
                if (it !== decoded) decoded.recycle()
            }
        } else {
            decoded
        }
        val w = scaled.width
        val h = scaled.height
        val argb = IntArray(w * h)
        scaled.getPixels(argb, 0, w, 0, 0, w, h)
        scaled.recycle()

        val rgba = ByteArray(w * h * 4)
        var dst = 0
        for (px in argb) {
            rgba[dst++] = ((px ushr 16) and 0xFF).toByte()
            rgba[dst++] = ((px ushr 8) and 0xFF).toByte()
            rgba[dst++] = (px and 0xFF).toByte()
            rgba[dst++] = ((px ushr 24) and 0xFF).toByte()
        }
        GwtsNativeEngine.nativeSetSplashRgba(handle, rgba, w, h)
    }

    private fun uploadFontAtlas() {
        val handle = rendererHandleProvider()
        if (handle == 0L) return

        val cell = 64
        val texW = 16 * cell // 1024
        val texH = 8 * cell  // 512 -> 1:2 ratio matching 16 cols x 8 rows square cells in gwts_slate_hud.cpp
        val bmp = Bitmap.createBitmap(texW, texH, Bitmap.Config.ARGB_8888)
        bmp.eraseColor(Color.TRANSPARENT)

        val canvas = Canvas(bmp)
        val paint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            typeface = Typeface.create("sans-serif-condensed", Typeface.BOLD)
            color = Color.WHITE
            textSize = 42f
        }
        val capRect = Rect()
        paint.getTextBounds("H", 0, 1, capRect)
        val capHeightPx = capRect.height().toFloat().coerceAtLeast(24f)
        val padLeft = 8f
        val padTop = 15f

        val advances = FloatArray(96)
        advances[95] = (capHeightPx / cell.toFloat()).coerceIn(0.25f, 0.85f)

        for (idx in 0 until 95) {
            val chStr = (32 + idx).toChar().toString()
            advances[idx] = (paint.measureText(chStr) / capHeightPx).coerceIn(0.15f, 1.45f)
            if (idx == 0) continue
            val col = idx % 16
            val row = idx / 16
            val cellX = col * cell.toFloat()
            val cellY = row * cell.toFloat()
            val baseline = cellY + padTop - capRect.top.toFloat()
            canvas.drawText(chStr, cellX + padLeft, baseline, paint)
        }

        val argb = IntArray(texW * texH)
        bmp.getPixels(argb, 0, texW, 0, 0, texW, texH)
        bmp.recycle()

        val rgba = ByteArray(texW * texH * 4)
        var dst = 0
        for (px in argb) {
            rgba[dst++] = ((px ushr 16) and 0xFF).toByte()
            rgba[dst++] = ((px ushr 8) and 0xFF).toByte()
            rgba[dst++] = (px and 0xFF).toByte()
            rgba[dst++] = ((px ushr 24) and 0xFF).toByte()
        }
        GwtsNativeEngine.nativeSetFontAtlasRgba(handle, rgba, texW, texH, advances)
    }

    private suspend fun attemptAutoSignInInternal(): Boolean {
        val firebaseAuth = auth ?: return false
        val cm = credentialManager ?: return false
        if (firebaseAuth.currentUser != null) return true
        val clientId = try {
            appContext.getString(R.string.default_web_client_id)
        } catch (_: Exception) {
            return false
        }
        val googleIdOption = GetGoogleIdOption.Builder()
            .setFilterByAuthorizedAccounts(true)
            .setServerClientId(clientId)
            .setAutoSelectEnabled(true)
            .build()
        val request = GetCredentialRequest.Builder()
            .addCredentialOption(googleIdOption)
            .build()
        return try {
            val cred = cm.getCredential(activity, request).credential
            if (cred is CustomCredential && cred.type == TYPE_GOOGLE_ID_TOKEN_CREDENTIAL) {
                val token = GoogleIdTokenCredential.createFrom(cred.data).idToken
                firebaseAuth.signInWithCredential(GoogleAuthProvider.getCredential(token, null)).awaitTask()
                true
            } else {
                false
            }
        } catch (_: Exception) {
            false
        }
    }

    fun launchInteractiveGoogleSignIn() {
        val firebaseAuth = auth ?: return
        val cm = credentialManager ?: return
        val clientId = try {
            appContext.getString(R.string.default_web_client_id)
        } catch (e: Exception) {
            Log.e("Auth", "Google Sign-In configuration missing: default_web_client_id not found", e)
            return
        }
        val signInOption = GetSignInWithGoogleOption.Builder(serverClientId = clientId).build()
        val request = GetCredentialRequest.Builder().addCredentialOption(signInOption).build()
        scope.launch {
            try {
                val cred = cm.getCredential(activity, request).credential
                if (cred is CustomCredential && cred.type == TYPE_GOOGLE_ID_TOKEN_CREDENTIAL) {
                    val token = GoogleIdTokenCredential.createFrom(cred.data).idToken
                    firebaseAuth.signInWithCredential(GoogleAuthProvider.getCredential(token, null)).awaitTask()
                    withContext(Dispatchers.IO) {
                        syncUserAndCareerToNative(readLocalSaveJson())
                    }
                } else {
                    Log.w("Auth", "Unexpected credential type returned from Google Sign-In")
                }
            } catch (e: GetCredentialCancellationException) {
                Log.w("Auth", "Google Sign-In flow cancelled or dismissed: ${e.message}", e)
                withContext(Dispatchers.IO) {
                    pushAuthStateToNative(hasSave = readLocalSaveJson() != null)
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                Log.e("Auth", "Google Sign-In failed", e)
                withContext(Dispatchers.IO) {
                    pushAuthStateToNative(hasSave = readLocalSaveJson() != null)
                }
            }
        }
    }

    private fun performSignOut() {
        scope.launch {
            withContext(NonCancellable) {
                try {
                    credentialManager?.clearCredentialState(ClearCredentialStateRequest())
                } catch (e: Exception) {
                    Log.w("Auth", "Failed to clear credential state: ${e.message}")
                } finally {
                    auth?.signOut()
                    pushAuthStateToNative(hasSave = readLocalSaveJson() != null)
                }
            }
        }
    }

    private fun performResetCareer() {
        scope.launch(Dispatchers.IO) {
            deleteLocalSave()
            val uid = auth?.currentUser?.uid
            val firestore = db
            if (!uid.isNullOrBlank() && firestore != null) {
                val path = "users/$uid/career/$CAREER_DOC_ID"
                try {
                    firestore.collection("users").document(uid)
                        .collection("career").document(CAREER_DOC_ID)
                        .delete()
                        .awaitTask()
                } catch (e: CancellationException) {
                    throw e
                } catch (e: Exception) {
                    handleFirestoreError(e, OperationType.DELETE, path)
                }
            }
            pushAuthStateToNative(hasSave = false)
        }
    }

    private suspend fun syncUserAndCareerToNative(localJsonFallback: String?) {
        val cloudRecord = loadFromCloudInternal().getOrNull()
        val effectiveJson = cloudRecord?.toNativeJson(companyFounded = true) ?: localJsonFallback
        if (cloudRecord != null && effectiveJson != null) {
            writeLocalSaveJson(effectiveJson)
        }
        val handle = rendererHandleProvider()
        if (handle != 0L) {
            if (effectiveJson != null) {
                GwtsNativeEngine.nativeApplyCareerJson(handle, effectiveJson)
            } else if (localJsonFallback != null && auth?.currentUser != null) {
                // Migrate guest local progress up to the newly signed-in Google user's cloud save
                saveCareerJson(localJsonFallback)
            }
        }
        pushAuthStateToNative(hasSave = effectiveJson != null)
    }

    private suspend fun loadFromCloudInternal(): Result<CareerSaveRecord?> {
        val uid = auth?.currentUser?.uid
        val firestore = db
        if (uid.isNullOrBlank() || firestore == null) return Result.success(null)
        val path = "users/$uid/career/$CAREER_DOC_ID"
        return try {
            val snap = firestore.collection("users").document(uid)
                .collection("career").document(CAREER_DOC_ID)
                .get()
                .awaitTask()
            if (!snap.exists()) {
                Result.success(null)
            } else {
                val rec = snap.toObject(
                    CareerSaveRecord::class.java,
                    DocumentSnapshot.ServerTimestampBehavior.ESTIMATE
                )
                Result.success(rec)
            }
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.GET, path)
            Result.failure(e)
        }
    }

    private suspend fun saveCareerJson(json: String): Result<Unit> {
        writeLocalSaveJson(json)
        val uid = auth?.currentUser?.uid
        val firestore = db
        if (uid.isNullOrBlank() || firestore == null) {
            pushAuthStateToNative(hasSave = true)
            return Result.success(Unit)
        }
        val path = "users/$uid/career/$CAREER_DOC_ID"
        return try {
            val record = CareerSaveRecord.fromJson(json, uid)
            val docRef = firestore.collection("users").document(uid)
                .collection("career").document(CAREER_DOC_ID)
            val existing = docRef.get().awaitTask()
            if (existing.exists()) {
                docRef.update(record.toMutableFieldMap()).awaitTask()
            } else {
                val createPayload = record.toMutableFieldMap().toMutableMap().apply {
                    put("uid", uid)
                    put("createdAt", FieldValue.serverTimestamp())
                }
                docRef.set(createPayload).awaitTask()
            }
            pushAuthStateToNative(hasSave = true)
            Result.success(Unit)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Exception) {
            handleFirestoreError(e, OperationType.WRITE, path)
            Result.failure(e)
        }
    }

    private fun pushAuthStateToNative(hasSave: Boolean) {
        val handle = rendererHandleProvider()
        if (handle == 0L) return
        val user = auth?.currentUser
        GwtsNativeEngine.nativeSetAuthState(
            handle,
            signedIn = (user != null),
            uid = user?.uid ?: "",
            displayName = user?.displayName ?: (user?.email ?: ""),
            hasSave = hasSave
        )
    }

    private fun readLocalSaveJson(): String? {
        return try {
            if (!localSaveFile.exists()) null
            else localSaveFile.readText().takeIf { it.isNotBlank() }
        } catch (_: Exception) {
            null
        }
    }

    private fun writeLocalSaveJson(json: String) {
        try {
            localSaveFile.writeText(json)
        } catch (e: Exception) {
            Log.w("CareerCloudBridge", "Local career write skipped: ${e.message}")
        }
    }

    private fun deleteLocalSave() {
        try {
            if (localSaveFile.exists()) {
                localSaveFile.delete()
            }
        } catch (e: Exception) {
            Log.w("CareerCloudBridge", "Local career delete skipped: ${e.message}")
        }
    }

    private fun handleFirestoreError(
        exception: Throwable,
        operationType: OperationType,
        path: String?,
    ): String {
        val causes = generateSequence(exception) { it.cause }
        val rootError = causes.firstOrNull { it is FirebaseFirestoreException }
            ?: causes.firstOrNull { it !is CancellationException }
            ?: exception

        val currentUser = auth?.currentUser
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

    private suspend fun <T> Task<T>.awaitTask(): T = suspendCancellableCoroutine { cont ->
        addOnSuccessListener { result ->
            if (cont.isActive) cont.resume(result)
        }
        addOnFailureListener { exc ->
            if (cont.isActive) cont.resumeWithException(exc)
        }
        addOnCanceledListener {
            cont.cancel()
        }
    }

    companion object {
        private const val CAREER_DOC_ID = "primary"
        private const val LOCAL_CAREER_FILE = "gwts_career_save.json"
    }
}
