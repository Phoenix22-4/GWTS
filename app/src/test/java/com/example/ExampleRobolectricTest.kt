package com.example

import android.content.Context
import androidx.test.core.app.ApplicationProvider
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.InputActionType
import com.example.gwts.career.CareerSaveRecord
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [36], qualifiers = "w960dp-h540dp-land")
class ExampleRobolectricTest {

    @Test
    fun `read string from context`() {
        val context = ApplicationProvider.getApplicationContext<Context>()
        val appName = context.getString(R.string.app_name)
        assertEquals("GWTS", appName)
    }

    @Test
    fun `career save record roundtrips cleanly between JSON and Firestore field map`() {
        val rawJson = JSONObject().apply {
            put("driverName", "Alex Mercer")
            put("driverAge", 31)
            put("driverCountry", "FRANCE")
            put("hiringCompany", "EUROHAUL")
            put("companyName", "EUROHAUL LOGISTICS")
            put("startingCity", "Paris")
            put("emblemId", 5)
            put("balanceEur", 245000L)
            put("xp", 1250)
            put("level", 3)
            put("jobsCompleted", 4)
            put("ownedMask", 3)
            put("activeVehicleClass", 1)
            put("worldX", -9800.0)
            put("worldY", 42.5)
            put("worldZ", -1600.0)
            put("worldYawDeg", 125.0)
            put("steeringMode", 2)
            put("pedalSwap", false)
            put("invertY", true)
            put("steeringSensitivity", 1.35)
            put("targetFpsMode", 2)
            put("cameraPassMode", 1)
            put("weatherPreset", 2)
        }.toString()

        val record = CareerSaveRecord.fromJson(rawJson, uid = "uid_test_123")
        assertEquals("Alex Mercer", record.driverName)
        assertEquals(31L, record.driverAge)
        assertEquals("FRANCE", record.driverCountry)
        assertEquals("EUROHAUL LOGISTICS", record.companyName)
        assertEquals("Paris", record.startingCity)
        assertEquals(5L, record.emblemId)
        assertEquals(245000L, record.balanceEur)
        assertTrue(record.invertY)
        assertFalse(record.pedalSwap)

        val nativeJson = JSONObject(record.toNativeJson(companyFounded = true))
        assertTrue(nativeJson.getBoolean("companyFounded"))
        assertEquals("Alex Mercer", nativeJson.getString("driverName"))
        assertEquals(5, nativeJson.getInt("emblemId"))
        assertEquals(245000L, nativeJson.getLong("balanceEur"))

        val fieldMap = record.toMutableFieldMap()
        assertEquals("Paris", fieldMap["startingCity"])
        assertEquals(5L, fieldMap["emblemId"])
    }

    @Test
    fun `engine bridge queues tilt and touch inputs cleanly`() {
        val bridge = EngineBridge()
        assertTrue(bridge.inputRing.tryPush(InputActionType.TILT_STEER_INPUT, arg0 = 0.42))
        assertTrue(bridge.inputRing.tryPush(InputActionType.TOUCH_DOWN, arg0 = 320.0, arg1 = 500.0, intArg = 1))

        val drained = mutableListOf<InputActionType>()
        bridge.inputRing.drainAll { drained.add(it.type) }
        assertEquals(listOf(InputActionType.TILT_STEER_INPUT, InputActionType.TOUCH_DOWN), drained)
    }
}
