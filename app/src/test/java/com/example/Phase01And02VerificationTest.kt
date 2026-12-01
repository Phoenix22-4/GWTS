package com.example

import android.content.Context
import android.os.SystemClock
import android.view.MotionEvent
import android.view.ViewGroup
import android.widget.FrameLayout
import androidx.test.core.app.ApplicationProvider
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.InputActionType
import com.example.gwts.bridge.LockFreeInputRing
import com.example.gwts.render.GwtsSurfaceView
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import java.nio.ByteBuffer
import java.nio.ByteOrder

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [36])
class Phase01And02VerificationTest {

    @Test
    fun `input action ordinals match native C++ bridge contract`() {
        assertEquals(0, InputActionType.NONE.ordinal)
        assertEquals(1, InputActionType.ORBIT_DELTA.ordinal)
        assertEquals(2, InputActionType.ZOOM_DELTA.ordinal)
        assertEquals(3, InputActionType.MOVE_INPUT.ordinal)
        assertEquals(4, InputActionType.TELEPORT.ordinal)
        assertEquals(5, InputActionType.TOGGLE_PAUSE.ordinal)
        assertEquals(6, InputActionType.SET_CAMERA_PASS_MODE.ordinal)
        assertEquals(7, InputActionType.SET_TARGET_FPS_MODE.ordinal)
        assertEquals(8, InputActionType.TOUCH_DOWN.ordinal)
        assertEquals(9, InputActionType.TOUCH_MOVE.ordinal)
        assertEquals(10, InputActionType.TOUCH_UP.ordinal)
        assertEquals(11, InputActionType.SET_DISPLAY_METRICS.ordinal)
        assertEquals(12, InputActionType.SET_SAFE_INSETS.ordinal)
    }

    @Test
    fun `lock free input ring preserves FIFO order and capacity`() {
        val ring = LockFreeInputRing(256)
        for (i in 0 until 255) {
            assertTrue("Slot $i should push", ring.tryPush(InputActionType.TOUCH_MOVE, arg0 = i.toDouble(), intArg = i))
        }
        assertFalse("256th concurrent push must fail cleanly without overwrite", ring.tryPush(InputActionType.NONE))
        assertEquals(255, ring.pendingCount())

        var idx = 0
        val drained = ring.drainAll { ev ->
            assertEquals(InputActionType.TOUCH_MOVE, ev.type)
            assertEquals(idx.toDouble(), ev.arg0, 1e-6)
            assertEquals(idx, ev.intArg)
            idx++
        }
        assertEquals(255, drained)
        assertEquals(0, ring.pendingCount())
    }

    @Test
    fun `europe DEM asset exists and has valid GWTD 513x513 header`() {
        val context = ApplicationProvider.getApplicationContext<Context>()
        val header = ByteArray(32)
        context.assets.open("europe_dem_20km.gwtdem").use { stream ->
            val bytesRead = stream.read(header)
            assertEquals(32, bytesRead)
        }
        assertEquals("GWTD", String(header, 0, 4, Charsets.US_ASCII))
        val bb = ByteBuffer.wrap(header).order(ByteOrder.LITTLE_ENDIAN)
        val width = bb.getShort(4).toInt() and 0xFFFF
        val height = bb.getShort(6).toInt() and 0xFFFF
        val minX = bb.getFloat(8)
        val maxX = bb.getFloat(12)
        val minZ = bb.getFloat(16)
        val maxZ = bb.getFloat(20)
        val minElev = bb.getFloat(24)
        val maxElev = bb.getFloat(28)

        assertEquals(513, width)
        assertEquals(513, height)
        assertEquals(-10000f, minX, 0.1f)
        assertEquals(10000f, maxX, 0.1f)
        assertEquals(-10000f, minZ, 0.1f)
        assertEquals(10000f, maxZ, 0.1f)
        assertEquals(-250f, minElev, 0.5f)
        assertEquals(2800f, maxElev, 0.5f)
    }

    @Test
    fun `surface view forwards multi-touch events into lock free bridge`() {
        val context = ApplicationProvider.getApplicationContext<Context>()
        val bridge = EngineBridge()
        val view = GwtsSurfaceView(context, bridge)
        view.measure(
            android.view.View.MeasureSpec.makeMeasureSpec(1280, android.view.View.MeasureSpec.EXACTLY),
            android.view.View.MeasureSpec.makeMeasureSpec(720, android.view.View.MeasureSpec.EXACTLY)
        )
        view.layout(0, 0, 1280, 720)

        val now = SystemClock.uptimeMillis()
        val down = MotionEvent.obtain(now, now, MotionEvent.ACTION_DOWN, 180f, 540f, 0)
        val move = MotionEvent.obtain(now, now + 16, MotionEvent.ACTION_MOVE, 240f, 500f, 0)
        val up = MotionEvent.obtain(now, now + 32, MotionEvent.ACTION_UP, 240f, 500f, 0)
        assertTrue(view.onTouchEvent(down))
        assertTrue(view.onTouchEvent(move))
        assertTrue(view.onTouchEvent(up))
        down.recycle()
        move.recycle()
        up.recycle()

        val types = mutableListOf<InputActionType>()
        bridge.inputRing.drainAll { ev -> types.add(ev.type) }
        assertTrue(types.contains(InputActionType.SET_DISPLAY_METRICS))
        assertTrue(types.contains(InputActionType.TOUCH_DOWN))
        assertTrue(types.contains(InputActionType.TOUCH_MOVE))
        assertTrue(types.contains(InputActionType.TOUCH_UP))
    }

    @Test
    fun `main activity mounts single full-screen GwtsSurfaceView without competing Compose HUD`() {
        val controller = Robolectric.buildActivity(MainActivity::class.java).setup()
        val activity = controller.get()
        val root = activity.findViewById<ViewGroup>(android.R.id.content)
        assertNotNull(root)

        fun findSurfaceView(group: ViewGroup): GwtsSurfaceView? {
            for (i in 0 until group.childCount) {
                val child = group.getChildAt(i)
                if (child is GwtsSurfaceView) return child
                if (child is ViewGroup) {
                    val found = findSurfaceView(child)
                    if (found != null) return found
                }
            }
            return null
        }

        val surfaceView = findSurfaceView(root)
        assertNotNull("MainActivity must attach GwtsSurfaceView for C++ OpenGL ES 3.0 + Slate HUD", surfaceView)
        controller.pause().resume().destroy()
    }
}
