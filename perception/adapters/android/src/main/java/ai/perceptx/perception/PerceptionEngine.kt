package ai.perceptx.perception

import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import androidx.camera.core.ImageProxy
import org.json.JSONObject
import java.io.Closeable
import kotlin.math.cos
import kotlin.math.sin

/**
 * PerceptX Perception on Android: the same C++ core as iOS and Linux (SLAM, world model,
 * navigation), fed by CameraX frames and the phone's gravity + gyroscope sensors.
 * No ARCore needed. Call [process] from ONE thread (the CameraX analyzer executor).
 *
 * Usage:
 *   val eng = PerceptionEngine("""{"camera":{"height_m":0.30},"robot":{"id":"flamy_shell"}}""")
 *   val imu = ImuSource(sensorManager).also { it.start() }
 *   imageAnalysis.setAnalyzer(executor) { img -> eng.process(img, intrinsics, imu, sensorOrientationDeg); img.close() }
 *   val cmd = eng.navCommand(System.nanoTime())   // 5-10 Hz -> robot adapter (FWP1 DRIVE with ttl)
 */
class PerceptionEngine(configJson: String = "{}") : Closeable {
    private var handle: Long = nativeCreate(configJson)

    init {
        require(handle != 0L) { "PerceptionEngine: config rejected" }
    }

    /** Full-frame camera intrinsics in pixels (from CameraCharacteristics LENS_INTRINSIC_CALIBRATION or a calibration). */
    data class Intrinsics(val fx: Double, val fy: Double, val cx: Double, val cy: Double)

    data class NavCommand(val v: Double, val w: Double, val ttlMs: Int, val active: Boolean, val status: Int)

    /** Feed one YUV_420_888 frame. Returns the tracking state (0 init, 1 tracking, 2 limited, 3 lost, 4 relocalizing). */
    fun process(image: ImageProxy, k: Intrinsics, imu: ImuSource?, sensorOrientationDeg: Int,
                outWidth: Int = 320, outHeight: Int = 240, cameraHeightM: Double = 0.0): Int {
        val y = image.planes[0]
        val u = image.planes[1]
        val uv = if (u.pixelStride == 2) u.buffer else null   // semi-planar: U buffer is interleaved CbCr
        val g = imu?.gravityDown?.let { deviceToCamera(it, sensorOrientationDeg) }
        val w = imu?.gyro?.let { deviceToCamera(it, sensorOrientationDeg) }
        return nativeProcess(handle, image.imageInfo.timestamp, y.buffer, image.width, image.height, y.rowStride,
            uv, u.rowStride, outWidth, outHeight, k.fx, k.fy, k.cx, k.cy, g, w, cameraHeightM)
    }

    fun json(what: String): JSONObject = JSONObject(nativeJson(handle, what))
    fun setGoal(goal: JSONObject): Int = nativeSetGoal(handle, goal.toString())
    fun addPlace(name: String): Int = nativeAddPlace(handle, name)
    fun save(dir: String): Int = nativeSave(handle, dir)
    fun load(dir: String): Int = nativeLoad(handle, dir)

    fun navCommand(nowNs: Long): NavCommand {
        val o = DoubleArray(5)
        nativeNavCommand(handle, nowNs, o)
        return NavCommand(o[0], o[1], o[2].toInt(), o[3] != 0.0, o[4].toInt())
    }

    override fun close() {
        if (handle != 0L) nativeDestroy(handle)
        handle = 0L
    }

    companion object {
        init { System.loadLibrary("px_perception") }

        /**
         * Device frame (natural orientation: x right, y up, z out of the screen) -> back-camera
         * optical frame (x right, y down in the SENSOR image, z out of the back). The sensor image is
         * rotated by SENSOR_ORIENTATION (clockwise) relative to the natural orientation.
         */
        fun deviceToCamera(v: DoubleArray, sensorOrientationDeg: Int): DoubleArray {
            // orientation 0: x_c = x_d, y_c = -y_d, z_c = -z_d
            val x0 = v[0]; val y0 = -v[1]; val z0 = -v[2]
            val a = Math.toRadians(sensorOrientationDeg.toDouble())
            // the image axes turn with the sensor: rotate (x, y) about the optical axis
            return doubleArrayOf(cos(a) * x0 + sin(a) * y0, -sin(a) * x0 + cos(a) * y0, z0)
        }

        @JvmStatic private external fun nativeCreate(cfg: String): Long
        @JvmStatic private external fun nativeDestroy(h: Long)
        @JvmStatic private external fun nativeProcess(h: Long, tNs: Long, y: java.nio.ByteBuffer, w: Int, hgt: Int, yStride: Int,
                                                      uv: java.nio.ByteBuffer?, uvStride: Int, outW: Int, outH: Int,
                                                      fx: Double, fy: Double, cx: Double, cy: Double,
                                                      gravity: DoubleArray?, gyro: DoubleArray?, cameraHeight: Double): Int
        @JvmStatic private external fun nativeJson(h: Long, what: String): String
        @JvmStatic private external fun nativeSetGoal(h: Long, goal: String): Int
        @JvmStatic private external fun nativeAddPlace(h: Long, name: String): Int
        @JvmStatic private external fun nativeNavCommand(h: Long, now: Long, out: DoubleArray)
        @JvmStatic private external fun nativeSave(h: Long, dir: String): Int
        @JvmStatic private external fun nativeLoad(h: Long, dir: String): Int
    }
}

/** Gravity ("down", unit) and gyro (rad/s) in the device frame, from the phone's own sensors. */
class ImuSource(private val sm: SensorManager) : SensorEventListener {
    @Volatile var gravityDown: DoubleArray? = null; private set
    @Volatile var gyro: DoubleArray? = null; private set

    fun start() {
        sm.getDefaultSensor(Sensor.TYPE_GRAVITY)?.let { sm.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
        sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE)?.let { sm.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
    }

    fun stop() = sm.unregisterListener(this)

    override fun onSensorChanged(e: SensorEvent) {
        when (e.sensor.type) {
            // TYPE_GRAVITY points up (like an accelerometer at rest): "down" is its negative.
            Sensor.TYPE_GRAVITY -> {
                val n = kotlin.math.sqrt((e.values[0] * e.values[0] + e.values[1] * e.values[1] + e.values[2] * e.values[2]).toDouble())
                if (n > 1e-3) gravityDown = doubleArrayOf(-e.values[0] / n, -e.values[1] / n, -e.values[2] / n)
            }
            Sensor.TYPE_GYROSCOPE -> gyro = doubleArrayOf(e.values[0].toDouble(), e.values[1].toDouble(), e.values[2].toDouble())
        }
    }

    override fun onAccuracyChanged(s: Sensor?, a: Int) {}
}
