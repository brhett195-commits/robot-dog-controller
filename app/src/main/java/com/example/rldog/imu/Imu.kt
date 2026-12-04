package com.example.rldog.imu

import kotlin.math.abs

/** One reading, all in the dog's body axes (x forward, y left, z up). */
class ImuSample {
    val gravity = doubleArrayOf(0.0, 0.0, -1.0)
    val gyro = DoubleArray(3)
    val accG = doubleArrayOf(0.0, 0.0, 1.0)
    /** How old the stalest of the three sensors' newest values is. Long.MAX_VALUE until all three have reported. */
    var ageNs = Long.MAX_VALUE
}

class SensorInfo(val present: Boolean, val name: String, val hz: Double)

class SensorsInfo(val gyro: SensorInfo, val gravity: SensorInfo, val accel: SensorInfo)

interface ImuSource {
    /** The newest reading of each sensor, turned into body axes. */
    fun read(into: ImuSample, nowNs: Long)
    fun info(): SensorsInfo
    var mount: Mount
}

/**
 * How the phone sits on the dog. The phone's axes: x to the right of the screen, y to its top, z out of the screen.
 * [front] and [left] say which phone axis is the dog's front and left: 1, 2, 3 for phone x, y, z, negative when
 * reversed. Up follows from those two, so this is always a true rotation.
 * Default: flat, screen up, top of the phone toward the dog's front (body x = phone y, body y = -phone x, body z = phone z).
 */
data class Mount(val front: Int = 2, val left: Int = -1) {
    val valid get() = abs(front) in 1..3 && abs(left) in 1..3 && abs(front) != abs(left)

    private val rows: Array<DoubleArray> = run {
        val x = axis(front)
        val y = axis(left)
        arrayOf(x, y, cross(x, y))
    }

    /** Phone axes to body axes. */
    fun rotate(phone: DoubleArray, body: DoubleArray) {
        for (r in 0 until 3) {
            val row = rows[r]
            body[r] = row[0] * phone[0] + row[1] * phone[1] + row[2] * phone[2]
        }
    }

    companion object {
        class Preset(val id: String, val label: String, val mount: Mount)

        val PRESETS = listOf(
            Preset("flat_up_front", "Flat, screen up, top of the phone toward the dog's front", Mount(2, -1)),
            Preset("flat_up_back", "Flat, screen up, top of the phone toward the dog's back", Mount(-2, 1)),
            Preset("flat_up_left", "Flat, screen up, top of the phone toward the dog's left", Mount(1, 2)),
            Preset("flat_up_right", "Flat, screen up, top of the phone toward the dog's right", Mount(-1, -2)),
            Preset("flat_down_front", "Flat, screen down, top of the phone toward the dog's front", Mount(2, 1)),
            Preset("upright_screen_front", "Upright, top up, screen facing forward", Mount(3, 1)),
            Preset("upright_screen_back", "Upright, top up, screen facing back", Mount(-3, -1)),
        )

        private fun axis(a: Int) = DoubleArray(3).also { if (abs(a) in 1..3) it[abs(a) - 1] = if (a > 0) 1.0 else -1.0 }

        private fun cross(a: DoubleArray, b: DoubleArray) = doubleArrayOf(
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        )
    }
}

/** The brief's conversions, each followed by the mount's rotation into body axes. */
object ImuMath {
    const val G = 9.81

    /** gravity = -(TYPE_GRAVITY) / 9.81: Android reads +9.81 on the axis pointing up, the policy wants (0, 0, -1) level. */
    fun gravity(raw: DoubleArray, mount: Mount, scratch: DoubleArray, body: DoubleArray) {
        for (i in 0 until 3) scratch[i] = -raw[i] / G
        mount.rotate(scratch, body)
    }

    /** acc_g = TYPE_ACCELEROMETER / 9.81: level and still (0, 0, +1). */
    fun accG(raw: DoubleArray, mount: Mount, scratch: DoubleArray, body: DoubleArray) {
        for (i in 0 until 3) scratch[i] = raw[i] / G
        mount.rotate(scratch, body)
    }

    /** gyro = TYPE_GYROSCOPE, rad/s. */
    fun gyro(raw: DoubleArray, mount: Mount, body: DoubleArray) = mount.rotate(raw, body)
}
