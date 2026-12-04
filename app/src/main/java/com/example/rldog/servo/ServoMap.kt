package com.example.rldog.servo

import org.json.JSONObject
import kotlin.math.PI
import kotlin.math.max
import kotlin.math.min

/**
 * servos.json, written by scripts/tools/servo_sliders.py when its "1. Go to the stand pose" is pressed:
 *
 *     servo_degrees = 180 + k * joint_degrees + off        servo_steps = servo_degrees * 4096 / 360
 *     joint_degrees = (servo_degrees - 180 - off) / k      joint_speed = servo_speed_degrees / k
 *
 * Entries are kept in the policy's joint order (duck_config.json "joints"), whatever order the file has them in.
 */
class ServoMap(val joints: List<Entry>) {
    class Entry(val joint: String, val servoId: Int, val k: Double, val offDeg: Double)

    val ids = IntArray(joints.size) { joints[it].servoId }

    fun servoDegrees(joint: Int, rad: Double): Double {
        val e = joints[joint]
        return 180 + e.k * (rad * DEG_PER_RAD) + e.offDeg
    }

    /** Goal position register value, 0..4095. Rounded half to even, as Python's round() in sync_move. */
    fun servoSteps(joint: Int, rad: Double): Int = Sts.degreesToSteps(servoDegrees(joint, rad))

    fun jointRad(joint: Int, servoDegrees: Double): Double {
        val e = joints[joint]
        return (servoDegrees - 180 - e.offDeg) / e.k / DEG_PER_RAD
    }

    fun jointSpeedRadS(joint: Int, servoDegreesPerS: Double): Double = servoDegreesPerS / joints[joint].k / DEG_PER_RAD

    companion object {
        const val DEG_PER_RAD = 180.0 / PI

        /** Parse and check against the policy's joints. Throws with a plain message on anything wrong. */
        fun parse(json: String, policyJoints: List<String>): ServoMap {
            val list = JSONObject(json).getJSONArray("joints")
            val byName = HashMap<String, Entry>()
            for (i in 0 until list.length()) {
                val j = list.getJSONObject(i)
                val e = Entry(j.getString("joint"), j.getInt("servo_id"), j.getDouble("k"), j.getDouble("off"))
                require(e.k != 0.0 && e.k.isFinite()) { "servos.json: ${e.joint} has k = ${e.k}" }
                require(e.offDeg.isFinite()) { "servos.json: ${e.joint} has off = ${e.offDeg}" }
                require(e.servoId in 1..253) { "servos.json: ${e.joint} has servo id ${e.servoId}" }
                require(byName.put(e.joint, e) == null) { "servos.json lists ${e.joint} twice" }
            }
            val missing = policyJoints.filter { it !in byName }
            require(missing.isEmpty()) { "servos.json has no entry for ${missing.joinToString()}" }
            val extra = byName.keys - policyJoints.toSet()
            require(extra.isEmpty()) { "servos.json has joints the policy doesn't: ${extra.joinToString()}" }
            val ordered = policyJoints.map { byName.getValue(it) }
            val dup = ordered.groupBy { it.servoId }.filter { it.value.size > 1 }
            require(dup.isEmpty()) {
                "servos.json gives one servo to two joints: " + dup.entries.joinToString { (id, js) -> "id $id → ${js.joinToString { it.joint }}" }
            }
            return ServoMap(ordered)
        }
    }
}

internal fun clampInt(v: Int, lo: Int, hi: Int) = min(max(v, lo), hi)
