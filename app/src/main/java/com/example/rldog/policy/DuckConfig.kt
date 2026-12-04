package com.example.rldog.policy

import org.json.JSONArray
import org.json.JSONObject

/** duck_config.json: joint order, stand pose, limits, action sizes, filter, timing. Only what the controller reads. */
class DuckConfig(
    val robot: String,
    val controlHz: Double,
    val joints: List<String>,
    val jointLabels: List<String>,
    val standRad: DoubleArray,
    val minRad: DoubleArray,
    val maxRad: DoubleArray,
    val actionScale: DoubleArray,
    val deadZone: DoubleArray,
    /** command_ramp, with null (no limit) as +infinity, as the Python does. */
    val commandRamp: DoubleArray,
    /** c.get("stand_freeze", True): a missing key means the gait's clock stops while standing still. */
    val standFreeze: Boolean,
    /** memory.frames and memory.every; 0 frames means no memory (memory is null or absent). */
    val memoryFrames: Int,
    val memoryEvery: Int,
    val headingHoldGain: Double,
    val headingHoldMax: Double,
    val filterAlpha: Double,
    val leadS: Double,
    val commandAlpha: Double,
    val jointSpeedScale: Double,
    /** Walk to run (the "run" block): speed ramps, ease-off, the target command as an input. null: a walk package. */
    val run: RunConfig? = null,
    /** top_speeds: what the page offers (W's slider, Run). null when the file has none. */
    val topSpeeds: TopSpeeds? = null,
    /** robot_config.json "balance" (the balance policy: memory + servo loads). null for a duck_config.json. */
    val balance: BalanceConfig? = null,
) {
    val jointCount get() = joints.size

    companion object {
        fun parse(json: String): DuckConfig {
            val c = JSONObject(json)
            val memory = c.optJSONObject("memory") // null in JSON comes back as null here
            val joints = c.getJSONArray("joints").toStrings()
            return DuckConfig(
                robot = c.optString("robot"),
                controlHz = c.getDouble("control_hz"),
                joints = joints,
                jointLabels = c.optJSONArray("joint_labels")?.toStrings() ?: joints,
                standRad = c.getJSONArray("stand_rad").toDoubles(),
                minRad = c.getJSONArray("min_rad").toDoubles(),
                maxRad = c.getJSONArray("max_rad").toDoubles(),
                actionScale = c.getJSONArray("action_scale").toDoubles(),
                deadZone = c.getJSONArray("dead_zone").toDoubles(),
                commandRamp = c.getJSONArray("command_ramp").let { a ->
                    DoubleArray(a.length()) { if (a.isNull(it)) Double.POSITIVE_INFINITY else a.getDouble(it) }
                },
                standFreeze = if (c.has("stand_freeze")) c.getBoolean("stand_freeze") else true,
                memoryFrames = memory?.optInt("frames", 0) ?: 0,
                memoryEvery = memory?.optInt("every", 1) ?: 1,
                headingHoldGain = c.getDouble("heading_hold_gain"),
                headingHoldMax = c.getDouble("heading_hold_max"),
                filterAlpha = c.getDouble("filter_alpha"),
                leadS = c.getDouble("lead_s"),
                commandAlpha = c.getDouble("command_alpha"),
                jointSpeedScale = c.getDouble("joint_speed_scale"),
                run = c.optJSONObject("run")?.takeIf { it.length() > 0 }?.let { RunConfig.parse(it) },
                balance = c.optJSONObject("balance")?.let { BalanceConfig.parse(it) },
                topSpeeds = c.optJSONObject("top_speeds")?.let {
                    TopSpeeds(it.getDouble("forward_m_s"), it.getDouble("backward_m_s"), it.getDouble("sideways_m_s"), it.getDouble("turn_rad_s"))
                },
            )
        }
    }
}

/**
 * robot_config.json "balance": the recurrent policy's shapes, its observation layout, and the servo-load recipe.
 * [loadSign] is Build's servo setup (the golden replay's signs); on the dog the live signs come from servos.json.
 */
class BalanceConfig(
    val inputs: Int,
    val outputs: Int,
    val hiddenShape: IntArray,
    val layout: List<Pair<String, Int>>,
    val loadSign: DoubleArray,
    val flags: Boolean,
) {
    companion object {
        fun parse(b: JSONObject): BalanceConfig {
            val p = b.getJSONObject("policy")
            val l = b.getJSONArray("layout")
            val sl = b.getJSONObject("servo_load")
            return BalanceConfig(
                inputs = p.getInt("inputs"),
                outputs = p.getInt("outputs"),
                hiddenShape = p.getJSONArray("hidden_shape").let { a -> IntArray(a.length()) { a.getInt(it) } },
                layout = List(l.length()) { l.getJSONArray(it).let { e -> e.getString(0) to e.getInt(1) } },
                loadSign = sl.getJSONArray("load_sign").toDoubles(),
                flags = sl.getBoolean("flags"),
            )
        }
    }
}

class TopSpeeds(val forwardMS: Double, val backwardMS: Double, val sidewaysMS: Double, val turnRadS: Double)

/**
 * duck_config.json "run" (walk to run). Each part is null/false when the Python's `run.get(...)` would be falsy.
 * accel_m_s2: [standing, at the top forward speed], up = speeding up, down = braking (m/s^2).
 */
class RunConfig(val accelUp: DoubleArray?, val accelDown: DoubleArray?, val ease: Ease?, val targetObs: Boolean) {
    class Ease(val tiltDeg: Double, val rateRadS: Double, val min: Double, val downS: Double, val upS: Double, val holdS: Double)

    companion object {
        fun parse(r: JSONObject): RunConfig {
            val acc = r.optJSONObject("accel_m_s2")?.takeIf { it.length() > 0 }
            val ez = r.optJSONObject("ease")?.takeIf { it.length() > 0 }
            return RunConfig(
                accelUp = acc?.getJSONArray("up")?.toDoubles()?.also { require(it.size == 2) { "run.accel_m_s2.up needs 2 numbers" } },
                accelDown = acc?.getJSONArray("down")?.toDoubles()?.also { require(it.size == 2) { "run.accel_m_s2.down needs 2 numbers" } },
                ease = ez?.let {
                    Ease(it.getDouble("tilt_deg"), it.getDouble("rate_rad_s"), it.getDouble("min"), it.getDouble("down_s"), it.getDouble("up_s"), it.getDouble("hold_s"))
                },
                targetObs = r.optBoolean("target_obs", false),
            )
        }
    }
}

internal fun JSONArray.toDoubles() = DoubleArray(length()) { getDouble(it) }

internal fun JSONArray.toStrings() = List(length()) { getString(it) }
