package com.example.rldog.control

import com.example.rldog.policy.DuckConfig
import kotlin.math.PI
import kotlin.math.cos

/** One step of a preset move: reach [poseRad] (joints in duck_config.json order) in [seconds], eased in and out. */
class Keyframe(val seconds: Double, val poseRad: DoubleArray)

/**
 * A preset move played 50 times a second: from [startRad] through [frames]. [at] gives the targets [t] seconds in,
 * null once it's done. Eased (cosine) between keyframes, so every keyframe is reached at rest: no jerks.
 */
class Animation(val name: String, val kind: Kind, private val startRad: DoubleArray, val frames: List<Keyframe>) {
    enum class Kind { PRESET, GET_UP }

    val totalS = frames.sumOf { it.seconds }
    private val out = DoubleArray(startRad.size)

    fun at(t: Double): DoubleArray? {
        if (t >= totalS) return null
        var from = startRad
        var t0 = 0.0
        for (f in frames) {
            if (t < t0 + f.seconds) {
                val u = if (f.seconds <= 0) 1.0 else (t - t0) / f.seconds
                val e = (1 - cos(PI * u)) / 2
                for (j in out.indices) out[j] = from[j] + (f.poseRad[j] - from[j]) * e
                return out
            }
            from = f.poseRad
            t0 += f.seconds
        }
        return null
    }

    val endRad: DoubleArray get() = frames.lastOrNull()?.poseRad ?: startRad
}

/**
 * The preset poses and moves, in joint degrees as the page's servo table shows them ("Joint °"). Measured on the dog
 * (2026-11-17). Every target is held to [RANGE_DEG] per joint kind, wider than the walk's limits because these poses
 * are folded much further than walking ever goes. Timings and the kick / push sizes are first guesses: tune here.
 */
object Presets {
    const val HIND = "hind"
    const val SIT = "sit"

    /** Standing up on the hind legs, lying on the tibias. rr_knee wasn't in the table: rl_knee's 78.6° mirrored. */
    val HIND_POSE = mapOf(
        "fl_hip" to -14.2, "fl_upper" to -88.3, "fl_knee" to 128.6,
        "fr_hip" to -3.7, "fr_upper" to -83.9, "fr_knee" to 127.0,
        "rl_hip" to 6.0, "rl_upper" to -102.1, "rl_knee" to 78.6,
        "rr_hip" to -1.1, "rr_upper" to -105.9, "rr_knee" to 78.6,
    )

    /** The true sit: every leg folded, hips splayed. */
    val SIT_POSE = mapOf(
        "fl_hip" to 36.7, "fl_upper" to -101.4, "fl_knee" to 128.6,
        "fr_hip" to -49.0, "fr_upper" to -103.5, "fr_knee" to 127.1,
        "rl_hip" to 39.8, "rl_upper" to -88.4, "rl_knee" to 128.4,
        "rr_hip" to -48.3, "rr_upper" to -85.0, "rr_knee" to 128.6,
    )

    /** Per joint kind: the furthest any preset target may go (deg). */
    val RANGE_DEG = mapOf("hip" to (-55.0 to 55.0), "upper" to (-115.0 to 30.0), "knee" to (0.0 to 140.0))

    // Hind stand: the front legs' quick push, and each kick (deg added to the hind pose's front legs).
    const val PUSH_UPPER_DEG = -25.0
    const val PUSH_KNEE_DEG = 25.0
    const val KICK_UPPER_DEG = 28.0
    const val KICK_KNEE_DEG = -35.0
    const val KICKS = 3

    private const val D = 180.0 / PI

    private fun kind(joint: String) = joint.substringAfterLast('_')

    fun clamp(cfg: DuckConfig, pose: DoubleArray) = DoubleArray(pose.size) { j ->
        val r = RANGE_DEG[kind(cfg.joints[j])] ?: (-90.0 to 90.0)
        pose[j].coerceIn(r.first / D, r.second / D)
    }

    /** [base] with the joints in [deg] (by name) replaced; [add] adds degrees instead of replacing. */
    private fun pose(cfg: DuckConfig, base: DoubleArray, deg: Map<String, Double>, add: Boolean = false) =
        clamp(cfg, DoubleArray(base.size) { j -> deg[cfg.joints[j]]?.let { if (add) base[j] + it / D else it / D } ?: base[j] })

    private fun legs(prefix: String, hip: Double? = null, upper: Double? = null, knee: Double? = null) = buildMap {
        hip?.let { put("${prefix}_hip", it) }
        upper?.let { put("${prefix}_upper", it) }
        knee?.let { put("${prefix}_knee", it) }
    }

    private fun named(cfg: DuckConfig, deg: Map<String, Double>) = pose(cfg, cfg.standRad, deg)

    fun hindStand(cfg: DuckConfig, fromRad: DoubleArray): Animation {
        val stand = cfg.standRad
        val hind = named(cfg, HIND_POSE)
        val rearDown = pose(cfg, stand, HIND_POSE.filterKeys { it.startsWith("rl_") || it.startsWith("rr_") })
        val push = pose(cfg, rearDown, listOf("fl", "fr").flatMap {
            legs(it, 0.0, cfg.standRad[cfg.joints.indexOf("${it}_upper")] * D - PUSH_UPPER_DEG, cfg.standRad[cfg.joints.indexOf("${it}_knee")] * D - PUSH_KNEE_DEG).entries
        }.associate { it.key to it.value })
        val frames = arrayListOf(
            Keyframe(0.8, rearDown), // sink the back onto the tibias
            Keyframe(0.35, push), // front legs push the body up and back
            Keyframe(0.5, hind), // fold the front legs: sitting up
            Keyframe(0.3, hind),
        )
        repeat(KICKS) {
            for (leg in listOf("fl", "fr")) {
                frames += Keyframe(0.25, pose(cfg, hind, legs(leg, upper = KICK_UPPER_DEG, knee = KICK_KNEE_DEG), add = true))
                frames += Keyframe(0.25, hind)
            }
        }
        return Animation(HIND, Animation.Kind.PRESET, fromRad, frames)
    }

    fun sit(cfg: DuckConfig, fromRad: DoubleArray): Animation {
        val sit = named(cfg, SIT_POSE)
        val folded = DoubleArray(sit.size) { j -> if (kind(cfg.joints[j]) == "hip") fromRad[j].coerceIn(-10 / D, 10 / D) else sit[j] }
        return Animation(SIT, Animation.Kind.PRESET, fromRad, listOf(Keyframe(1.4, clamp(cfg, folded)), Keyframe(0.7, sit)))
    }

    /** Before the stand move, from a preset pose: hips straight (and from the hind stand the front legs down first). */
    fun getUp(cfg: DuckConfig, from: String?, fromRad: DoubleArray): Animation? {
        val stand = cfg.standRad
        val hipsStraight = DoubleArray(fromRad.size) { j -> if (kind(cfg.joints[j]) == "hip") stand[j] else fromRad[j] }
        val frames = when (from) {
            SIT -> listOf(Keyframe(0.7, clamp(cfg, hipsStraight)))
            HIND -> {
                val frontDown = DoubleArray(fromRad.size) { j -> if (cfg.joints[j].startsWith("f")) stand[j] else hipsStraight[j] }
                listOf(Keyframe(0.9, clamp(cfg, frontDown)))
            }
            else -> return null
        }
        return Animation("getting up", Animation.Kind.GET_UP, fromRad, frames)
    }
}
