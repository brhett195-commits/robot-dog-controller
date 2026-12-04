package com.example.rldog.control

import com.example.rldog.policy.TopSpeeds
import kotlin.math.min

/**
 * The keys the page says are held (W A S D, Q E), and the dead-man: keys not refreshed for 0.5 s count as released.
 * Web threads write, the control thread reads. A key held by one page isn't cleared by another page's idle
 * re-sends, so a second open tab can't fight the one driving; but once the driving page has gone quiet, any page
 * takes over.
 */
class KeyState {
    /** [speed]: the page's walk-speed slider (m/s), NaN when the page sent none. */
    private class Held(val keys: String, val atNs: Long, val client: Any?, val speed: Double = Double.NaN)

    @Volatile private var held = Held("", Long.MIN_VALUE / 2, null)

    @Synchronized
    fun onKeys(client: Any, keys: String, nowNs: Long, run: Boolean = false, speed: Double = Double.NaN) {
        val current = held
        val stale = nowNs - current.atNs > DEAD_MAN_NS
        val all = keys.uppercase() + if (run) "R" else ""
        if (all.isNotEmpty() || current.client === client || current.keys.isEmpty() || stale) {
            held = Held(all.toSet().filter { it in KEYS }.sorted().joinToString(""), nowNs, client, speed)
        }
    }

    /** The walk-speed slider in force (NaN: none, or the dead-man has cut in). */
    fun activeSpeed(nowNs: Long): Double {
        val current = held
        return if (nowNs - current.atNs > DEAD_MAN_NS) Double.NaN else current.speed
    }

    @Synchronized
    fun clear(nowNs: Long) {
        held = Held("", nowNs, null)
    }

    /** No key message from the page in force for 0.5 s: the command is zero and the page should say so. */
    fun silent(nowNs: Long) = nowNs - held.atNs > DEAD_MAN_NS

    /** The keys in force, after the dead-man. */
    fun activeKeys(nowNs: Long): String {
        val current = held
        return if (nowNs - current.atNs > DEAD_MAN_NS) "" else current.keys
    }

    companion object {
        const val DEAD_MAN_NS = 500_000_000L
        /** R = run (Shift + W, or the page's Run button held): only a walk-to-run package uses it. */
        const val KEYS = "WASDQER"
        const val MIN_WALK_M_S = 0.05
        const val DEFAULT_WALK_M_S = 0.15

        /**
         * forward = W - S, sideways (+ left) = A - D, turn (+ left) = Q - E. The controller holds ±1 at the top speeds.
         *
         * A walk-to-run package ([run] = its top_speeds): W is the slider's [walkSpeed] (0.05 .. the top forward speed),
         * R is the top forward speed, S is -min(slider, top backward). A D Q E stay ±1. No ramp here: the controller
         * speeds up and brakes by itself, and a released key is 0 at once.
         */
        fun command(keys: String, into: DoubleArray, run: TopSpeeds? = null, walkSpeed: Double = Double.NaN) {
            fun k(c: Char) = if (c in keys) 1.0 else 0.0
            if (run == null) {
                into[0] = k('W') - k('S')
            } else {
                val w = (if (walkSpeed.isNaN()) DEFAULT_WALK_M_S else walkSpeed).coerceIn(MIN_WALK_M_S, run.forwardMS)
                val forward = if ('R' in keys) run.forwardMS else if ('W' in keys) w else 0.0
                into[0] = forward - if ('S' in keys) min(w, run.backwardMS) else 0.0
            }
            into[1] = k('A') - k('D')
            into[2] = k('Q') - k('E')
        }
    }
}
