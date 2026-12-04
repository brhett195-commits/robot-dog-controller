package com.example.rldog.policy

import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/** Python's float %: the result takes the divisor's sign (numpy's np.remainder does the same). Kotlin's % takes the dividend's. */
internal fun pyMod(a: Double, b: Double): Double {
    val m = a % b
    return if (m != 0.0 && ((m < 0) != (b < 0))) m + b else m
}

/**
 * Port of duck_controller.py's Reference: the reference-motion library, joint angles and feet down for any command
 * and gait phase. Tables are kept flat per motion: coef_q[m] is joints x (2K + 1) in row order, as numpy holds it.
 */
class Reference(ref: JSONObject) {
    val K = ref.getInt("harmonics")
    val grid = ref.getJSONArray("grid").let { g -> IntArray(g.length()) { g.getInt(it) } }
    val coefQ: Array<DoubleArray> = flatTables(ref.getJSONArray("coef_q"))
    val twist: Array<DoubleArray> = flatTables(ref.getJSONArray("twist"))
    val topPlus = ref.getJSONArray("top_plus").toDoubles()
    val topMinus = ref.getJSONArray("top_minus").toDoubles()
    val offsets = ref.getJSONArray("offsets").toDoubles()
    val duty = ref.getDouble("duty")
    val rate = ref.getDouble("frequency_hz")
    val ramp = ref.getDouble("step_ramp")
    val coefLift: Array<DoubleArray>? = if (ref.isNull("coef_lift")) null else flatTables(ref.getJSONArray("coef_lift"))
    val downM = ref.optDouble("down_m", 0.004)
    /** Walk to run: each motion's own step rate (cycles a second), blended at the command; null = every motion at [rate]. */
    val rates: Array<DoubleArray>? = if (!ref.has("rates") || ref.isNull("rates")) null else flatTables(ref.getJSONArray("rates"))

    /** Basis length, 2K + 1. */
    val B = 2 * K + 1
    /** Joints in coef_q. */
    val J = coefQ[0].size / B
    /** Feet: coef_lift's rows, or the offsets. */
    val F = coefLift?.let { it[0].size / B } ?: offsets.size

    private val nGrid = intArrayOf(grid[0], grid[1], grid[2])
    private val u = DoubleArray(3)
    private val f = DoubleArray(3)
    private val i0 = IntArray(3)
    private val basis = DoubleArray(B)
    private val blendQ = DoubleArray(coefQ[0].size)
    private val blendLift = coefLift?.let { DoubleArray(it[0].size) }
    private val blendRate = DoubleArray(1)

    init {
        require(grid.size == 3) { "reference.json grid has ${grid.size} sizes, expected 3" }
        val motions = grid[0] * grid[1] * grid[2]
        require(coefQ.size == motions) { "reference.json coef_q has ${coefQ.size} motions, the grid ${grid.toList()} needs $motions" }
        require(twist.size == motions && twist[0].size == 3) { "reference.json twist doesn't match the grid" }
        require(coefQ[0].size % B == 0) { "reference.json coef_q rows aren't 2K + 1 = $B long" }
        rates?.let { r -> require(r.size == motions && r.all { it.size == 1 }) { "reference.json rates needs one number per motion ($motions)" } }
    }

    /** unit(cmd): each of the 3 command parts over its top speed that way, clipped to ±1. */
    fun unit(cmd: DoubleArray, out: DoubleArray) {
        for (i in 0 until 3) {
            val v = if (cmd[i] >= 0) cmd[i] / topPlus[i] else cmd[i] / topMinus[i]
            out[i] = clip(v, -1.0, 1.0)
        }
    }

    /**
     * _blend: trilinear over the grid of motions, summed in the Python's corner order. i0 is clipped to
     * max(n - 2, 0) and each corner to n - 1 (the walk-to-run file's form): for 2+ motions an axis that is the same
     * arithmetic as before, and an axis of one motion is safe.
     */
    fun blend(table: Array<DoubleArray>, cmd: DoubleArray, out: DoubleArray) {
        val nx = nGrid[0]
        val ny = nGrid[1]
        val nw = nGrid[2]
        unit(cmd, u)
        for (i in 0 until 3) {
            val x = (u[i] + 1) / 2 * (nGrid[i] - 1)
            i0[i] = clip(floor(x), 0.0, max(nGrid[i] - 2, 0).toDouble()).toInt()
            f[i] = x - i0[i]
        }
        out.fill(0.0)
        for (dx in 0..1) for (dy in 0..1) for (dw in 0..1) {
            val w = (if (dx == 1) f[0] else 1 - f[0]) * (if (dy == 1) f[1] else 1 - f[1]) * (if (dw == 1) f[2] else 1 - f[2])
            val t = table[(min(i0[0] + dx, nx - 1) * ny + min(i0[1] + dy, ny - 1)) * nw + min(i0[2] + dw, nw - 1)]
            for (k in out.indices) out[k] = out[k] + w * t[k]
        }
    }

    /** rate_at(cmd): the gait's step rate (cycles a second) for a command; walk to run steps faster at speed. */
    fun rateAt(cmd: DoubleArray): Double {
        val r = rates ?: return rate
        blend(r, cmd, blendRate)
        return blendRate[0]
    }

    /** basis(phase): [1, cos p1, sin p1, cos p2, sin p2, …] with p_k = 2π phase k. */
    fun basis(phase: Double, out: DoubleArray) {
        val base = 2 * PI * phase
        out[0] = 1.0
        for (k in 1..K) {
            val p = base * k
            out[2 * k - 1] = cos(p)
            out[2 * k] = sin(p)
        }
    }

    /** joints(phase, cmd) = _blend(coef_q, cmd) @ basis(phase % 1.0). */
    fun joints(phase: Double, cmd: DoubleArray, out: DoubleArray) {
        blend(coefQ, cmd, blendQ)
        basis(pyMod(phase, 1.0), basis)
        matVec(blendQ, basis, out)
    }

    /** contacts(phase, cmd): 1.0 for a foot that is down, else 0.0. */
    fun contacts(phase: Double, cmd: DoubleArray, out: DoubleArray) {
        unit(cmd, u)
        var m = 0.0
        for (i in 0 until 3) m = max(m, abs(u[i]))
        var a = min(max(m / ramp, 0.0), 1.0)
        a = a * a * (3 - 2 * a)
        val lift = coefLift
        if (lift != null) { // the feet lifted less than a few millimetres are "down"
            blend(lift, cmd, blendLift!!)
            basis(pyMod(phase, 1.0), basis)
            for (foot in 0 until F) {
                var h = 0.0
                for (b in 0 until B) h += blendLift[foot * B + b] * basis[b]
                out[foot] = if (h < downM || a < 0.05) 1.0 else 0.0
            }
        } else {
            for (foot in 0 until F) {
                out[foot] = if (pyMod(phase - offsets[foot], 1.0) < duty || a < 0.05) 1.0 else 0.0
            }
        }
    }

    /** reachable(cmd): what the body really does for a command (a mix of commands is slower than asked). */
    fun reachable(cmd: DoubleArray, out: DoubleArray) = blend(twist, cmd, out)

    private fun matVec(m: DoubleArray, v: DoubleArray, out: DoubleArray) {
        for (j in out.indices) {
            var s = 0.0
            for (b in 0 until B) s += m[j * B + b] * v[b]
            out[j] = s
        }
    }

    private companion object {
        fun clip(v: Double, lo: Double, hi: Double) = min(max(v, lo), hi)

        /** A list of motions, each a number, a list or a list of lists, flattened in row order per motion. */
        fun flatTables(a: JSONArray): Array<DoubleArray> = Array(a.length()) { m ->
            val out = ArrayList<Double>()
            flatten(a.get(m), out)
            out.toDoubleArray()
        }

        fun flatten(v: Any, out: ArrayList<Double>) {
            if (v is JSONArray) {
                for (i in 0 until v.length()) flatten(v.get(i), out)
            } else {
                out.add((v as Number).toDouble())
            }
        }
    }
}
