package com.example.rldog.policy

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Line-by-line port of the walk-to-run duck_controller.py (sha256 af93d7f7…). It is a superset of the walk's file:
 * with no "run" in duck_config.json and no "rates" in reference.json it computes what [DuckController] does, so
 * plain walk packages downloaded with the new file run on it too. The walk's own hash stays on [DuckController].
 *
 * The order inside step() is the Python's, and it matters: observation (old state) -> policy -> filter ->
 * origin / target at rate_at(raw) -> shift the actions -> phase -> asked (top speeds, dead zone, stored) ->
 * command = reachable(asked) -> heading hold -> ease-off -> ramp (forward at accel_m_s2) -> raw -> cmd_smooth.
 */
open class RunController(
    private val c: DuckConfig,
    private val ref: Reference,
    protected val policy: Policy,
    /** Inputs a subclass adds just before the run target (the balance policy's servo-load block); 0 for walk to run. */
    private val extraInputs: Int = 0,
) : WalkController {
    private val J = c.jointCount
    private val F = ref.F
    private val stand = c.standRad
    private val lo = c.minRad
    private val hi = c.maxRad
    private val dt = 1.0 / c.controlHz
    private val run = c.run
    /** self.top = np.maximum(top_plus, top_minus) */
    private val top = DoubleArray(3) { max(ref.topPlus[it], ref.topMinus[it]) }
    private val targetObs = run?.targetObs == true

    override val jointCount = J
    override val controlHz = c.controlHz
    override val actionSize = J
    private val baseSize = 9 + J + J + J + 3 + 3 + 2 + 3 + J + J + J + F
    private val memWidth = 6 + 2 * J
    override val obsSize = baseSize + c.memoryFrames * memWidth + extraInputs + (if (targetObs) 3 else 0)

    final override var phase = 0.0
        private set
    private var action = DoubleArray(J)
    private var prev = DoubleArray(J)
    private var prev2 = DoubleArray(J)
    private var filt = DoubleArray(J)
    override val raw = DoubleArray(3)
    private val command = DoubleArray(3)
    private val cmdSmooth = DoubleArray(3)
    private val memFrames = c.memoryFrames
    private val memEvery = c.memoryEvery
    private var mem: Array<DoubleArray>? = null
    private var holdErr = 0.0
    /** self.asked: the command as asked (held to the top speeds, dead zone), from the last step; zeros at reset. */
    private val askedNow = DoubleArray(3)
    override val askedCommand: DoubleArray get() = askedNow
    final override var ease = 1.0
        private set
    private var easeHold = 0.0

    override val lastObs = DoubleArray(obsSize)
    private val obs = DoubleArray(obsSize)
    private val obsF = FloatArray(obsSize)
    private val a32 = FloatArray(J)
    private val a = DoubleArray(J)
    private val refQ = DoubleArray(J)
    private val origin = DoubleArray(J)
    private val target = DoubleArray(J)
    private val contacts = DoubleArray(F)
    private val askedTick = DoubleArray(3)
    private val want = DoubleArray(3)
    private val ramp = DoubleArray(3)
    private val now = DoubleArray(memWidth)

    init {
        require(ref.J == J) { "reference.json has ${ref.J} joints, duck_config.json ${J}" }
        for ((name, v) in listOf("stand_rad" to stand, "min_rad" to lo, "max_rad" to hi, "action_scale" to c.actionScale)) {
            require(v.size == J) { "duck_config.json $name has ${v.size} values for $J joints" }
        }
        require(memFrames == 0 || memEvery >= 1) { "duck_config.json memory.every must be at least 1" }
        resetRun() // (not reset(): a subclass's fields don't exist yet)
    }

    override fun reset() {
        resetRun()
    }

    /** The walk-to-run state from zero (a subclass's reset() calls this, then empties its own). */
    protected fun resetRun() {
        phase = 0.0
        action = DoubleArray(J)
        prev = DoubleArray(J)
        prev2 = DoubleArray(J)
        filt = DoubleArray(J)
        raw.fill(0.0)
        command.fill(0.0)
        cmdSmooth.fill(0.0)
        mem = null
        holdErr = 0.0
        askedNow.fill(0.0)
        ease = 1.0
        easeHold = 0.0
    }

    private fun observation(s: TickInput) {
        ref.joints(phase, raw, refQ)
        for (i in 0 until J) refQ[i] = clip(refQ[i], lo[i], hi[i])
        ref.contacts(phase, raw, contacts)
        var o = 0
        for (v in s.gravity) obs[o++] = v
        for (v in s.gyro) obs[o++] = v
        for (v in s.accG) obs[o++] = v
        for (i in 0 until J) obs[o++] = s.jointAngles[i] - stand[i]
        for (i in 0 until J) obs[o++] = s.jointSpeeds[i] * c.jointSpeedScale
        for (i in 0 until J) obs[o++] = action[i]
        for (i in 0 until 3) obs[o++] = command[i]
        for (i in 0 until 3) obs[o++] = 0.0
        obs[o++] = sin(2 * PI * phase)
        obs[o++] = cos(2 * PI * phase)
        for (i in 0 until 3) obs[o++] = cmdSmooth[i]
        for (i in 0 until J) obs[o++] = prev[i]
        for (i in 0 until J) obs[o++] = prev2[i]
        for (i in 0 until J) obs[o++] = refQ[i] - stand[i]
        for (i in 0 until F) obs[o++] = contacts[i]
        if (memFrames > 0) o = memory(s, o)
        if (extraInputs > 0) {
            fillExtra(obs, o)
            o += extraInputs
        }
        // walk to run, last of all: where the speed is heading (the asked command), shares of the top speeds
        if (targetObs) for (i in 0 until 3) obs[o++] = clip(askedNow[i] / max(top[i], 1e-9), -1.5, 1.5)
    }

    /** Write the [extraInputs] numbers at obs[at ..]: called while the observation is built, before the policy runs. */
    protected open fun fillExtra(obs: DoubleArray, at: Int) {}

    override val lastAction: DoubleArray get() = action

    private fun memory(s: TickInput, start: Int): Int {
        var o = start
        var n = 0
        for (v in s.gravity) now[n++] = v
        for (v in s.gyro) now[n++] = v * 0.25
        for (i in 0 until J) now[n++] = (s.jointAngles[i] - refQ[i]) * 2.0
        for (i in 0 until J) now[n++] = clip(action[i], -3.0, 3.0) / 3.0
        val m = mem ?: Array(memFrames * memEvery) { now.copyOf() }.also { mem = it }
        var row = memEvery - 1
        var taken = 0
        while (row < m.size && taken < memFrames) {
            for (v in m[row]) obs[o++] = v
            row += memEvery
            taken++
        }
        val oldest = m[m.size - 1]
        for (r in m.size - 1 downTo 1) m[r] = m[r - 1]
        now.copyInto(oldest)
        m[0] = oldest
        return o
    }

    override fun step(input: TickInput, command: DoubleArray): DoubleArray = stepRun(input, command)

    /** RunController.step, line for line; a subclass takes its own readings first, then calls this. */
    protected fun stepRun(input: TickInput, command: DoubleArray): DoubleArray {
        observation(input)
        for (i in 0 until obsSize) obsF[i] = obs[i].toFloat()
        policy.run(obsF, a32)
        for (i in 0 until J) a[i] = a32[i].toDouble()
        for (i in 0 until J) filt[i] = filt[i] + c.filterAlpha * (c.actionScale[i] * clip(a[i], -5.0, 5.0) - filt[i])
        // walk to run: the step rate at this speed (the reference's command before this tick's update)
        val rate = ref.rateAt(raw)
        ref.joints(phase + c.leadS * rate, raw, origin)
        for (i in 0 until J) {
            origin[i] = clip(origin[i], lo[i], hi[i])
            target[i] = clip(origin[i] + filt[i], lo[i], hi[i])
        }
        val oldest = prev2
        prev2 = prev
        prev = action
        a.copyInto(oldest)
        action = oldest
        if (raw.any { it != 0.0 } || !c.standFreeze) phase = pyMod(phase + rate * dt, 1.0)
        for (i in 0 until 3) {
            val v = clip(command[i], -ref.topMinus[i], ref.topPlus[i])
            askedTick[i] = if (abs(v) < c.deadZone[i]) 0.0 else v
        }
        askedTick.copyInto(askedNow)
        ref.reachable(askedTick, this.command)
        askedTick.copyInto(want)
        if (c.headingHoldGain > 0) {
            val walking = askedTick[2] == 0.0 && (askedTick[0] != 0.0 || askedTick[1] != 0.0)
            val yawRate = -(input.gyro[0] * input.gravity[0] + input.gyro[1] * input.gravity[1] + input.gyro[2] * input.gravity[2])
            holdErr = if (walking) holdErr + yawRate * dt else 0.0
            if (walking) want[2] = clip(-c.headingHoldGain * holdErr, -c.headingHoldMax, c.headingHoldMax)
        }
        val ez = run?.ease
        if (ez != null) { // ease off while its own IMU says it's tipping, then back
            val gr = input.gravity
            val norm = max(sqrt(gr[0] * gr[0] + gr[1] * gr[1] + gr[2] * gr[2]), 1e-9)
            val gz = gr[2] / norm
            val tilt = acos(min(max(-gz, -1.0), 1.0))
            val gyroXY = sqrt(input.gyro[0] * input.gyro[0] + input.gyro[1] * input.gyro[1])
            val tipping = tilt > ez.tiltDeg * (PI / 180.0) || gyroXY > ez.rateRadS
            easeHold = if (tipping) ez.holdS else max(easeHold - dt, 0.0)
            val share = if (easeHold > 0) ez.min else 1.0
            val k = (1 - ez.min) * dt / max(if (share < ease) ez.downS else ez.upS, 1e-3)
            ease = ease + min(max(share - ease, -k), k)
            want[0] = want[0] * ease
            want[1] = want[1] * ease
        }
        c.commandRamp.copyInto(ramp)
        val up = run?.accelUp
        val down = run?.accelDown
        if (up != null && down != null) { // the forward speed speeds up / brakes at most this, gentler as it goes faster
            val v = raw[0]
            val frac = min(max(abs(v) / max(top[0], 1e-9), 0.0), 1.0)
            val accel = if (abs(want[0]) > abs(v) && want[0] * v >= 0) up[0] + (up[1] - up[0]) * frac else down[0] + (down[1] - down[0]) * frac
            ramp[0] = accel * dt
        }
        for (i in 0 until 3) {
            raw[i] = raw[i] + clip(want[i] - raw[i], -ramp[i], ramp[i])
            if (abs(raw[i]) < 1e-9) raw[i] = 0.0
        }
        for (i in 0 until 3) cmdSmooth[i] = cmdSmooth[i] + c.commandAlpha * (this.command[i] - cmdSmooth[i])
        obs.copyInto(lastObs)
        return target
    }

    private companion object {
        fun clip(v: Double, lo: Double, hi: Double) = min(max(v, lo), hi)
    }
}
