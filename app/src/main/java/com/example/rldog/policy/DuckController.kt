package com.example.rldog.policy

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/** The policy network: raw observations in (the normalizer is inside the model), raw actions out. */
fun interface Policy {
    fun run(obs: FloatArray, action: FloatArray)

    /** A policy with a memory (RecurrentOnnxPolicy) empties it; the others have none. */
    fun reset() {}
}

/** What a control tick knows, in the policy's terms: IMU in body axes, joints in `joints` order. */
class TickInput(jointCount: Int) {
    /** Unit vector of gravity in the IMU's (body's) axes; level and still: (0, 0, -1). */
    val gravity = doubleArrayOf(0.0, 0.0, -1.0)
    /** rad/s. */
    val gyro = DoubleArray(3)
    /** Accelerometer in g; level and still: (0, 0, +1). */
    val accG = doubleArrayOf(0.0, 0.0, 1.0)
    /** What the servos report, rad and rad/s. */
    val jointAngles = DoubleArray(jointCount)
    val jointSpeeds = DoubleArray(jointCount)
    /** Each servo's load register, % (signed). Read every tick; no port so far feeds it to its policy. */
    val jointLoads = DoubleArray(jointCount)
    /** Each servo's raw Present Load word (address 60, little endian) from this tick's read; ignored where [loadOk] is false. */
    val loadRaw = IntArray(jointCount)
    /** True where that servo's read worked this tick (the balance policy's "missing" flag is its opposite). */
    val loadOk = BooleanArray(jointCount)
}

/** One port of one duck_controller.py. A package picks its port by that file's SHA-256 (see ControllerPorts). */
interface WalkController {
    val jointCount: Int
    val obsSize: Int
    val actionSize: Int
    val controlHz: Double
    /** The observation the last step() built, in Double as numpy builds it. */
    val lastObs: DoubleArray
    /** The command the reference is following now (forward, sideways, turn), after the top speeds and smoothing. */
    val raw: DoubleArray
    val phase: Double
    /** Walk to run: the share of the asked forward / sideways speed allowed now (1 = all; < 1 = easing off: tipping). */
    val ease: Double get() = 1.0
    /** Walk to run: the command as asked after the top speeds and dead zone (where the speed is heading); null for a walk port. */
    val askedCommand: DoubleArray? get() = null
    /** The network's raw output of the last step (for the golden test's action numbers); null where a port doesn't keep it. */
    val lastAction: DoubleArray? get() = null
    fun reset()
    /** Empty the policy's memory only (the balance policy); the others have none. */
    fun resetMemory() {}
    /** How many numbers the network gives (the get-up policy: 21, its corrections, clock speed and footsteps). */
    val policyOutputs: Int get() = actionSize
    /** The get-up policy: it gets up by itself after a fall (the supervisor mustn't cut the torque while it's down). */
    val handlesFalls: Boolean get() = false
    /** Down and getting up (only a port that [handlesFalls]). */
    val isDown: Boolean get() = false
    val downSeconds: Double get() = 0.0
    /** Down longer than this: it didn't get up (the supervisor turns torque off). */
    val maxDownSeconds: Double get() = Double.POSITIVE_INFINITY
    /** One tick: returns the joint targets (rad, `joints` order). The array is reused by the next step. */
    fun step(input: TickInput, command: DoubleArray): DoubleArray
}

/**
 * Line-by-line port of duck_controller.py (Controller), the session-1 walk's control loop. Everything is in Double
 * as numpy does; only the finished observation becomes Float for the network. One instance is used from one thread.
 */
class DuckController(private val c: DuckConfig, private val ref: Reference, private val policy: Policy) : WalkController {
    private val J = c.jointCount
    private val F = ref.F
    private val stand = c.standRad
    private val lo = c.minRad
    private val hi = c.maxRad
    private val dt = 1.0 / c.controlHz

    override val jointCount = J
    override val controlHz = c.controlHz
    override val actionSize = J
    private val baseSize = 9 + J + J + J + 3 + 3 + 2 + 3 + J + J + J + F
    private val memWidth = 6 + 2 * J
    override val obsSize = baseSize + c.memoryFrames * memWidth

    override var phase = 0.0
        private set
    private var action = DoubleArray(J)
    private var prev = DoubleArray(J)
    private var prev2 = DoubleArray(J)
    private var filt = DoubleArray(J)
    /** the command the reference follows: what was asked (+ the heading hold), changing smoothly */
    override val raw = DoubleArray(3)
    private val command = DoubleArray(3)
    private val cmdSmooth = DoubleArray(3)
    private val memFrames = c.memoryFrames
    private val memEvery = c.memoryEvery
    /** (frames x every, 6 + 2 J), newest first; filled with the first reading. */
    private var mem: Array<DoubleArray>? = null
    private var holdErr = 0.0

    override val lastObs = DoubleArray(obsSize)
    private val obs = DoubleArray(obsSize)
    private val obsF = FloatArray(obsSize)
    private val a32 = FloatArray(J)
    private val a = DoubleArray(J)
    private val refQ = DoubleArray(J)
    private val origin = DoubleArray(J)
    private val target = DoubleArray(J)
    private val contacts = DoubleArray(F)
    private val asked = DoubleArray(3)
    private val want = DoubleArray(3)
    private val now = DoubleArray(memWidth)

    init {
        require(ref.J == J) { "reference.json has ${ref.J} joints, duck_config.json ${J}" }
        for ((name, v) in listOf("stand_rad" to stand, "min_rad" to lo, "max_rad" to hi, "action_scale" to c.actionScale)) {
            require(v.size == J) { "duck_config.json $name has ${v.size} values for $J joints" }
        }
        require(memFrames == 0 || memEvery >= 1) { "duck_config.json memory.every must be at least 1" }
        reset()
    }

    override fun reset() {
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
        if (memFrames == 0) return
        // the memory: gravity, gyro, each joint's distance from the reference, the action, as they were
        // `every`, 2 x `every`, ... ticks ago
        var n = 0
        for (v in s.gravity) now[n++] = v
        for (v in s.gyro) now[n++] = v * 0.25
        for (i in 0 until J) now[n++] = (s.jointAngles[i] - refQ[i]) * 2.0
        for (i in 0 until J) now[n++] = clip(action[i], -3.0, 3.0) / 3.0
        val m = mem ?: Array(memFrames * memEvery) { now.copyOf() }.also { mem = it }
        // mem[every - 1::every][:frames]
        var row = memEvery - 1
        var taken = 0
        while (row < m.size && taken < memFrames) {
            for (v in m[row]) obs[o++] = v
            row += memEvery
            taken++
        }
        // mem = [now] + mem[:-1]: the oldest row is reused for the newest
        val oldest = m[m.size - 1]
        for (r in m.size - 1 downTo 1) m[r] = m[r - 1]
        now.copyInto(oldest)
        m[0] = oldest
    }

    override fun step(input: TickInput, command: DoubleArray): DoubleArray {
        observation(input)
        for (i in 0 until obsSize) obsF[i] = obs[i].toFloat()
        policy.run(obsF, a32)
        for (i in 0 until J) a[i] = a32[i].toDouble()
        // the corrections (a size per joint), low-passed
        for (i in 0 until J) filt[i] = filt[i] + c.filterAlpha * (c.actionScale[i] * clip(a[i], -5.0, 5.0) - filt[i])
        // the reference, read ahead by the servo lag
        ref.joints(phase + c.leadS * ref.rate, raw, origin)
        for (i in 0 until J) {
            origin[i] = clip(origin[i], lo[i], hi[i])
            target[i] = clip(origin[i] + filt[i], lo[i], hi[i])
        }
        // self.prev2, self.prev, self.action = self.prev, self.action, a (the oldest array is reused for a)
        val oldest = prev2
        prev2 = prev
        prev = action
        a.copyInto(oldest)
        action = oldest
        // standing still, the gait's clock stops
        if (raw.any { it != 0.0 } || !c.standFreeze) phase = pyMod(phase + ref.rate * dt, 1.0)
        // never more than the top speeds, and a small dead zone
        for (i in 0 until 3) {
            val v = clip(command[i], -ref.topMinus[i], ref.topPlus[i])
            asked[i] = if (abs(v) < c.deadZone[i]) 0.0 else v
        }
        ref.reachable(asked, this.command)
        asked.copyInto(want)
        if (c.headingHoldGain > 0) { // walking with no turn asked: the gyro's turning about "up" is added up and turned back against
            val walking = asked[2] == 0.0 && (asked[0] != 0.0 || asked[1] != 0.0)
            val yawRate = -(input.gyro[0] * input.gravity[0] + input.gyro[1] * input.gravity[1] + input.gyro[2] * input.gravity[2])
            holdErr = if (walking) holdErr + yawRate * dt else 0.0
            if (walking) want[2] = clip(-c.headingHoldGain * holdErr, -c.headingHoldMax, c.headingHoldMax)
        }
        // the reference's command changes smoothly: never a jump from mid-step to the stand pose
        for (i in 0 until 3) {
            raw[i] = raw[i] + clip(want[i] - raw[i], -c.commandRamp[i], c.commandRamp[i])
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
