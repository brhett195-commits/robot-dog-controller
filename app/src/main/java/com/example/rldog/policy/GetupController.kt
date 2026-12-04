package com.example.rldog.policy

import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.cos
import kotlin.math.expm1
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * getup_config.json: the residual policy's corrections (scales, filter, gait-clock speed, footsteps), the scripted get-up
 * (4 poses, mirrored by the way it leans, in cycles), the down / up thresholds, and each leg's kinematics (from MuJoCo).
 */
class GetupConfig(
    val inputs: Int,
    val outputs: Int,
    val resScale: DoubleArray,
    val resAlpha: Double,
    val footMaxM: Double,
    val phaseMax: Double,
    val swingIn: Double,
    val footIters: Int,
    val walkerFilterAlpha: Double,
    val poses: Array<DoubleArray>,
    val stepS: Double,
    val settleS: Double,
    val totalS: Double,
    val mirrorPerm: IntArray,
    val mirrorSign: DoubleArray,
    val scale: Double,
    val enterTiltDeg: Double,
    val exitTiltDeg: Double,
    /** On the robot (tilt only): how long it must stay level before it counts as up. */
    val phoneExitHoldS: Double,
    val maxDownS: Double,
    val legs: List<Leg>,
) {
    class LegJoint(val index: Int, val pos: DoubleArray, val axis: DoubleArray, val qpos0: Double)
    class LegBody(val pos: DoubleArray, val quat: DoubleArray, val joints: List<LegJoint>)
    class Leg(val chain: List<LegBody>, val solePos: DoubleArray)

    companion object {
        fun parse(json: String): GetupConfig {
            val c = JSONObject(json)
            val p = c.getJSONObject("policy")
            val r = c.getJSONObject("residual")
            require(r.getBoolean("phase") && r.getBoolean("footsteps")) { "getup_config.json: this loop expects the gait-clock and footstep outputs" }
            require(r.getDouble("dead_zone") == 0.0) { "getup_config.json: a residual dead zone isn't ported" }
            val g = c.getJSONObject("getup")
            val poses = g.getJSONArray("poses_rad")
            val legs = c.getJSONArray("legs")
            return GetupConfig(
                inputs = p.getInt("inputs"),
                outputs = p.getInt("outputs"),
                resScale = r.getJSONArray("scale").toDoubles(),
                resAlpha = r.getDouble("alpha"),
                footMaxM = r.getDouble("foot_max_m"),
                phaseMax = r.getDouble("phase_max"),
                swingIn = r.getDouble("swing_in"),
                footIters = r.getInt("foot_iters"),
                walkerFilterAlpha = c.getDouble("walker_filter_alpha"),
                poses = Array(poses.length()) { poses.getJSONArray(it).toDoubles() },
                stepS = g.getDouble("step_s"),
                settleS = g.getDouble("settle_s"),
                totalS = g.getDouble("total_s"),
                mirrorPerm = g.getJSONArray("mirror_perm").let { a -> IntArray(a.length()) { a.getInt(it) } },
                mirrorSign = g.getJSONArray("mirror_sign").toDoubles(),
                scale = g.getDouble("scale"),
                enterTiltDeg = g.getDouble("enter_tilt_deg"),
                exitTiltDeg = g.getDouble("exit_tilt_deg"),
                phoneExitHoldS = g.optDouble("phone_exit_hold_s", g.getDouble("exit_hold_s")),
                maxDownS = g.getDouble("max_down_s"),
                legs = List(legs.length()) { f ->
                    val leg = legs.getJSONObject(f)
                    val chain = leg.getJSONArray("chain")
                    Leg(
                        chain = List(chain.length()) { b ->
                            val body = chain.getJSONObject(b)
                            val js = body.getJSONArray("joints")
                            LegBody(body.getJSONArray("pos").toDoubles(), body.getJSONArray("quat").toDoubles(), List(js.length()) { k ->
                                val j = js.getJSONObject(k)
                                LegJoint(j.getInt("index"), j.getJSONArray("pos").toDoubles(), j.getJSONArray("axis").toDoubles(), j.getDouble("qpos0"))
                            })
                        },
                        solePos = leg.getJSONArray("sole_pos").toDoubles(),
                    )
                },
            )
        }
    }
}

/** The frozen Session 1 walker (walker.json): (obs - mean) / den, then the layers with ELU between them, in float32 as numpy does. */
class WalkerNet(json: String) {
    private val mean: FloatArray
    private val den: FloatArray
    private val w: Array<Array<FloatArray>>
    private val b: Array<FloatArray>
    val inputs: Int
    val outputs: Int

    init {
        val o = JSONObject(json)
        require(o.getString("activation") == "elu") { "walker.json: activation ${o.getString("activation")} isn't ported" }
        mean = o.getJSONArray("mean").toFloats()
        den = o.getJSONArray("den").toFloats()
        val layers = o.getJSONArray("layers")
        w = Array(layers.length()) { k -> layers.getJSONObject(k).getJSONArray("w").let { rows -> Array(rows.length()) { rows.getJSONArray(it).toFloats() } } }
        b = Array(layers.length()) { k -> layers.getJSONObject(k).getJSONArray("b").toFloats() }
        inputs = mean.size
        outputs = b.last().size
    }

    private val buf = Array(w.size + 1) { k -> FloatArray(if (k == 0) inputs else b[k - 1].size) }

    fun run(obs: DoubleArray, out: DoubleArray) {
        val x0 = buf[0]
        for (i in 0 until inputs) x0[i] = (obs[i].toFloat() - mean[i]) / den[i]
        for (k in w.indices) {
            val x = buf[k]
            val y = buf[k + 1]
            for (o in y.indices) {
                val row = w[k][o]
                var s = 0f
                for (i in x.indices) s += x[i] * row[i]
                var v = s + b[k][o]
                if (k < w.size - 1) v = if (v > 0f) v else expm1(v)
                y[o] = v
            }
        }
        val last = buf[w.size]
        for (j in out.indices) out[j] = last[j].toDouble()
    }

    private fun JSONArray.toFloats() = FloatArray(length()) { getDouble(it).toFloat() }
}

/** The legs' forward kinematics, MuJoCo's way (body offset, then each hinge about its axis through its anchor); checked in Python. */
internal object LegKinematics {
    fun quatMul(a: DoubleArray, b: DoubleArray) = doubleArrayOf(
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    )

    fun rotate(q: DoubleArray, v: DoubleArray): DoubleArray {
        val n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
        val w = q[0] / n; val x = q[1] / n; val y = q[2] / n; val z = q[3] / n
        return doubleArrayOf(
            (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - z * w) * v[1] + 2 * (x * z + y * w) * v[2],
            2 * (x * y + z * w) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - x * w) * v[2],
            2 * (x * z - y * w) * v[0] + 2 * (y * z + x * w) * v[1] + (1 - 2 * (x * x + y * y)) * v[2],
        )
    }

    class Fk(val sole: DoubleArray, val index: IntArray, val anchor: Array<DoubleArray>, val axis: Array<DoubleArray>)

    fun fk(leg: GetupConfig.Leg, q: DoubleArray): Fk {
        var pos = DoubleArray(3)
        var quat = doubleArrayOf(1.0, 0.0, 0.0, 0.0)
        val idx = ArrayList<Int>()
        val anchors = ArrayList<DoubleArray>()
        val axes = ArrayList<DoubleArray>()
        for (b in leg.chain) {
            pos = add(pos, rotate(quat, b.pos))
            quat = quatMul(quat, b.quat)
            for (jt in b.joints) {
                val anchor = add(rotate(quat, jt.pos), pos)
                axes += rotate(quat, jt.axis)
                anchors += anchor
                idx += jt.index
                val a = q[jt.index] - jt.qpos0
                val s = sin(a / 2)
                quat = quatMul(quat, doubleArrayOf(cos(a / 2), jt.axis[0] * s, jt.axis[1] * s, jt.axis[2] * s))
                pos = sub(anchor, rotate(quat, jt.pos))
            }
        }
        return Fk(add(pos, rotate(quat, leg.solePos)), idx.toIntArray(), anchors.toTypedArray(), axes.toTypedArray())
    }

    fun add(a: DoubleArray, b: DoubleArray) = doubleArrayOf(a[0] + b[0], a[1] + b[1], a[2] + b[2])
    fun sub(a: DoubleArray, b: DoubleArray) = doubleArrayOf(a[0] - b[0], a[1] - b[1], a[2] - b[2])
    fun cross(a: DoubleArray, b: DoubleArray) = doubleArrayOf(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    /** Solve the 3 x 3 system m x = v (Gaussian elimination with partial pivoting). */
    fun solve3(m: Array<DoubleArray>, v: DoubleArray): DoubleArray {
        val a = Array(3) { r -> doubleArrayOf(m[r][0], m[r][1], m[r][2], v[r]) }
        for (c in 0 until 3) {
            var p = c
            for (r in c + 1 until 3) if (abs(a[r][c]) > abs(a[p][c])) p = r
            val t = a[c]; a[c] = a[p]; a[p] = t
            for (r in c + 1 until 3) {
                val f = a[r][c] / a[c][c]
                for (k in c until 4) a[r][k] -= f * a[c][k]
            }
        }
        val x = DoubleArray(3)
        for (r in 2 downTo 0) {
            var s = a[r][3]
            for (k in r + 1 until 3) s -= a[r][k] * x[k]
            x[r] = s / a[r][r]
        }
        return x
    }
}

/**
 * Line-by-line port of getup_controller.py (sha256 51c6645d…): Walk and get up v4, a residual policy (policy.onnx, 271 inputs,
 * 21 outputs) on the frozen Session 1 walker (walker.json). Up: the walker's walk + the policy's joint corrections, gait-clock
 * speed and footsteps. Down (tilted past enter_tilt_deg; on the robot by the IMU alone): the scripted get-up the policy corrects,
 * command zero, until level for phone_exit_hold_s.
 *
 * Also the carpet walk-to-run version (sha256 03e03193…, CONTROLLER_CHANGES.diff): with a "run" block in duck_config.json the
 * walker is a walk-to-run one (99 inputs: its 96 + the run target), the policy gets the run target last (274), and the command
 * eases off while tipping and ramps forward at run.accel_m_s2, as [RunController] does. Without a run block (walk_and_get_up)
 * none of that runs and every line is as before.
 */
class GetupController(
    private val c: DuckConfig,
    private val ref: Reference,
    private val g: GetupConfig,
    private val walker: WalkerNet,
    private val policy: Policy,
) : WalkController {
    private val J = c.jointCount
    private val F = ref.F
    private val A = g.resScale.size
    private val stand = c.standRad
    private val lo = c.minRad
    private val hi = c.maxRad
    private val dt = 1.0 / c.controlHz
    private val memFrames = c.memoryFrames
    private val memEvery = c.memoryEvery
    private val memWidth = 6 + 2 * J
    private val baseSize = 9 + J + J + J + 3 + 3 + 2 + 3 + J + J + J + F
    private val run = c.run
    /** self.top = np.maximum(top_plus, top_minus) */
    private val top = DoubleArray(3) { max(ref.topPlus[it], ref.topMinus[it]) }
    /** Walk to run: the run target (asked / top speeds) goes to the walker and, last, to the policy; 0 on a plain walk. */
    private val tgtN = if (run?.targetObs == true) 3 else 0

    override val jointCount = J
    override val controlHz = c.controlHz
    override val actionSize = J
    override val obsSize = baseSize + memFrames * memWidth + A + 4 + tgtN
    override val policyOutputs = A
    override val handlesFalls = true
    override val isDown get() = down
    override val downSeconds get() = downS
    override val maxDownSeconds get() = g.maxDownS
    override val ease get() = easeNow
    override val askedCommand: DoubleArray? get() = if (run != null) asked else null

    override var phase = 0.0
        private set
    private var wAction = DoubleArray(J)
    private var wPrev = DoubleArray(J)
    private var wPrev2 = DoubleArray(J)
    private val wNext = DoubleArray(J)
    /** The policy's last outputs (21), raw. */
    private var action = DoubleArray(A)
    override val lastAction: DoubleArray get() = action
    private val filt = DoubleArray(J)
    private val resFilt = DoubleArray(A)
    var resRate = 1.0
        private set
    override val raw = DoubleArray(3)
    private val command = DoubleArray(3)
    private val cmdSmooth = DoubleArray(3)
    private var mem: Array<DoubleArray>? = null

    /** Down: getting up (the scripted get-up, command zero). */
    var down = false
        private set
    /** Seconds it has been down (0 when up). */
    var downS = 0.0
        private set
    private var cycT = 0.0
    private var cycDir = 1.0
    private var qFall = DoubleArray(J)
    private var levelS = 0.0
    private var easeNow = 1.0
    private var easeHold = 0.0
    private val walkerIn = DoubleArray(baseSize + tgtN)
    private val tgt = DoubleArray(tgtN)
    private val want = DoubleArray(3)
    private val ramp = DoubleArray(3)

    override val lastObs = DoubleArray(obsSize)
    private val obs = DoubleArray(obsSize)
    private val obsF = FloatArray(obsSize)
    private val a32 = FloatArray(A)
    private val refQ = DoubleArray(J)
    private val upOrigin = DoubleArray(J)
    private val contacts = DoubleArray(F)
    private val target = DoubleArray(J)
    private val wt = DoubleArray(J)
    private val asked = DoubleArray(3)
    private val now = DoubleArray(memWidth)
    /** The walker's own targets of the last step (for a golden replay's debugging). */
    val lastWalkerTargets = DoubleArray(J)

    init {
        require(ref.J == J) { "reference.json has ${ref.J} joints, duck_config.json $J" }
        require(walker.inputs == baseSize + tgtN && walker.outputs == J) { "walker.json takes ${walker.inputs} -> ${walker.outputs}, the walk builds ${baseSize + tgtN} -> $J" }
        require(A == J + 1 + 2 * F && g.outputs == A) { "getup_config.json: $A residual outputs, expected ${J + 1 + 2 * F}" }
        require(obsSize == g.inputs) { "built $obsSize inputs, the policy takes ${g.inputs}" }
        require(g.legs.size == F) { "getup_config.json has ${g.legs.size} legs, the reference $F feet" }
        require(c.headingHoldGain == 0.0) { "this get-up loop has no heading hold (duck_config.json heading_hold_gain must be 0)" }
        reset()
    }

    override fun reset() = resetTo(null)

    /** A fresh start; [startDown] = the pose it lies in (a golden scenario that starts down: its way is chosen on the first update). */
    fun resetTo(startDown: DoubleArray?) {
        phase = 0.0
        wAction = DoubleArray(J); wPrev = DoubleArray(J); wPrev2 = DoubleArray(J)
        action = DoubleArray(A)
        filt.fill(0.0); resFilt.fill(0.0)
        resRate = 1.0
        raw.fill(0.0); command.fill(0.0); cmdSmooth.fill(0.0); asked.fill(0.0)
        mem = null
        down = false; cycT = 0.0; cycDir = 1.0; qFall = DoubleArray(J); levelS = 0.0; downS = 0.0
        easeNow = 1.0; easeHold = 0.0
        if (startDown != null) {
            down = true; cycDir = 0.0; qFall = startDown.copyOf()
        }
    }

    /** The simulator's get-up state behind one tick's observation (golden replay only). */
    class Override(val down: Boolean, val cycDir: Double, val qFall: DoubleArray)

    private fun getupUpdate(s: TickInput, ov: Override?) {
        val gv = s.gravity
        val n = max(sqrt(gv[0] * gv[0] + gv[1] * gv[1] + gv[2] * gv[2]), 1e-9)
        val tilt = acos(min(max(-gv[2] / n, -1.0), 1.0)) * 180.0 / PI
        var lean = if (gv[1] >= 0.0) 1.0 else -1.0
        var q = s.jointAngles
        val new: Boolean
        if (ov != null) {
            new = ov.down && !down
            lean = ov.cycDir
            q = ov.qFall
        } else {
            new = tilt > g.enterTiltDeg && !down
        }
        if (new) qFall = q.copyOf()
        down = down || new
        val again = down && (cycT + dt >= g.totalS)
        val first = new || (down && cycDir == 0.0) || again
        cycT = if (down && !first) cycT + dt else 0.0
        if (first) cycDir = lean
        if (again) qFall = q.copyOf()
        downS = if (down) downS + dt else 0.0
        val up: Boolean
        if (ov != null) {
            up = down && !ov.down
        } else {
            levelS = if (down && tilt < g.exitTiltDeg) levelS + dt else 0.0
            up = down && levelS >= g.phoneExitHoldS
        }
        if (up) {
            down = false
            levelS = 0.0
            downS = 0.0
        }
    }

    private fun getupOrigin(out: DoubleArray) {
        if (cycT < g.settleS) {
            for (j in 0 until J) out[j] = clip(qFall[j], lo[j], hi[j])
            return
        }
        val k = floor((cycT - g.settleS) / g.stepS).toInt()
        if (k < g.poses.size) {
            val p = g.poses[k]
            for (j in 0 until J) out[j] = clip(if (cycDir < 0) g.mirrorSign[j] * p[g.mirrorPerm[j]] else p[j], lo[j], hi[j])
        } else {
            for (j in 0 until J) out[j] = clip(upOrigin[j], lo[j], hi[j])
        }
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
        for (i in 0 until J) obs[o++] = wAction[i]
        for (i in 0 until 3) obs[o++] = command[i]
        for (i in 0 until 3) obs[o++] = 0.0
        obs[o++] = sin(2 * PI * phase)
        obs[o++] = cos(2 * PI * phase)
        for (i in 0 until 3) obs[o++] = cmdSmooth[i]
        for (i in 0 until J) obs[o++] = wPrev[i]
        for (i in 0 until J) obs[o++] = wPrev2[i]
        for (i in 0 until J) obs[o++] = refQ[i] - stand[i]
        for (i in 0 until F) obs[o++] = contacts[i]
        if (tgtN == 0) {
            walker.run(obs, wNext) // (the walker's own 96 inputs: everything so far)
        } else { // a walk-to-run walker also reads where the speed is heading (self.asked: the last step's)
            for (i in 0 until 3) tgt[i] = clip(asked[i] / max(top[i], 1e-9), -1.5, 1.5)
            obs.copyInto(walkerIn, 0, 0, baseSize)
            tgt.copyInto(walkerIn, baseSize)
            walker.run(walkerIn, wNext)
        }
        // the memory: gravity, gyro, each joint's distance from the reference, the policy's own action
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
        for (i in 0 until A) obs[o++] = action[i]
        val d = if (down) 1.0 else 0.0
        val ph = 2 * PI * cycT / g.totalS
        obs[o++] = d
        obs[o++] = d * sin(ph)
        obs[o++] = d * cos(ph)
        obs[o++] = d * cycDir
        for (i in 0 until tgtN) obs[o++] = tgt[i]
    }

    private fun swingWeights(): DoubleArray {
        val u = DoubleArray(F)
        val w = DoubleArray(F)
        val d = ref.duty
        val un = DoubleArray(3)
        ref.unit(raw, un)
        var mx = 0.0
        for (v in un) mx = max(mx, abs(v))
        val x = min(max(mx / ref.ramp, 0.0), 1.0)
        val moving = x * x * (3 - 2 * x) >= 0.05
        for (f in 0 until F) {
            u[f] = pyMod(phase - ref.offsets[f], 1.0)
            val swing = u[f] >= d
            val prog = clip((u[f] - d) / max(1.0 - d, 1e-6) / g.swingIn, 0.0, 1.0)
            val stance = clip(u[f] / max(d, 1e-6), 0.0, 1.0)
            w[f] = (if (swing) sm(prog) else 1.0 - sm(stance)) * (if (moving) 1.0 else 0.0)
        }
        return w
    }

    private fun footstepMoves(q: DoubleArray, off: Array<DoubleArray>, dq: DoubleArray) {
        dq.fill(0.0)
        val w = swingWeights()
        val off3 = Array(F) { f -> doubleArrayOf(off[f][0] * w[f], off[f][1] * w[f], 0.0) }
        if (off3.all { o -> o.all { abs(it) <= 1e-9 } }) return
        var goal: Array<DoubleArray>? = null
        val qq = DoubleArray(J)
        repeat(g.footIters) {
            for (j in 0 until J) qq[j] = q[j] + dq[j]
            val fk = Array(F) { LegKinematics.fk(g.legs[it], qq) }
            val gl = goal ?: Array(F) { f -> LegKinematics.add(fk[f].sole, off3[f]) }.also { goal = it }
            for (f in 0 until F) {
                if (off3[f].all { abs(it) < 1e-9 }) continue
                val k = fk[f]
                val cols = Array(k.index.size) { LegKinematics.cross(k.axis[it], LegKinematics.sub(k.sole, k.anchor[it])) } // A's columns
                val aat = Array(3) { r -> DoubleArray(3) { cc -> var s = 0.0; for (col in cols) s += col[r] * col[cc]; s + if (r == cc) 1e-6 else 0.0 } }
                val y = LegKinematics.solve3(aat, LegKinematics.sub(gl[f], k.sole))
                for ((n, col) in cols.withIndex()) dq[k.index[n]] += col[0] * y[0] + col[1] * y[1] + col[2] * y[2]
            }
        }
    }

    private val dq = DoubleArray(J)
    private val origin = DoubleArray(J)
    private val off = Array(F) { DoubleArray(2) }

    override fun step(input: TickInput, command: DoubleArray): DoubleArray = stepReplay(input, command, null, null, true)

    /** One tick. Replay only: [ov] the simulator's get-up state, [downAfter] its down state after the tick, [update] false on a start. */
    fun stepReplay(input: TickInput, command: DoubleArray, ov: Override?, downAfter: Boolean?, update: Boolean): DoubleArray {
        if (update) getupUpdate(input, ov)
        observation(input)
        for (i in 0 until obsSize) obsF[i] = obs[i].toFloat()
        policy.run(obsF, a32)
        val a = DoubleArray(A) { a32[it].toDouble() }
        val rate = ref.rateAt(raw)
        ref.joints(phase + c.leadS * rate, raw, upOrigin)
        for (j in 0 until J) upOrigin[j] = clip(upOrigin[j], lo[j], hi[j])
        val isDown = down
        // the walker's own targets (while down: the get-up's reach, around the get-up pose)
        if (isDown) getupOrigin(origin) else upOrigin.copyInto(origin)
        for (j in 0 until J) {
            val scale = if (isDown) g.scale else c.actionScale[j]
            filt[j] = filt[j] + g.walkerFilterAlpha * (scale * clip(wNext[j], -5.0, 5.0) - filt[j])
            wt[j] = clip(origin[j] + filt[j], lo[j], hi[j])
        }
        wt.copyInto(lastWalkerTargets)
        // the policy's corrections
        val al = g.resAlpha
        val r = DoubleArray(A)
        for (i in 0 until A) {
            resFilt[i] = resFilt[i] + al * (g.resScale[i] * clip(a[i], -5.0, 5.0) - resFilt[i])
            r[i] = resFilt[i]
        }
        if (isDown) {
            getupOrigin(wt)
            for (j in 0 until J) {
                resFilt[j] = resFilt[j] + al * (g.scale * clip(a[j], -5.0, 5.0) - resFilt[j])
                r[j] = resFilt[j]
            }
            for (i in J until A) r[i] = 0.0
        }
        resRate = min(max(1.0 + r[J], 0.0), g.phaseMax)
        for (f in 0 until F) for (k in 0..1) off[f][k] = clip(r[J + 1 + 2 * f + k], -g.footMaxM, g.footMaxM)
        footstepMoves(wt, off, dq)
        for (j in 0 until J) target[j] = clip(wt[j] + r[j] + dq[j], lo[j], hi[j])
        // the walker's own actions move on; the policy's last outputs are its next inputs
        val oldest = wPrev2
        wPrev2 = wPrev
        wPrev = wAction
        wNext.copyInto(oldest)
        wAction = oldest
        action = a
        if (raw.any { it != 0.0 } || !c.standFreeze) phase = pyMod(phase + rate * dt * resRate, 1.0)
        // the command (down: zero, it gets up first)
        val zero = downAfter ?: down
        for (i in 0 until 3) {
            val v = clip(if (zero) 0.0 else command[i], -ref.topMinus[i], ref.topPlus[i])
            asked[i] = if (abs(v) < c.deadZone[i]) 0.0 else v
        }
        ref.reachable(asked, this.command)
        asked.copyInto(want)
        c.commandRamp.copyInto(ramp)
        if (run != null) runShaping(input)
        for (i in 0 until 3) {
            raw[i] = raw[i] + clip(want[i] - raw[i], -ramp[i], ramp[i])
            if (abs(raw[i]) < 1e-9) raw[i] = 0.0
        }
        for (i in 0 until 3) cmdSmooth[i] = cmdSmooth[i] + c.commandAlpha * (this.command[i] - cmdSmooth[i])
        obs.copyInto(lastObs)
        return target
    }

    /** Walk to run, as [RunController]: ease the asked forward / sideways speed off while tipping, ramp forward at accel_m_s2. */
    private fun runShaping(input: TickInput) {
        val r = run ?: return
        val ez = r.ease
        if (ez != null) {
            val gr = input.gravity
            val norm = max(sqrt(gr[0] * gr[0] + gr[1] * gr[1] + gr[2] * gr[2]), 1e-9)
            val tilt = acos(min(max(-gr[2] / norm, -1.0), 1.0))
            val gyroXY = sqrt(input.gyro[0] * input.gyro[0] + input.gyro[1] * input.gyro[1])
            val tipping = tilt > ez.tiltDeg * (PI / 180.0) || gyroXY > ez.rateRadS
            easeHold = if (tipping) ez.holdS else max(easeHold - dt, 0.0)
            val share = if (easeHold > 0) ez.min else 1.0
            val k = (1 - ez.min) * dt / max(if (share < easeNow) ez.downS else ez.upS, 1e-3)
            easeNow = easeNow + min(max(share - easeNow, -k), k)
            want[0] = want[0] * easeNow
            want[1] = want[1] * easeNow
        }
        val up = r.accelUp
        val dn = r.accelDown
        if (up != null && dn != null) {
            val v = raw[0]
            val frac = min(max(abs(v) / max(top[0], 1e-9), 0.0), 1.0)
            val accel = if (abs(want[0]) > abs(v) && want[0] * v >= 0) up[0] + (up[1] - up[0]) * frac else dn[0] + (dn[1] - dn[0]) * frac
            ramp[0] = accel * dt
        }
    }

    private companion object {
        fun clip(v: Double, lo: Double, hi: Double) = min(max(v, lo), hi)
        fun sm(x: Double) = x * x * (3.0 - 2.0 * x)
    }
}
