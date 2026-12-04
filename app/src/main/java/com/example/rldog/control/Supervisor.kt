package com.example.rldog.control

import com.example.rldog.imu.ImuSample
import com.example.rldog.imu.ImuSource
import com.example.rldog.imu.Mount
import com.example.rldog.imu.SensorsInfo
import com.example.rldog.policy.BalanceController
import com.example.rldog.policy.GoldenResult
import com.example.rldog.policy.PolicyPackage
import com.example.rldog.policy.TickInput
import com.example.rldog.policy.WalkController
import com.example.rldog.servo.ServoIO
import com.example.rldog.servo.ServoMap
import com.example.rldog.servo.ServoState
import com.example.rldog.servo.Sts
import java.util.concurrent.ConcurrentLinkedQueue
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.asin
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

enum class Mode {
    /** Nothing sent to the servos since the app started. */
    IDLE,
    /** The stand pose was sent at 40°/s; the legs are on their way. */
    STANDING,
    /** A preset move (Sit, Stand on hind legs), getting up from one, or lining the legs up: targets 50 times a second. */
    ANIMATING,
    /** At the stand pose, holding it. */
    STAND,
    /** Every servo sent to 180°. */
    CENTER,
    /** Low to the ground: the stand pose with each thigh further back and each knee bent more. */
    SIT,
    /** The policy, 50 times a second. */
    RUNNING,
    /** Stopped: nothing is sent, the servos hold the last pose. */
    HOLD,
    /** Holding a preset's last pose (Sit, Stand on hind legs). */
    POSE,
    /** Every servo's torque was turned off. */
    TORQUE_OFF;

    /** This app is driving the legs: the stop conditions apply. */
    val driving get() = this == STANDING || this == ANIMATING || this == STAND || this == RUNNING

    /** Torque is on as far as this app knows (it sent a pose and hasn't turned torque off since). */
    val torqueOn get() = driving || this == HOLD || this == CENTER || this == SIT || this == POSE

    /** Moving the legs by itself: no one-servo tools, no switching, no leg-table changes. */
    val moving get() = this == RUNNING || this == STANDING || this == ANIMATING
}

sealed interface UiCommand {
    data object Stand : UiCommand
    data object Center : UiCommand
    data object Sit : UiCommand
    /** A preset move by name: Presets.SIT or Presets.HIND. */
    data class Preset(val name: String) : UiCommand
    data object Start : UiCommand
    data class Stop(val why: String) : UiCommand
    data class TorqueOff(val why: String) : UiCommand
    data class Select(val name: String) : UiCommand
    data class SetMount(val front: Int, val left: Int) : UiCommand
    data object ResetImuCheck : UiCommand
    data object Rescan : UiCommand
    data class SyncRead(val on: Boolean) : UiCommand
    /** Start the servo-load sign check over. */
    data object LoadSignReset : UiCommand
    data class SetServoSetup(val json: String) : UiCommand
    data class SetMiddle(val id: Int) : UiCommand
    data class Nudge(val id: Int, val deg: Double) : UiCommand
    data class TorqueOne(val id: Int, val on: Boolean) : UiCommand
}

/** Small settings that survive a restart (the phone keeps them in SharedPreferences). */
interface Settings {
    fun get(key: String): String?
    fun put(key: String, value: String)
}

/** One policy folder, its controller (with the real network on the phone) and its golden test once it has run. */
class PolicySlot(val pkg: PolicyPackage, val controller: WalkController?, val loadError: String = "") {
    @Volatile var golden: GoldenResult? = null
}

/**
 * Everything the dog does, one tick at a time on the control thread: read the servos, check what stops it, then
 * stand, run the policy, or do nothing. What the page asks for arrives through [post] and is applied between
 * ticks, so the bus and all of this state are only touched from that thread.
 */
class Supervisor(
    private val slots: List<PolicySlot>,
    private val bus: ServoIO,
    private val imu: ImuSource,
    private val settings: Settings,
) {
    val keys = KeyState()
    val stats = LoopStats()

    @Volatile var status: Status? = null
        private set

    private val commands = ConcurrentLinkedQueue<UiCommand>()

    private var mode = Mode.IDLE
    private var stopReason = ""
    private var note = ""
    private var noteUntilNs = 0L
    private var nowNs = 0L
    private var tickCount = 0L

    private var selected: PolicySlot? = slots.firstOrNull { it.pkg.name == settings.get(KEY_POLICY) } ?: slots.firstOrNull { it.pkg.name == MAIN_POLICY } ?: slots.firstOrNull()

    // Per servo id, 1..12: the newest reading and when it came.
    private val servoState = arrayOfNulls<ServoState>(MAX_ID + 1)
    private val answeredAt = LongArray(MAX_ID + 1) { NEVER }
    private val answeredNow = BooleanArray(MAX_ID + 1)
    private val hotSinceNs = LongArray(MAX_ID + 1)

    private val sample = ImuSample()
    private var input = TickInput(jointCount())
    private val command = DoubleArray(3)
    private var activeKeys = ""
    private var sentRad: DoubleArray? = null
    private var lowVoltSinceNs = 0L
    private var seenDrops = bus.drops
    private var standDeadlineNs = 0L
    /** The preset move playing (Mode.ANIMATING) and when it began. */
    private var animation: Animation? = null
    private var animStartNs = 0L
    /** The preset pose it's in or going to (Presets.SIT / HIND), null otherwise: decides how it gets up. */
    private var poseName: String? = null

    // ---- the balance policy: servo loads, failed reads, memory ----
    /** Each servo's last FAIL_WINDOW_TICKS reads (true = failed), a ring; counts kept alongside. */
    private val readFailed = Array(MAX_ID + 1) { BooleanArray(FAIL_WINDOW_TICKS) }
    private val readFails = IntArray(MAX_ID + 1)
    private val readCount = IntArray(MAX_ID + 1)
    private var readPos = 0
    /** Return Delay Time read back from each servo (µs), -1 = not read yet; tries so far. */
    private val returnDelayUs = IntArray(MAX_ID + 1) { -1 }
    private val returnDelayTries = IntArray(MAX_ID + 1)
    /** Times the balance policy's memory was emptied (each Start) since the app started. */
    private var memoryResets = 0
    private val signCheck = LoadSignCheck(12)
    private val check = ImuCheck()
    private var sensorsInfo: SensorsInfo = imu.info()

    /** The leg table saved on the phone, or null when the packages' own servos.json is used. */
    private var servoSetup: ServoSetup? = null

    init {
        val m = Mount(settings.get(KEY_FRONT)?.toIntOrNull() ?: 2, settings.get(KEY_LEFT)?.toIntOrNull() ?: -1)
        imu.mount = if (m.valid) m else Mount()
        // The check's ticks belong to the mount they were made with.
        if (settings.get(KEY_CHECK_MOUNT) == mountCode(imu.mount)) check.state = ImuCheckState.fromCode(settings.get(KEY_CHECK))
        servoSetup = settings.get(KEY_SERVO_SETUP)?.let { runCatching { ServoSetup.parse(it) }.getOrNull() }
        applyServoSetup()
        applySyncRead()
    }

    /** A balance package reads with one sync read per board (the timing it was trained for); the others as saved. */
    private fun applySyncRead() {
        bus.syncRead = selected?.pkg?.isBalance == true || settings.get(KEY_SYNC_READ) == "1"
    }

    private fun failedPct(id: Int) = if (readCount[id] == 0) Double.NaN else 100.0 * readFails[id] / readCount[id]

    /** The saved leg table becomes every package's servos.json (it's one dog); without one, a package with no servos.json gets the servo page's defaults. */
    private fun applyServoSetup() {
        for (slot in slots) {
            val pkg = slot.pkg
            val joints = pkg.config?.joints ?: continue
            val fit = pkg.servoFit
            val setup = servoSetup ?: if (pkg.servoMap == null) ServoSetup.DEFAULT else continue
            if (fit == null) continue
            try {
                pkg.useServoMap(setup.map(fit, joints), "")
            } catch (e: Exception) {
                pkg.useServoMap(null, "the leg table doesn't make a valid servos.json: ${e.message}")
            }
        }
    }

    private fun currentSetup() = servoSetup ?: ServoSetup.DEFAULT

    fun post(command: UiCommand) {
        commands.add(command)
    }

    val controlHz get() = selected?.controller?.controlHz ?: 50.0

    fun tick(nowNs: Long) {
        this.nowNs = nowNs
        tickCount++
        if (note.isNotEmpty() && nowNs > noteUntilNs) note = ""
        try {
            imu.read(sample, nowNs)
            if (tickCount % SENSOR_INFO_TICKS == 1L) sensorsInfo = imu.info()
            while (true) apply(commands.poll() ?: break)
            readBus()
            activeKeys = keys.activeKeys(nowNs)
            KeyState.command(activeKeys, command, runSpeeds(selected), keys.activeSpeed(nowNs))
            safety()
            if (!mode.moving) readReturnDelay()
            if (mode == Mode.STAND) updateSignCheck()
            when (mode) {
                Mode.STANDING -> standing()
                Mode.ANIMATING -> animating()
                Mode.RUNNING -> running()
                else -> Unit
            }
            if (mode != Mode.RUNNING && imuFresh() && check.update(sample)) saveCheck()
        } catch (t: Throwable) {
            stop("Stopped by an error in the control loop: $t")
        }
        if (tickCount % PUBLISH_TICKS == 0L) status = buildStatus()
    }

    /** The service is going away: stop sending. The servos hold where they are. */
    fun shutdown() {
        stop("The app was closed")
    }

    // ---- the page's buttons ----

    private fun apply(c: UiCommand) {
        when (c) {
            UiCommand.Stand -> stand()
            UiCommand.Center -> center()
            UiCommand.Sit -> sit()
            is UiCommand.Preset -> preset(c.name)
            UiCommand.Start -> start()
            is UiCommand.Stop -> stop(c.why)
            is UiCommand.TorqueOff -> torqueOff(c.why)
            is UiCommand.Select -> select(c.name)
            is UiCommand.SetMount -> setMount(Mount(c.front, c.left))
            UiCommand.ResetImuCheck -> {
                check.reset()
                saveCheck()
            }
            UiCommand.Rescan -> bus.rescan()
            is UiCommand.SetServoSetup -> if (mode.moving) {
                refuse("Change the leg table while stopped")
            } else {
                try {
                    servoSetup = ServoSetup.parse(c.json)
                    settings.put(KEY_SERVO_SETUP, servoSetup!!.toJson().toString())
                    applyServoSetup()
                    if (mode == Mode.STAND) mode = Mode.HOLD // the stand pose moved: Go to stand again
                    setNote("Leg table saved. Go to stand to check every leg.")
                } catch (e: Exception) {
                    refuse("That leg table isn't valid: ${e.message}")
                }
            }
            is UiCommand.SetMiddle -> servoTool(c.id) {
                if (bus.writeOne(c.id, Sts.setMiddle(c.id))) setNote("Servo ${c.id}: where it is now is its 180° from now on (saved in the servo).")
                else refuse("Servo ${c.id} didn't acknowledge. Press it again.")
            }
            is UiCommand.Nudge -> servoTool(c.id) {
                val s = servoState[c.id]
                if (s == null || nowNs - answeredAt[c.id] > SERVO_SILENT_NS) {
                    refuse("Servo ${c.id} isn't answering")
                } else {
                    // From where it is (or where it was last nudged to), at a calm 60°/s.
                    val from = nudgeTarget[c.id].takeIf { it >= 0 } ?: s.positionSteps
                    val to = (from + Math.rint(c.deg * Sts.STEPS / 360).toInt()).coerceIn(0, Sts.STEPS - 1)
                    nudgeTarget[c.id] = to
                    bus.syncMove(listOf(Sts.Move(c.id, to, Sts.speedSteps(60.0), 20)))
                    if (mode == Mode.IDLE || mode == Mode.TORQUE_OFF) mode = Mode.HOLD
                }
            }
            is UiCommand.TorqueOne -> servoTool(c.id) {
                nudgeTarget[c.id] = -1
                if (!bus.writeOne(c.id, Sts.torque(c.id, c.on))) refuse("Servo ${c.id} didn't acknowledge. Press it again.")
            }
            UiCommand.LoadSignReset -> signCheck.reset()
            is UiCommand.SyncRead -> if (mode == Mode.RUNNING) {
                refuse("Change how the bus is read while stopped")
            } else if (selected?.pkg?.isBalance == true && !c.on) {
                refuse("${selected?.pkg?.title} reads with sync read: it was trained with that timing")
            } else {
                bus.syncRead = c.on
                settings.put(KEY_SYNC_READ, if (c.on) "1" else "0")
            }
        }
    }

    private fun stand() {
        if (mode == Mode.RUNNING) {
            refuse("Stop first")
            return
        }
        val blockers = standBlockers()
        if (blockers.isNotEmpty()) {
            refuse("Stand is blocked: ${blockers.first()}")
            return
        }
        val anim = animation
        if (mode == Mode.ANIMATING && anim != null && anim.kind != Animation.Kind.PRESET) return // already getting up
        val cfg = selected!!.pkg.config!!
        val from = currentRad()
        // From a preset pose (or partway into one): straighten the hips first (the hind stand: the front legs down first).
        val getUp = Presets.getUp(cfg, poseName, from)
        if (getUp != null) {
            play(getUp)
            return
        }
        standMove()
    }

    /** Like servo_sliders.py "1. Go to the stand pose": the servos themselves move at 40°/s. */
    private fun standMove() {
        val pkg = selected!!.pkg
        val map = pkg.servoMap!!
        val stand = pkg.config!!.standRad
        // Like servo_sliders.py "1. Go to the stand pose": one sync write per board, 40°/s, acceleration 20.
        val speed = Sts.speedSteps(STAND_DEG_S)
        bus.syncMove(List(stand.size) { j -> Sts.Move(map.ids[j], map.servoSteps(j, stand[j]), speed, STAND_ACC) })
        sentRad = stand.copyOf()
        nudgeTarget.fill(-1)
        var farthest = 0.0
        for (j in stand.indices) farthest = max(farthest, abs(input.jointAngles[j] - stand[j]) * DEG)
        standDeadlineNs = nowNs + ((farthest / STAND_DEG_S + STAND_EXTRA_S) * 1e9).toLong()
        mode = Mode.STANDING
        poseName = null
        stopReason = ""
    }

    private fun standing() {
        val stand = selected!!.pkg.config!!.standRad
        val off = (stand.indices).filter { abs(input.jointAngles[it] - stand[it]) * DEG > STAND_TOLERANCE_DEG }
        if (off.isEmpty() || nowNs >= standDeadlineNs) {
            mode = Mode.STAND
            if (off.isNotEmpty()) setNote("Not every joint got to the stand pose: " + off.joinToString { "${jointName(it)} is %.1f° off".format((input.jointAngles[it] - stand[it]) * DEG) })
            if (startWhenStanding) {
                startWhenStanding = false
                start()
            }
        }
    }

    private var startWhenStanding = false

    /** Every servo that answers to 180°, like servo_sliders.py "Centre every servo": 120°/s, acceleration 30. */
    private fun center() {
        if (mode == Mode.RUNNING) {
            refuse("Stop first")
            return
        }
        val found = ALL_IDS.filter { it !in bus.missing() }
        if (found.isEmpty()) {
            refuse("No servo found on either board")
            return
        }
        bus.syncMove(found.map { Sts.Move(it, Sts.STEPS / 2, Sts.speedSteps(120.0), 30) })
        nudgeTarget.fill(-1)
        sentRad = null
        startWhenStanding = false
        animation = null
        poseName = null
        mode = Mode.CENTER
        stopReason = ""
    }

    /** The stand pose lowered: thighs SIT_DEG further back, knees SIT_DEG more bent, so the shins keep their angle. */
    private fun sitPose(): DoubleArray {
        val cfg = selected!!.pkg.config!!
        return DoubleArray(cfg.jointCount) { j ->
            val d = when {
                cfg.joints[j].endsWith("_upper") -> -SIT_DEG / DEG
                cfg.joints[j].endsWith("_knee") -> SIT_DEG / DEG
                else -> 0.0
            }
            (cfg.standRad[j] + d).coerceIn(cfg.minRad[j], cfg.maxRad[j])
        }
    }

    private fun sit() {
        if (mode == Mode.RUNNING || mode == Mode.ANIMATING) {
            refuse("Stop first")
            return
        }
        val blockers = standBlockers()
        if (blockers.isNotEmpty()) {
            refuse("Sit is blocked: ${blockers.first()}")
            return
        }
        val map = selected!!.pkg.servoMap!!
        val pose = sitPose()
        val speed = Sts.speedSteps(STAND_DEG_S)
        bus.syncMove(List(pose.size) { j -> Sts.Move(map.ids[j], map.servoSteps(j, pose[j]), speed, STAND_ACC) })
        sentRad = pose
        nudgeTarget.fill(-1)
        startWhenStanding = false
        animation = null
        poseName = null
        mode = Mode.SIT
        stopReason = ""
    }

    /** Where the legs are: what the servos report when all of them answered just now, else what was last sent. */
    private fun currentRad(): DoubleArray {
        val map = selected!!.pkg.servoMap!!
        val fresh = map.ids.all { nowNs - answeredAt[it] <= SERVO_SILENT_NS }
        val sent = sentRad
        return if (fresh || sent == null || sent.size != input.jointAngles.size) input.jointAngles.copyOf() else sent.copyOf()
    }

    private fun preset(name: String) {
        if (mode == Mode.RUNNING || (mode == Mode.ANIMATING && animation?.kind != Animation.Kind.PRESET)) {
            refuse("Stop first")
            return
        }
        val blockers = standBlockers()
        if (blockers.isNotEmpty()) {
            refuse("That's blocked: ${blockers.first()}")
            return
        }
        val cfg = selected!!.pkg.config!!
        val from = currentRad()
        val anim = when (name) {
            Presets.SIT -> Presets.sit(cfg, from)
            Presets.HIND -> {
                // Up onto the hind legs only from standing (or from up there already: kick again).
                val standing = cfg.standRad.indices.all { abs(from[it] - cfg.standRad[it]) * DEG <= START_TOLERANCE_DEG }
                if (!standing && poseName != Presets.HIND) {
                    refuse("Go to stand first: it gets up on its hind legs from the stand pose")
                    return
                }
                Presets.hindStand(cfg, from)
            }
            else -> {
                refuse("There is no preset called $name")
                return
            }
        }
        startWhenStanding = false
        poseName = name
        play(anim)
    }

    private fun play(anim: Animation) {
        animation = anim
        animStartNs = nowNs
        nudgeTarget.fill(-1)
        mode = Mode.ANIMATING
        stopReason = ""
        animating()
    }

    /** One tick of the preset move: the eased targets, no servo speed limit (like walking), then what comes next. */
    private fun animating() {
        val anim = animation ?: run {
            mode = Mode.HOLD
            return
        }
        val map = selected!!.pkg.servoMap!!
        val pose = anim.at((nowNs - animStartNs) / 1e9)
        if (pose != null) {
            bus.syncMove(List(pose.size) { j -> Sts.Move(map.ids[j], map.servoSteps(j, pose[j]), 0, 0) })
            sentRad = pose.copyOf()
            return
        }
        // Done: send the last pose once more, then on to whatever follows.
        val end = anim.endRad
        bus.syncMove(List(end.size) { j -> Sts.Move(map.ids[j], map.servoSteps(j, end[j]), 0, 0) })
        sentRad = end.copyOf()
        animation = null
        when (anim.kind) {
            Animation.Kind.PRESET -> mode = Mode.POSE
            Animation.Kind.GET_UP -> {
                poseName = null
                standMove()
            }
        }
    }

    private fun start() {
        if (mode != Mode.STAND && mode != Mode.RUNNING) {
            // Not standing yet: go to the stand pose first, then start by itself.
            val blockers = startBlockers()
            if (blockers.isNotEmpty()) {
                refuse("Start is blocked: ${blockers.first()}")
                return
            }
            if (mode == Mode.ANIMATING && animation?.kind != Animation.Kind.PRESET) { // getting up already
                startWhenStanding = true
                return
            }
            stand()
            startWhenStanding = mode == Mode.STANDING || mode == Mode.ANIMATING
            return
        }
        val blockers = startBlockers()
        if (blockers.isNotEmpty()) {
            refuse("Start is blocked: ${blockers.first()}")
            return
        }
        val controller = selected!!.controller!!
        if (controller is BalanceController) {
            // On this dog the sign is servos.json's (sign(k)), not Build's; reset() below empties the memory too.
            selected!!.pkg.liveLoadSign()?.let { controller.loadSign = it }
            memoryResets++
        }
        controller.reset()
        stats.resetCounts()
        keys.clear(nowNs)
        mode = Mode.RUNNING
        stopReason = ""
    }

    /** Stop sending; the servos hold the last pose they were sent. */
    private fun stop(why: String) {
        startWhenStanding = false
        animation = null
        if (mode.driving || mode == Mode.CENTER) {
            mode = Mode.HOLD
            stopReason = why
        } else {
            setNote(why)
        }
        keys.clear(nowNs)
    }

    private fun torqueOff(why: String) {
        val failed = bus.torque(ALL_IDS, false)
        mode = Mode.TORQUE_OFF
        sentRad = null
        animation = null
        poseName = null
        startWhenStanding = false
        stopReason = if (failed.isEmpty()) why else "$why. Servos ${failed.joinToString()} didn't confirm torque off: press Torque off again."
        keys.clear(nowNs)
    }

    private fun select(name: String) {
        val slot = slots.firstOrNull { it.pkg.name == name } ?: run {
            refuse("There is no policy called $name")
            return
        }
        if (slot === selected) return
        if (mode.moving) {
            refuse("Switching policies is only allowed while stopped: press Stop first")
            return
        }
        val oldStand = selected?.pkg?.config?.standRad
        selected = slot
        settings.put(KEY_POLICY, name)
        input = TickInput(jointCount())
        applySyncRead()
        val newStand = slot.pkg.config?.standRad
        if (mode == Mode.STAND && (oldStand == null || newStand == null || oldStand.indices.any { abs(oldStand[it] - newStand[it]) * DEG > 0.5 })) {
            mode = Mode.HOLD
            stopReason = "$name has a different stand pose: press Stand again"
        }
    }

    private fun setMount(m: Mount) {
        if (!m.valid) {
            refuse("The front and the left can't be the same phone axis")
            return
        }
        if (mode == Mode.RUNNING) {
            refuse("Change the mounting while stopped")
            return
        }
        imu.mount = m
        settings.put(KEY_FRONT, m.front.toString())
        settings.put(KEY_LEFT, m.left.toString())
        check.reset()
        saveCheck()
    }

    private fun saveCheck() {
        settings.put(KEY_CHECK, check.state.toCode())
        settings.put(KEY_CHECK_MOUNT, mountCode(imu.mount))
    }

    private fun refuse(why: String) = setNote(why)

    /** Where each servo was last nudged to (steps), -1 = start from where it reads. */
    private val nudgeTarget = IntArray(MAX_ID + 1) { -1 }

    /** One-servo tools: only while nothing is being driven. */
    private inline fun servoTool(id: Int, action: () -> Unit) {
        when {
            id !in 1..MAX_ID -> refuse("No servo $id")
            mode.moving -> refuse("Stop first: these move one servo at a time")
            else -> action()
        }
    }

    private fun setNote(text: String) {
        note = text
        noteUntilNs = nowNs + NOTE_NS
    }

    // ---- every tick ----

    private fun readBus() {
        val t0 = System.nanoTime()
        val answers = bus.readAll(nowNs + READ_BUDGET_NS)
        stats.recordBus(System.nanoTime() - t0)
        answeredNow.fill(false)
        for ((id, a) in answers) {
            if (id !in 1..MAX_ID) continue
            // A reply mangled on the bus can still pass the 8-bit checksum: a reading no servo could give is no answer.
            if (a.state.tempC > MAX_PLAUSIBLE_C || a.state.volts < 5.0 || a.state.volts > 16.0) continue
            servoState[id] = a.state
            answeredAt[id] = nowNs
            answeredNow[id] = true
        }
        // Each found servo's read this tick, worked or failed, into its 5 s window.
        val notFound = bus.missing().toSet()
        for (id in 1..MAX_ID) {
            if (id in notFound || answeredAt[id] == NEVER) continue
            val failed = !answeredNow[id]
            if (readCount[id] == FAIL_WINDOW_TICKS) { if (readFailed[id][readPos]) readFails[id]-- } else readCount[id]++
            readFailed[id][readPos] = failed
            if (failed) readFails[id]++
        }
        readPos = (readPos + 1) % FAIL_WINDOW_TICKS
        val map = selected?.pkg?.servoMap ?: return
        if (map.joints.size != input.jointAngles.size) return
        // The balance policy's load inputs: this tick's raw word where the read worked, the flag where it didn't.
        // Nothing is held here: the controller holds the last good value (it has to see the flag).
        for (j in map.joints.indices) {
            val id = map.ids[j]
            val ok = id in 1..MAX_ID && answeredNow[id]
            input.loadOk[j] = ok
            input.loadRaw[j] = if (ok) servoState[id]!!.loadRaw else 0
        }
        // A servo that didn't answer this tick keeps its last reading, as servo_sliders.py policy_loop does.
        for (j in map.joints.indices) {
            val id = map.ids[j]
            if (id !in 1..MAX_ID || !answeredNow[id]) continue
            val s = servoState[id]!!
            input.jointAngles[j] = map.jointRad(j, s.positionDeg)
            input.jointSpeeds[j] = map.jointSpeedRadS(j, s.speedDegS)
            input.jointLoads[j] = s.loadPct
        }
    }

    private fun imuFresh() = sample.ageNs <= IMU_STALE_NS

    /** Return Delay Time (address 7, 2 µs units) of one servo a tick, while nothing moves; three tries each. */
    private fun readReturnDelay() {
        val notFound = bus.missing().toSet()
        val id = (1..MAX_ID).firstOrNull { returnDelayUs[it] < 0 && returnDelayTries[it] < 3 && it !in notFound && answeredAt[it] != NEVER } ?: return
        returnDelayTries[id]++
        bus.readRegister(id, Sts.REG_RETURN_DELAY, 1)?.let { returnDelayUs[id] = (it[0].toInt() and 0xFF) * 2 }
    }

    /** Holding the stand pose: each joint pushed by hand, its load in the joint's sign against which way it was pushed. */
    private fun updateSignCheck() {
        val map = selected?.pkg?.servoMap ?: return
        val sent = sentRad ?: return
        if (sent.size != map.joints.size || signCheck.joints != map.joints.size) return
        for (j in map.joints.indices) {
            val id = map.ids[j]
            if (!answeredNow[id]) continue
            val sign = if (map.joints[j].k < 0) -1.0 else 1.0
            signCheck.update(j, (input.jointAngles[j] - sent[j]) * DEG, sign * servoState[id]!!.loadPct)
        }
    }

    private fun safety() {
        if (bus.drops != seenDrops) {
            seenDrops = bus.drops
            stop("A board dropped off USB (${bus.lastDrop})")
        }
        // A fallen dog holding a pose fights the floor with every servo: let go. (A policy that gets up by itself is let try:
        // while it's down only its own limit applies, down longer than that and torque goes off.)
        val walker = selected?.controller
        if (mode == Mode.RUNNING && walker != null && walker.handlesFalls) {
            if (walker.isDown && walker.downSeconds > walker.maxDownSeconds) {
                torqueOff("Fell and didn't get up within %.0f s. Torque is off".format(walker.maxDownSeconds))
                return
            }
        } else if (mode == Mode.RUNNING && imuFresh() && sample.gravity[2] > TIP_GRAVITY_Z) {
            torqueOff("Tipped over: gravity z is %.2f, more than about 60° of tilt. Torque is off".format(sample.gravity[2]))
            return
        }
        val volts = batteryVolts()
        lowVoltSinceNs = if (volts.isNaN() || volts >= MIN_VOLTS) 0L else if (lowVoltSinceNs == 0L) nowNs else lowVoltSinceNs
        if (!mode.driving) return
        if (!imuFresh()) {
            stop(if (sample.ageNs == Long.MAX_VALUE) "The IMU has no reading" else "The IMU stopped updating (nothing for %.0f ms)".format(sample.ageNs / 1e6))
            return
        }
        val map = selected?.pkg?.servoMap ?: run {
            stop("No servos.json")
            return
        }
        for (j in map.joints.indices) {
            val id = map.ids[j]
            if (nowNs - answeredAt[id] > SERVO_SILENT_NS) {
                stop(
                    if (answeredAt[id] == NEVER) "Servo $id (${jointName(j)}) has never answered"
                    else "Servo $id (${jointName(j)}) didn't answer for %.2f s".format((nowNs - answeredAt[id]) / 1e9),
                )
                return
            }
            val t = servoState[id]?.tempC ?: 0
            if (t <= MAX_TEMP_C) hotSinceNs[id] = 0L else if (hotSinceNs[id] == 0L) hotSinceNs[id] = nowNs
            // Real heat builds slowly: over the limit for a whole second, not one reading.
            if (hotSinceNs[id] != 0L && nowNs - hotSinceNs[id] >= HOT_FOR_NS) {
                stop("Servo $id (${jointName(j)}) is at $t °C, over $MAX_TEMP_C °C")
                return
            }
        }
        if (lowVoltSinceNs != 0L && nowNs - lowVoltSinceNs >= LOW_VOLT_FOR_NS) {
            stop("The battery is at %.1f V, under %.1f V (3S)".format(volts, MIN_VOLTS))
        }
    }

    private fun running() {
        val slot = selected!!
        val pkg = slot.pkg
        val map = pkg.servoMap!!
        val stand = pkg.config!!.standRad
        sample.gravity.copyInto(input.gravity)
        sample.gyro.copyInto(input.gyro)
        sample.accG.copyInto(input.accG)
        val controller = slot.controller!!
        val t = controller.step(input, command)
        val out = sentRad?.takeIf { it.size == t.size } ?: DoubleArray(t.size).also { sentRad = it }
        // Getting up after a fall needs the legs' whole range (the controller holds its targets to the joint limits); otherwise
        // never more than 45° from the stand pose.
        val gettingUp = controller.handlesFalls && controller.isDown
        val cfg = pkg.config!!
        for (j in t.indices) {
            out[j] = if (t[j].isNaN()) throw IllegalStateException("the controller gave NaN for ${jointName(j)}")
            else if (gettingUp) min(max(t[j], cfg.minRad[j]), cfg.maxRad[j])
            else min(max(t[j], stand[j] - LIMIT_RAD), stand[j] + LIMIT_RAD)
        }
        // speed 0 and acceleration 0: no limit, the servos' full response, as the policy was trained.
        bus.syncMove(List(t.size) { j -> Sts.Move(map.ids[j], map.servoSteps(j, out[j]), 0, 0) })
    }

    // ---- what may start ----

    private fun jointCount() = selected?.pkg?.config?.jointCount ?: 12

    private fun jointName(j: Int) = selected?.pkg?.config?.joints?.getOrNull(j) ?: "joint $j"

    /** Median of the voltages the servos reported in the last 0.2 s: one bad reading can't stop it or hide a flat battery. */
    private fun batteryVolts(): Double {
        val v = (1..MAX_ID).filter { nowNs - answeredAt[it] <= SERVO_SILENT_NS }.mapNotNull { servoState[it]?.volts }.sorted()
        if (v.isEmpty()) return Double.NaN
        return if (v.size % 2 == 1) v[v.size / 2] else (v[v.size / 2 - 1] + v[v.size / 2]) / 2
    }

    private fun goldenProblem(slot: PolicySlot): String? {
        val g = slot.golden
        return when {
            !slot.pkg.runnable -> "this policy can't run: ${slot.pkg.problems.joinToString("; ")}"
            slot.controller == null -> "the policy couldn't be loaded: ${slot.loadError}"
            g == null -> "the golden test is still running"
            !g.ok -> "this policy's golden test failed, so it may not power the legs (${g.summary})"
            else -> null
        }
    }

    /** Stand needs servos.json and its twelve servos found. */
    private fun standBlockers(): List<String> {
        val b = ArrayList<String>()
        val slot = selected ?: return listOf("there's no policy in assets/policies/")
        val map: ServoMap = slot.pkg.servoMap ?: return listOf(slot.pkg.servoProblem)
        val notFound = bus.missing().toSet()
        val missing = map.ids.filter { it in notFound }
        if (missing.isNotEmpty()) b += "servos ${missing.joinToString()} aren't found on either board" + if (bus.scanning) " (still looking)" else ""
        return b
    }

    /** Walking also needs the golden test passed, every servo answering and the IMU. */
    private fun startBlockers(): List<String> {
        val b = ArrayList(standBlockers())
        val slot = selected ?: return b
        goldenProblem(slot)?.let { b += it }
        val map = slot.pkg.servoMap
        if (map != null && b.isEmpty() && mode == Mode.STAND) {
            val silent = map.ids.filter { nowNs - answeredAt[it] > SERVO_SILENT_NS }
            if (silent.isNotEmpty()) b += "servos ${silent.joinToString()} aren't answering"
        }
        if (sample.ageNs == Long.MAX_VALUE) b += "no IMU reading yet"
        if (mode == Mode.RUNNING) b += "it's already running"
        return b
    }

    // ---- what the page sees ----

    private fun buildStatus(): Status {
        val slot = selected
        val pkg = slot?.pkg
        val map = pkg?.servoMap
        val stand = pkg?.config?.standRad
        val silent = keys.silent(nowNs)
        val g = sample.gravity
        val gNorm = sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).takeIf { it > 1e-6 } ?: 1.0
        val warnings = ArrayList<String>()
        if (!check.state.passed) warnings += "The IMU check isn't done yet: keep the dog in the air until it is."
        if (mode == Mode.RUNNING && silent) warnings += "No command from the page for 0.5 s: command zero, standing in place."
        val flagged = (1..MAX_ID).filter { (servoState[it]?.error ?: 0) != 0 }
        if (flagged.isNotEmpty()) warnings += "Servos reporting an error flag: " + flagged.joinToString { "$it (0x%02X)".format(servoState[it]!!.error) }
        if (bus.conflicts.isNotEmpty()) warnings += "Servos ${bus.conflicts.joinToString()} answer on both boards: each id must be on one board only."
        val layout = bus.layoutText()
        val servos = (1..MAX_ID).map { id ->
            val s = servoState[id]
            val j = map?.ids?.indexOf(id) ?: -1
            ServoStatus(
                id = id,
                joint = if (j >= 0) map!!.joints[j].joint else "",
                label = if (j >= 0) pkg!!.config?.jointLabels?.getOrNull(j).orEmpty() else "",
                board = layout.entries.firstOrNull { id in it.value }?.key.orEmpty(),
                answered = nowNs - answeredAt[id] <= SERVO_SILENT_NS,
                ageMs = if (answeredAt[id] == NEVER) -1.0 else (nowNs - answeredAt[id]) / 1e6,
                servoDeg = s?.positionDeg ?: Double.NaN,
                jointDeg = if (j >= 0 && s != null) map!!.jointRad(j, s.positionDeg) * DEG else Double.NaN,
                targetDeg = if (j >= 0) sentRad?.getOrNull(j)?.let { it * DEG } ?: Double.NaN else Double.NaN,
                standDeg = if (j >= 0) stand?.getOrNull(j)?.let { it * DEG } ?: Double.NaN else Double.NaN,
                loadPct = s?.loadPct ?: Double.NaN,
                tempC = s?.tempC ?: -1,
                volts = s?.volts ?: Double.NaN,
                currentMa = s?.currentMa ?: Double.NaN,
                error = s?.error ?: 0,
                loadJointPct = if (j >= 0 && s != null) (if (map!!.joints[j].k < 0) -s.loadPct else s.loadPct) else Double.NaN,
                failedPct = failedPct(id),
                returnDelayUs = returnDelayUs[id],
            )
        }
        val balancePkg = pkg?.takeIf { it.isBalance }
        if (balancePkg != null) {
            val mismatch = balancePkg.loadSignMismatch()
            if (mismatch.isNotEmpty()) warnings += "servos.json and robot_config.json disagree about which way these servos turn (load sign): " +
                mismatch.joinToString() + ". The app uses servos.json's; check the leg table."
            if (signCheck.allBackwards) warnings += "Load sign check: every joint reads the wrong way round. The ST3215's direction bit means the " +
                "opposite of what was assumed: tell whoever trained the policy (don't flip it in the app)."
        }
        val badReads = servos.filter { it.failedPct > FAIL_WARN_PCT && readCount[it.id] >= 50 }
        if (badReads.isNotEmpty()) warnings += "Failed reads over 5 % in the last 5 s: " + badReads.joinToString { "servo ${it.id} %.0f %%".format(it.failedPct) }
        val balance = balancePkg?.let { bp ->
            val cfg = bp.config!!
            BalanceStatus(
                memoryResets = memoryResets,
                joints = cfg.joints,
                signPlus = signCheck.plus.toList(),
                signMinus = signCheck.minus.toList(),
                signPlusLoad = signCheck.plusLoad.copyOf(),
                signMinusLoad = signCheck.minusLoad.copyOf(),
                signAllPassed = signCheck.allPassed,
                loadSignMismatch = bp.loadSignMismatch(),
                loadsHeld = (slot.controller as? BalanceController)?.loadHeld?.copyOf(),
            )
        }
        return Status(
            mode = mode,
            doing = doingText(silent),
            stopReason = stopReason,
            note = note,
            policies = slots.map { policyStatus(it) },
            selected = pkg?.name.orEmpty(),
            canSwitch = !mode.moving,
            standBlockers = if (mode == Mode.RUNNING) emptyList() else standBlockers(),
            startBlockers = if (mode == Mode.RUNNING) emptyList() else startBlockers(),
            warnings = warnings,
            loopHz = stats.hz,
            late = stats.late,
            ticks = stats.ticks,
            worstTickMs = stats.worstMs,
            busMs = stats.busMs,
            busWorstMs = stats.busWorstMs,
            syncRead = bus.syncRead,
            keys = activeKeys,
            command = command.copyOf(),
            raw = slot?.controller?.raw?.copyOf() ?: DoubleArray(3),
            asked = slot?.controller?.askedCommand?.copyOf(),
            ease = slot?.controller?.ease ?: 1.0,
            silent = silent,
            gravity = g.copyOf(),
            gyro = sample.gyro.copyOf(),
            acc = sample.accG.copyOf(),
            imuAgeMs = if (sample.ageNs == Long.MAX_VALUE) -1.0 else sample.ageNs / 1e6,
            tiltDeg = acos((-g[2] / gNorm).coerceIn(-1.0, 1.0)) * DEG,
            noseDownDeg = asin((g[0] / gNorm).coerceIn(-1.0, 1.0)) * DEG,
            leftDownDeg = asin((g[1] / gNorm).coerceIn(-1.0, 1.0)) * DEG,
            sensors = sensorsInfo,
            check = check.state,
            mount = imu.mount,
            servos = servos,
            boards = layout,
            missing = bus.missing(),
            scanning = bus.scanning,
            conflicts = bus.conflicts,
            batteryV = batteryVolts(),
            hottestC = (1..MAX_ID).maxOf { servoState[it]?.tempC ?: -1 },
            servoSetup = currentSetup().toJson().toString(),
            servoSetupSaved = servoSetup != null,
            balance = balance,
        )
    }

    /** A walk-to-run package's top speeds (the page's slider and Run); null for a walk package (W A S D = ±1). */
    private fun runSpeeds(slot: PolicySlot?) = slot?.pkg?.config?.takeIf { it.run != null }?.topSpeeds

    private fun policyStatus(slot: PolicySlot): PolicyStatus {
        val g = slot.golden
        val (state, text) = when {
            !slot.pkg.runnable -> "error" to slot.pkg.problems.joinToString("; ")
            slot.controller == null -> "error" to "couldn't load: ${slot.loadError}"
            g == null -> "running" to "golden test running…"
            g.error.isNotEmpty() -> "fail" to g.summary
            else -> (if (g.ok) "pass" else "fail") to g.summary
        }
        return PolicyStatus(
            name = slot.pkg.name,
            title = slot.pkg.title,
            pageNotes = slot.pkg.pageNotes,
            notes = slot.pkg.notes,
            golden = state,
            goldenText = text,
            problems = slot.pkg.problems,
            servoProblem = slot.pkg.servoProblem,
            selected = slot === selected,
            controller = slot.pkg.port?.name.orEmpty(),
            run = runSpeeds(slot),
        )
    }

    private fun doingText(silent: Boolean) = when (mode) {
        Mode.IDLE -> "Idle: nothing has been sent to the servos yet."
        Mode.STANDING -> "Going to the stand pose at ${STAND_DEG_S.toInt()}°/s…"
        Mode.ANIMATING -> "Moving: ${animation?.name?.let { PRESET_NAMES[it] ?: it } ?: "…"}…"
        Mode.POSE -> "Holding: ${PRESET_NAMES[poseName] ?: poseName}. Go to stand gets it up."
        Mode.STAND -> "Standing at the stand pose. Check every leg by eye, then Start walking."
        Mode.CENTER -> "Every servo sent to 180°."
        Mode.SIT -> "Sitting: low to the ground. Go to stand or Start walking to get up."
        Mode.RUNNING -> selected?.controller?.takeIf { it.handlesFalls && it.isDown }?.let {
            "Fallen: getting up (%.1f s of %.0f s)…".format(it.downSeconds, it.maxDownSeconds)
        } ?: ("Walking: ${selected?.pkg?.name} is running." + if (silent) " No command from the page for 0.5 s, so it stands in place." else "")
        Mode.HOLD -> "Stopped: nothing is being sent, the servos hold the last pose. Torque off lets the legs go."
        Mode.TORQUE_OFF -> "Torque off: the legs are limp."
    }

    companion object {
        const val MAX_ID = 12
        private const val NEVER = Long.MIN_VALUE / 2
        val ALL_IDS = IntArray(MAX_ID) { it + 1 }
        const val DEG = 180.0 / PI

        const val STAND_DEG_S = 40.0
        /** How much further each thigh tips back and each knee bends for Sit. */
        const val SIT_DEG = 25.0
        const val STAND_ACC = 20
        const val STAND_EXTRA_S = 1.5
        const val STAND_TOLERANCE_DEG = 3.0
        /** The failed-read rate is over the last 5 s (250 ticks at 50 Hz); warn above 5 %. */
        const val FAIL_WINDOW_TICKS = 250
        const val FAIL_WARN_PCT = 5.0
        val PRESET_NAMES = mapOf(Presets.SIT to "Sit", Presets.HIND to "Stand on hind legs")
        const val START_TOLERANCE_DEG = 10.0
        /** No target further than 45° from the stand pose. */
        const val LIMIT_RAD = 45.0 / DEG
        /** gravity z above -0.5: about 60° of tilt */
        const val TIP_GRAVITY_Z = -0.5
        const val SERVO_SILENT_NS = 200_000_000L
        const val IMU_STALE_NS = 200_000_000L
        const val MAX_TEMP_C = 70
        const val MAX_PLAUSIBLE_C = 120
        const val HOT_FOR_NS = 1_000_000_000L
        const val MIN_VOLTS = 9.9
        const val LOW_VOLT_FOR_NS = 1_000_000_000L
        /** The bus reads must be done this long into a 20 ms tick, leaving the rest for the policy and the writes. */
        const val READ_BUDGET_NS = 12_000_000L
        const val MIN_RATE = 0.95
        private const val NOTE_NS = 6_000_000_000L
        private const val SENSOR_INFO_TICKS = 25L
        private const val PUBLISH_TICKS = 5L

        /** The saved pick. Renamed from "policy" when the main policy came in (2026-11-23): a pick saved before then is forgotten once, so the app opens on the main policy. */
        const val KEY_POLICY = "policy_2"
        /** The policy the app opens on until another is picked on the page; listed first. */
        const val MAIN_POLICY = "main_walk_run_get_up"
        const val KEY_FRONT = "mount_front"
        const val KEY_LEFT = "mount_left"
        const val KEY_CHECK = "imu_check"
        const val KEY_CHECK_MOUNT = "imu_check_mount"
        const val KEY_SYNC_READ = "sync_read"
        const val KEY_SERVO_SETUP = "servo_setup"

        fun mountCode(m: Mount) = "${m.front},${m.left}"
    }
}
