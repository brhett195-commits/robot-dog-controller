package com.example.rldog

import com.example.rldog.control.Mode
import com.example.rldog.control.PolicySlot
import com.example.rldog.control.Settings
import com.example.rldog.control.Supervisor
import com.example.rldog.control.UiCommand
import com.example.rldog.imu.ImuSample
import com.example.rldog.imu.ImuSource
import com.example.rldog.imu.Mount
import com.example.rldog.imu.SensorInfo
import com.example.rldog.imu.SensorsInfo
import com.example.rldog.policy.GoldenResult
import com.example.rldog.policy.PolicyPackage
import com.example.rldog.servo.Answer
import com.example.rldog.servo.ServoIO
import com.example.rldog.servo.ServoMap
import com.example.rldog.servo.ServoState
import com.example.rldog.servo.Sts
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import kotlin.math.abs

/** The dog in software: twelve servos that go where they are told, and an IMU that says what the test says. */
class SupervisorTest {
    private val pkg = run {
        val dir = File(Fixtures.policiesDir, "walk")
        val cfg = Fixtures.walk.config!!
        // servos.json isn't in the package yet: a made-up one, ids 1–12 in joint order, k ±1.
        val servos = """{"joints":[${cfg.joints.mapIndexed { i, j -> """{"joint":"$j","servo_id":${i + 1},"k":${if (i % 2 == 0) 1 else -1},"off":${i * 1.5}}""" }.joinToString(",")}]}"""
        PolicyPackage("walk") { name -> if (name == "servos.json") servos.toByteArray() else File(dir, name).takeIf { it.isFile }?.readBytes() }
    }
    private val map: ServoMap = pkg.servoMap!!

    private inner class FakeBus : ServoIO {
        val posSteps = IntArray(13) { 2048 }
        val loadRaw = IntArray(13)
        var temp = 40
        var volts = 12.0
        val silent = HashSet<Int>()
        val moves = ArrayList<List<Sts.Move>>()
        var torqueOffs = 0
        override fun readAll(deadlineNs: Long) = (1..12).filter { it !in silent }
            .associateWith { Answer(ServoState(posSteps[it], 0, 1.0, volts, temp, 10.0, 0, loadRaw[it]), deadlineNs) }
        override fun syncMove(moves: List<Sts.Move>) {
            this.moves += moves
            for (m in moves) posSteps[m.id] = m.steps
        }
        override fun torque(ids: IntArray, on: Boolean, tries: Int): List<Int> { torqueOffs++; return emptyList() }
        override fun missing() = emptyList<Int>()
        override fun layoutText() = mapOf("A" to (1..6).toList(), "B" to (7..12).toList())
        override var drops = 0
        override val lastDrop = "A: unplugged"
        override val scanning = false
        override val conflicts = emptySet<Int>()
        override var syncRead = false
        override fun rescan() = Unit
        val written = ArrayList<String>()
        override fun writeOne(id: Int, packet: ByteArray): Boolean {
            written += packet.joinToString(" ") { "%02X".format(it) }
            return true
        }
    }

    private class FakeImu : ImuSource {
        val gravity = doubleArrayOf(0.0, 0.0, -1.0)
        var ageNs = 1_000_000L
        override var mount = Mount()
        override fun read(into: ImuSample, nowNs: Long) {
            gravity.copyInto(into.gravity); into.ageNs = ageNs
        }
        override fun info() = SensorsInfo(SensorInfo(true, "g", 400.0), SensorInfo(true, "grav", 400.0), SensorInfo(true, "a", 400.0))
    }

    private val bus = FakeBus()
    private val imu = FakeImu()
    private val settings = object : Settings {
        val m = HashMap<String, String>()
        override fun get(key: String) = m[key]
        override fun put(key: String, value: String) { m[key] = value }
    }
    private val slot = PolicySlot(pkg, pkg.newController { _, a -> a.fill(0f) }).also { it.golden = GoldenResult(true, 240, 0.0, 0.0) }
    private val sup = Supervisor(listOf(slot), bus, imu, settings)
    private var t = 1_000_000_000L

    private fun ticks(n: Int) = repeat(n) {
        sup.tick(t)
        sup.stats.record(t, t, t + 2_000_000, 20_000_000, 0)
        t += 20_000_000
    }

    private fun mode() = sup.status!!.mode

    /** Long enough for any stand-up (from a preset pose: the get-up move, then the stand move at 40°/s). */
    private val STAND_TICKS = 150

    private fun jointDeg(j: Int, m: Sts.Move) = Math.toDegrees(map.jointRad(j, m.steps * 360.0 / 4096))
    private fun jointIndex(name: String) = pkg.config!!.joints.indexOf(name)

    private fun standUp() {
        ticks(60)
        sup.post(UiCommand.Stand)
        ticks(STAND_TICKS)
        assertEquals(sup.status!!.note, Mode.STAND, mode())
    }

    @Test fun standSendsTheStandPoseAt40DegPerSecond() {
        standUp()
        val m = bus.moves.first()
        assertEquals(12, m.size)
        assertTrue(m.all { it.speedSteps == 455 && it.acc == 20 })
        for (j in 0 until 12) assertEquals(map.servoSteps(j, pkg.config!!.standRad[j]), m[j].steps)
    }

    @Test fun startRunsThePolicyWithNoSpeedLimitsAndInsideTheLimit() {
        standUp()
        sup.post(UiCommand.Start)
        ticks(50)
        assertEquals(Mode.RUNNING, mode())
        val last = bus.moves.last()
        assertTrue(last.all { it.speedSteps == 0 && it.acc == 0 })
        for (j in 0 until 12) {
            val rad = map.jointRad(j, last[j].steps * 360.0 / 4096)
            assertTrue(abs(rad - pkg.config!!.standRad[j]) <= Math.toRadians(45.0) + 1e-3)
        }
    }

    @Test fun noWalkingIfTheGoldenTestFailed() {
        slot.golden = GoldenResult(false, 240, 1.0, 1.0)
        standUp()
        val sent = bus.moves.size
        sup.post(UiCommand.Start)
        ticks(10)
        assertEquals(Mode.STAND, mode())
        assertEquals(sent, bus.moves.size)
    }

    @Test fun goTo180SendsEveryServoToTheMiddle() {
        ticks(5)
        sup.post(UiCommand.Center)
        ticks(5)
        assertEquals(Mode.CENTER, mode())
        assertTrue(bus.moves.last().size == 12 && bus.moves.last().all { it.steps == 2048 })
    }

    @Test fun startWalkingFromIdleStandsFirstThenWalks() {
        ticks(5)
        sup.post(UiCommand.Start)
        ticks(STAND_TICKS)
        assertEquals(Mode.RUNNING, mode())
        assertTrue(bus.moves.first().all { it.speedSteps == 455 })
    }

    @Test fun tippingOverWhileWalkingTurnsTorqueOff() {
        standUp(); sup.post(UiCommand.Start); ticks(5)
        imu.gravity[2] = -0.4
        imu.gravity[0] = 0.9
        ticks(5)
        assertEquals(Mode.TORQUE_OFF, mode())
        assertEquals(1, bus.torqueOffs)
    }

    @Test fun aSilentServoStopsItAfter200Ms() {
        standUp(); sup.post(UiCommand.Start); ticks(5)
        bus.silent += 7
        ticks(5)
        assertEquals(Mode.RUNNING, mode())
        ticks(10)
        assertEquals(Mode.HOLD, mode())
        assertTrue(sup.status!!.stopReason, sup.status!!.stopReason.contains("Servo 7"))
        val sent = bus.moves.size
        ticks(10)
        assertEquals("stopped means nothing more is sent", sent, bus.moves.size)
    }

    @Test fun hotServoStaleImuLowBatteryAndADroppedBoardStopIt() {
        ticks(60)
        val cases = listOf<() -> Unit>({ bus.temp = 75 }, { imu.ageNs = 300_000_000 }, { bus.volts = 9.5 }, { bus.drops++ })
        for (c in cases) {
            bus.temp = 40; imu.ageNs = 1_000_000; bus.volts = 12.0; ticks(60)
            sup.post(UiCommand.Stand); ticks(STAND_TICKS); sup.post(UiCommand.Start); ticks(5)
            assertEquals(Mode.RUNNING, mode())
            c(); ticks(60)
            assertEquals(Mode.HOLD, mode())
        }
    }

    @Test fun oneImpossibleTemperatureDoesntStopIt() {
        standUp(); sup.post(UiCommand.Start); ticks(5)
        bus.temp = 150; ticks(1); bus.temp = 40; ticks(10)
        assertEquals("a 150 °C reading is a bad read", Mode.RUNNING, mode())
        bus.temp = 98; ticks(2); bus.temp = 40; ticks(10)
        assertEquals("one hot reading isn't heat", Mode.RUNNING, mode())
    }

    @Test fun setMiddleWrites128ToRegister40() {
        ticks(5)
        sup.post(UiCommand.SetMiddle(3)); ticks(1)
        assertEquals("FF FF 03 04 03 28 80 4D", bus.written.single())
    }

    @Test fun nudgeMovesOneServoFromWhereItIs() {
        ticks(5)
        sup.post(UiCommand.Nudge(5, 10.0)); ticks(1)
        sup.post(UiCommand.Nudge(5, 10.0)); ticks(1)
        val m = bus.moves.last().single()
        assertEquals(5, m.id)
        assertEquals(2048 + 2 * 114, m.steps)
    }

    @Test fun sitLowersThighsAndKneesBy25AndStartStandsUpFirst() {
        ticks(5)
        sup.post(UiCommand.Sit); ticks(5)
        assertEquals(Mode.SIT, mode())
        val cfg = pkg.config!!
        val m = bus.moves.last()
        for (j in 0 until 12) {
            val d = when { cfg.joints[j].endsWith("_upper") -> -25.0; cfg.joints[j].endsWith("_knee") -> 25.0; else -> 0.0 }
            val want = (cfg.standRad[j] + Math.toRadians(d)).coerceIn(cfg.minRad[j], cfg.maxRad[j])
            assertEquals(cfg.joints[j], map.servoSteps(j, want), m[j].steps)
            assertEquals(455, m[j].speedSteps)
        }
        sup.post(UiCommand.Start); ticks(STAND_TICKS)
        assertEquals(Mode.RUNNING, mode())
    }

    @Test fun switchingOnlyWhileStopped() {
        standUp(); sup.post(UiCommand.Start); ticks(5)
        sup.post(UiCommand.Select("other")); ticks(5)
        assertEquals("walk", sup.status!!.selected)
        assertTrue(!sup.status!!.canSwitch)
    }

    @Test fun pageSilenceMeansCommandZero() {
        standUp(); sup.post(UiCommand.Start); ticks(5)
        sup.keys.onKeys(this, "W", t); ticks(5)
        assertEquals(1.0, sup.status!!.command[0], 0.0)
        ticks(30)
        assertEquals(0.0, sup.status!!.command[0], 0.0)
        assertTrue(sup.status!!.silent)
        assertEquals(Mode.RUNNING, mode())
    }

    @Test fun standingAgainWhenStandingDoesNothing() {
        standUp()
        sup.post(UiCommand.Stand); ticks(10)
        assertEquals(Mode.STAND, mode())
    }

    @Test fun sitPresetEndsAtTheMeasuredSitPose() {
        standUp()
        sup.post(UiCommand.Preset("sit")); ticks(6)
        assertEquals(Mode.ANIMATING, mode())
        ticks(150)
        assertEquals(Mode.POSE, mode())
        val m = bus.moves.last()
        for ((name, deg) in com.example.rldog.control.Presets.SIT_POSE) assertEquals(name, deg, jointDeg(jointIndex(name), m[jointIndex(name)]), 0.2)
        assertTrue(m.all { it.speedSteps == 0 && it.acc == 0 })
    }

    @Test fun hindStandPushesKicksAndHoldsTheMeasuredPose() {
        standUp()
        sup.post(UiCommand.Preset("hind")); ticks(6)
        assertEquals(Mode.ANIMATING, mode())
        val fl = jointIndex("fl_knee")
        var kneeMin = 999.0
        var kneeAfterFold = 999.0
        var tick = 0
        while (mode() == Mode.ANIMATING && tick < 500) {
            ticks(1); tick++
            val k = jointDeg(fl, bus.moves.last()[fl])
            kneeMin = minOf(kneeMin, k)
            if (tick > 110) kneeAfterFold = minOf(kneeAfterFold, k)
        }
        assertEquals(Mode.POSE, mode())
        assertTrue("the front legs pushed (knee straightened to ~31°): $kneeMin", kneeMin < 35)
        assertTrue("then kicked (knee out to ~94°): $kneeAfterFold", kneeAfterFold in 85.0..100.0)
        val m = bus.moves.last()
        for ((name, deg) in com.example.rldog.control.Presets.HIND_POSE) assertEquals(name, deg, jointDeg(jointIndex(name), m[jointIndex(name)]), 0.2)
        // Tilted far back up there: that's not a fall, it keeps holding.
        imu.gravity[0] = -0.9; imu.gravity[2] = -0.3
        ticks(20)
        assertEquals(Mode.POSE, mode())
        // Getting up: front legs down first, then the stand move.
        imu.gravity[0] = 0.0; imu.gravity[2] = -1.0
        sup.post(UiCommand.Start); ticks(6)
        assertEquals(Mode.ANIMATING, mode())
        ticks(STAND_TICKS + 60)
        assertEquals(Mode.RUNNING, mode())
    }

    @Test fun hindStandOnlyFromStandingAndStopEndsAMove() {
        ticks(5)
        sup.post(UiCommand.Preset("hind")); ticks(6)
        assertTrue(sup.status!!.note, sup.status!!.note.contains("Go to stand first"))
        standUp()
        sup.post(UiCommand.Preset("hind")); ticks(10)
        assertEquals(Mode.ANIMATING, mode())
        sup.post(UiCommand.Stop("Escape")); ticks(6)
        assertEquals(Mode.HOLD, mode())
        val sent = bus.moves.size
        ticks(30)
        assertEquals("nothing sent after Stop", sent, bus.moves.size)
        assertTrue(sup.status!!.canSwitch)
    }

    // ---- the balance package ----

    private val balancePkg = run {
        val dir = File(Fixtures.policiesDir, "balance_v2")
        val cfg = Fixtures.balance.config!!
        val servos = """{"joints":[${cfg.joints.mapIndexed { i, j -> """{"joint":"$j","servo_id":${i + 1},"k":${if (i % 2 == 0) 1 else -1},"off":${i * 1.5}}""" }.joinToString(",")}]}"""
        PolicyPackage("balance_v2") { name -> if (name == "servos.json") servos.toByteArray() else File(dir, name).takeIf { it.isFile }?.readBytes() }
    }

    private fun balanceSup(): Pair<Supervisor, com.example.rldog.policy.BalanceController> {
        val c = balancePkg.newController { _, a -> a.fill(0f) } as com.example.rldog.policy.BalanceController
        val bslot = PolicySlot(balancePkg, c).also { it.golden = GoldenResult(true, 500, 0.0, 0.0) }
        settings.m[Supervisor.KEY_POLICY] = "balance_v2"
        return Supervisor(listOf(slot, bslot), bus, imu, settings) to c
    }

    @Test fun balancePackageReadsWithSyncReadAndUsesServosJsonSigns() {
        val (b, c) = balanceSup()
        assertTrue("sync read on for the balance package", bus.syncRead)
        repeat(60) { b.tick(t); t += 20_000_000 }
        b.post(UiCommand.SyncRead(false)); repeat(6) { b.tick(t); t += 20_000_000 }
        assertTrue(bus.syncRead)
        b.post(UiCommand.Start); repeat(STAND_TICKS) { b.tick(t); t += 20_000_000 }
        assertEquals(Mode.RUNNING, b.status!!.mode)
        assertEquals("memory emptied at Start", 1, b.status!!.balance!!.memoryResets)
        for (j in 0 until 12) assertEquals("joint $j: sign(k)", if (j % 2 == 0) 1.0 else -1.0, c.loadSign[j], 0.0)
        // robot_config.json's load_sign differs from the made-up servos.json: the page says which joints
        assertTrue(b.status!!.warnings.toString(), b.status!!.warnings.any { it.contains("load sign") })
        b.post(UiCommand.Select("walk")); repeat(6) { b.tick(t); t += 20_000_000 }
        b.post(UiCommand.Stop("x")); repeat(6) { b.tick(t); t += 20_000_000 }
        b.post(UiCommand.Select("walk")); repeat(6) { b.tick(t); t += 20_000_000 }
        assertTrue("back to the saved setting (off) for the walk", !bus.syncRead)
    }

    @Test fun aFailedReadIsAFlagNotAStop() {
        val (b, c) = balanceSup()
        bus.loadRaw.fill(1024 + 120) // -12 % on every servo
        repeat(60) { b.tick(t); t += 20_000_000 }
        b.post(UiCommand.Start); repeat(STAND_TICKS) { b.tick(t); t += 20_000_000 }
        assertEquals(Mode.RUNNING, b.status!!.mode)
        bus.silent += 3 // servo 3 (joint 2) misses 5 ticks: 0.1 s, under the 0.2 s stop
        repeat(5) { b.tick(t); t += 20_000_000 }
        assertEquals("flagged missing", 1.0, c.loadFlag[2], 0.0)
        assertEquals("held at its last good value", -0.12, c.loadHeld[2], 1e-12)
        bus.silent.clear()
        repeat(6) { b.tick(t); t += 20_000_000 }
        assertEquals(Mode.RUNNING, b.status!!.mode)
        assertEquals(0.0, c.loadFlag[2], 0.0)
        val v = b.status!!.servos.first { it.id == 3 }
        assertTrue("failed reads show: ${v.failedPct}", v.failedPct > 0 && v.failedPct < 10)
    }

    @Test fun loadSignCheckWantsThePushBack() {
        val k = com.example.rldog.control.LoadSignCheck(2)
        k.update(0, 6.0, -9.0); k.update(0, -6.0, 8.0) // joint 0: pushed +, reads −; pushed −, reads +
        k.update(1, 6.0, 9.0) // joint 1 reads the wrong way
        k.update(1, 2.0, -9.0) // too small a push: ignored
        assertTrue(k.passed(0))
        assertTrue(k.wrong(1))
        assertEquals(null, k.minus[1])
        k.update(1, -6.0, -9.0)
        assertTrue(!k.allBackwards || k.plus[0] == false)
        val all = com.example.rldog.control.LoadSignCheck(1)
        all.update(0, 6.0, 9.0); all.update(0, -6.0, -9.0)
        assertTrue(all.allBackwards)
    }

    // ---- the get-up package ----

    private fun getupSup(name: String = "walk_and_get_up"): Supervisor {
        val dir = File(Fixtures.policiesDir, name)
        val cfg = Fixtures.getup.config!!
        val servos = """{"joints":[${cfg.joints.mapIndexed { i, j -> """{"joint":"$j","servo_id":${i + 1},"k":${if (i % 2 == 0) 1 else -1},"off":${i * 1.5}}""" }.joinToString(",")}]}"""
        val gpkg = PolicyPackage(name) { f -> if (f == "servos.json") servos.toByteArray() else File(dir, f).takeIf { it.isFile }?.readBytes() }
        val gslot = PolicySlot(gpkg, gpkg.newController { _, a -> a.fill(0f) }).also { it.golden = GoldenResult(true, 1450, 0.0, 0.0) }
        settings.m[Supervisor.KEY_POLICY] = name
        return Supervisor(listOf(slot, gslot), bus, imu, settings)
    }

    private fun Supervisor.run(n: Int) = repeat(n) { tick(t); t += 20_000_000 }

    @Test fun getupKeepsDrivingWhenItFallsAndGivesUpAfter10s() = keepsDrivingWhenItFalls("walk_and_get_up")

    @Test fun carpetGetupKeepsDrivingWhenItFallsAndGivesUpAfter10s() = keepsDrivingWhenItFalls("carpet_walk_run_get_up")

    private fun keepsDrivingWhenItFalls(name: String) {
        val b = getupSup(name)
        b.run(60)
        b.post(UiCommand.Start); b.run(STAND_TICKS)
        assertEquals(Mode.RUNNING, b.status!!.mode)
        // on its side: no torque off, it gets up
        imu.gravity[0] = 0.0; imu.gravity[1] = 1.0; imu.gravity[2] = 0.0
        b.run(100)
        assertEquals(Mode.RUNNING, b.status!!.mode)
        assertTrue(b.status!!.doing, b.status!!.doing.startsWith("Fallen: getting up"))
        val cfg = Fixtures.getup.config!!
        val beyond = (0 until 12).any { j -> abs(map.jointRad(j, bus.moves.last()[j].steps * 360.0 / 4096) - cfg.standRad[j]) > Math.toRadians(46.0) }
        assertTrue("the get-up reaches past 45 deg from the stand pose", beyond)
        // still down after 10 s: torque off
        b.run(460)
        assertEquals(Mode.TORQUE_OFF, b.status!!.mode)
        assertTrue(b.status!!.stopReason, b.status!!.stopReason.contains("didn't get up"))
    }

    @Test fun getupBackUpWalksWithinTheUsualLimit() = backUpWalks("walk_and_get_up")

    @Test fun carpetGetupBackUpWalksWithinTheUsualLimit() = backUpWalks("carpet_walk_run_get_up")

    private fun backUpWalks(name: String) {
        val b = getupSup(name)
        b.run(60)
        b.post(UiCommand.Start); b.run(STAND_TICKS)
        imu.gravity[1] = 1.0; imu.gravity[2] = 0.0
        b.run(50)
        imu.gravity[1] = 0.0; imu.gravity[2] = -1.0
        b.run(60) // level 0.65 s and more: up
        assertEquals(Mode.RUNNING, b.status!!.mode)
        assertTrue(b.status!!.doing, b.status!!.doing.startsWith("Walking"))
        b.run(5)
        val cfg = Fixtures.getup.config!!
        for (j in 0 until 12) assertTrue(abs(map.jointRad(j, bus.moves.last()[j].steps * 360.0 / 4096) - cfg.standRad[j]) <= Math.toRadians(45.0) + 1e-3)
    }
}

