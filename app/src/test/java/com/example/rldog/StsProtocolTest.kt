package com.example.rldog

import com.example.rldog.servo.Board
import com.example.rldog.servo.ServoMap
import com.example.rldog.servo.Sts
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** Every expected byte below was printed by the real packet() / sync_move() / read_servo() in scripts/tools/servo_sliders.py. */
class StsProtocolTest {
    private fun hex(s: String) = s.split(" ").map { it.toInt(16).toByte() }.toByteArray()
    private fun hexOf(b: ByteArray) = b.joinToString(" ") { "%02X".format(it) }

    @Test fun ping() {
        assertEquals("FF FF 01 02 01 FB", hexOf(Sts.ping(1)))
        assertEquals("FF FF 0C 02 01 F0", hexOf(Sts.ping(12)))
    }

    @Test fun readState() = assertEquals("FF FF 07 04 02 38 0F AB", hexOf(Sts.readState(7)))

    @Test fun torque() {
        assertEquals("FF FF 0C 04 03 28 00 C4", hexOf(Sts.torque(12, false)))
        assertEquals("FF FF 03 04 03 28 01 CC", hexOf(Sts.torque(3, true)))
    }

    private val degs = doubleArrayOf(180.0, 127.5, 235.75, 180.04, 0.0, 359.99, -5.0, 400.0, 90.0, 270.0, 180.0439453125, 181.0546875)

    @Test fun syncMoveAsThePolicyLoopSendsIt() {
        val a = (0 until 6).map { Sts.Move(it + 1, Sts.degreesToSteps(degs[it]), 0, 0) }
        val b = (6 until 12).map { Sts.Move(it + 1, Sts.degreesToSteps(degs[it]), 0, 0) }
        assertEquals("FF FF FE 34 83 29 07 01 00 00 08 00 00 00 00 02 00 AB 05 00 00 00 00 03 00 7A 0A 00 00 00 00 04 00 00 08 00 00 00 00 05 00 00 00 00 00 00 00 06 00 FF 0F 00 00 00 00 B3", hexOf(Sts.syncMove(a)))
        assertEquals("FF FF FE 34 83 29 07 07 00 00 00 00 00 00 00 08 00 FF 0F 00 00 00 00 09 00 00 04 00 00 00 00 0A 00 00 0C 00 00 00 00 0B 00 00 08 00 00 00 00 0C 00 0C 08 00 00 00 00 A7", hexOf(Sts.syncMove(b)))
    }

    @Test fun halfAStepRoundsToEvenLikePython() = assertEquals(2048, Sts.degreesToSteps(180.0439453125))

    @Test fun theStandMoveAt40DegPerSecond() {
        assertEquals(455, Sts.speedSteps(40.0))
        val m = (0 until 6).map { Sts.Move(it + 1, Sts.degreesToSteps(degs[it]), Sts.speedSteps(40.0), 20) }
        assertEquals("FF FF FE 34 83 29 07 01 14 00 08 00 00 C7 01 02 14 AB 05 00 00 C7 01 03 14 7A 0A 00 00 C7 01 04 14 00 08 00 00 C7 01 05 14 00 00 00 00 C7 01 06 14 FF 0F 00 00 C7 01 8B", hexOf(Sts.syncMove(m)))
    }

    @Test fun decodeLikeReadServo() {
        // read_servo 7 -> {'pos': 184.6, 'speed': -26.4, 'load': -12.3, 'volt': 12.4, 'temp': 42, 'current': -104}
        val r = Sts.findReply(hex("FF FF 07 11 00 34 08 2C 81 7B 04 7C 2A 00 00 00 00 00 10 80 49"), 0, 21, 7, 15)!!
        val s = Sts.decodeState(r.data, 0, r.error)
        assertEquals(184.6, s.positionDeg, 0.05)
        assertEquals(-26.4, s.speedDegS, 0.05)
        assertEquals(-12.3, s.loadPct, 1e-9)
        assertEquals(12.4, s.volts, 1e-9)
        assertEquals(42, s.tempC)
        assertEquals(-104.0, s.currentMa, 0.5)
        // read_servo 3 -> {'pos': 359.9, 'speed': 1.4, 'load': 0.5, 'volt': 11.1, 'temp': 70, 'current': 13}
        val r3 = Sts.findReply(hex("FF FF 03 11 00 FF 0F 10 00 05 00 6F 46 00 00 00 00 00 02 00 11"), 0, 21, 3, 15)!!
        val s3 = Sts.decodeState(r3.data, 0, 0)
        assertEquals(359.9, s3.positionDeg, 0.05); assertEquals(1.4, s3.speedDegS, 0.05)
        assertEquals(0.5, s3.loadPct, 1e-9); assertEquals(11.1, s3.volts, 1e-9); assertEquals(70, s3.tempC); assertEquals(13.0, s3.currentMa, 0.5)
    }

    @Test fun aBadChecksumIsNoReply() {
        assertNull(Sts.findReply(hex("FF FF 07 11 00 34 08 2C 81 7B 04 7C 2A 00 00 00 00 00 10 80 4A"), 0, 21, 7, 15))
    }

    /** A fake bus: it answers what is written to it, optionally echoing the request first. */
    private class FakeWire(val echo: Boolean, val present: Set<Int>, val pingError: Int = 0) {
        lateinit var board: Board
        val data = ByteArray(15).also { it[0] = 0x00; it[1] = 0x08; it[6] = 120; it[7] = 30 }
        fun write(b: ByteArray) {
            if (echo) board.received(b)
            val id = b[2].toInt() and 0xFF
            val instr = b[4].toInt() and 0xFF
            when {
                instr == Sts.PING && id in present -> board.received(Sts.packet(id, pingError))
                instr == Sts.READ && id in present -> board.received(Sts.packet(id, 0, IntArray(15) { data[it].toInt() and 0xFF }))
                instr == Sts.SYNC_READ -> for (k in 7 until b.size - 1) {
                    val sid = b[k].toInt() and 0xFF
                    if (sid in present) board.received(Sts.packet(sid, 0, IntArray(15) { data[it].toInt() and 0xFF }))
                }
                instr == Sts.WRITE && id in present -> board.received(Sts.packet(id, 0))
            }
        }
    }

    private fun board(echo: Boolean, present: Set<Int>, pingError: Int = 0): Board {
        val w = FakeWire(echo, present, pingError)
        return Board("test", { w.write(it) }).also { w.board = it }
    }

    @Test fun pingThroughAnEchoingAdapterNeedsARealServo() {
        val b = board(echo = true, present = setOf(5))
        assertTrue(b.ping(5, 5_000_000))
        assertFalse("the echo alone is not an answer", b.ping(6, 5_000_000))
    }

    @Test fun aPingReplyThatLooksLikeItsEchoStillCounts() {
        assertTrue(board(echo = false, present = setOf(5), pingError = 1).ping(5, 5_000_000))
    }

    @Test fun readsAndSyncReadsWithAndWithoutEcho() {
        for (echo in listOf(false, true)) {
            val b = board(echo, setOf(1, 2, 3))
            val s = b.readState(2, 5_000_000)
            assertNotNull(s); assertEquals(2048, s!!.positionSteps); assertEquals(12.0, s.volts, 1e-9)
            assertNull(b.readState(4, 2_000_000))
            assertEquals(setOf(1, 2, 3), b.syncReadStates(intArrayOf(1, 2, 3, 4), 3_000_000).keys)
            assertTrue(b.writeTorque(3, false, 5_000_000))
        }
    }

    @Test fun servoMapFormula() {
        val json = """{"joints":[{"joint":"a","servo_id":1,"k":-1,"off":10.0},{"joint":"b","servo_id":2,"k":1,"off":-35.5}]}"""
        val m = ServoMap.parse(json, listOf("a", "b"))
        // servo_degrees = 180 + k * joint_degrees + off
        assertEquals(180 - 30.0 + 10.0, m.servoDegrees(0, Math.toRadians(30.0)), 1e-9)
        assertEquals(Sts.degreesToSteps(180 + 30.0 - 35.5), m.servoSteps(1, Math.toRadians(30.0)))
        // joint_degrees = (servo_degrees - 180 - off) / k, joint_speed = servo_speed / k
        assertEquals(Math.toRadians(30.0), m.jointRad(0, 160.0), 1e-12)
        assertEquals(Math.toRadians(-20.0), m.jointSpeedRadS(0, 20.0), 1e-12)
    }

    @Test fun servoMapChecksTheJoints() {
        val bad = """{"joints":[{"joint":"a","servo_id":1,"k":1,"off":0},{"joint":"b","servo_id":1,"k":1,"off":0}]}"""
        assertTrue(runCatching { ServoMap.parse(bad, listOf("a", "b")) }.exceptionOrNull()!!.message!!.contains("one servo to two joints"))
        assertTrue(runCatching { ServoMap.parse(bad, listOf("a", "c")) }.isFailure)
    }
}

class ServoSetupTest {
    /** policy_map() in servo_sliders.py with the page's default leg table, worked by hand for two joints. */
    @org.junit.Test fun matchesPolicyMap() {
        val pkg = Fixtures.walk
        val map = com.example.rldog.control.ServoSetup.DEFAULT.map(pkg.servoFit!!, pkg.config!!.joints)
        // fl_knee: fit fl[2] = (1, 20.6), flip -1, zero 35 -> k = -1, off = -1 * (20.6 - 35) = 14.4; servo 3
        val knee = map.joints[2]
        org.junit.Assert.assertEquals(3, knee.servoId)
        org.junit.Assert.assertEquals(-1.0, knee.k, 0.0)
        org.junit.Assert.assertEquals(14.4, knee.offDeg, 1e-9)
        // rr_hip (back right): fit rr[0] = (-1, 0), flip +1 -> k = -1, off = 0; servo 10
        val hip = map.joints[9]
        org.junit.Assert.assertEquals(10, hip.servoId)
        org.junit.Assert.assertEquals(-1.0, hip.k, 0.0)
        org.junit.Assert.assertEquals(0.0, hip.offDeg, 1e-9)
    }

    @org.junit.Test fun decodeKeepsTheRawLoadWord() {
        // registers 56..70: position, speed, load = 0x0419 (bit 10 set, 25 = 2.5 %), volts 124, temp 30, ...
        val d = byteArrayOf(0x00, 0x08, 0, 0, 0x19, 0x04, 124, 30, 0, 0, 0, 0, 0, 0, 0)
        val st = com.example.rldog.servo.Sts.decodeState(d, 0, 0)
        org.junit.Assert.assertEquals(0x419, st.loadRaw)
        org.junit.Assert.assertEquals(-2.5, st.loadPct, 1e-12)
        org.junit.Assert.assertEquals(-25, com.example.rldog.policy.BalanceController.signedLoad(st.loadRaw))
    }
}

