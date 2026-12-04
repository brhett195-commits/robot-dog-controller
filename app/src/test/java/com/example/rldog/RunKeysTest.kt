package com.example.rldog

import com.example.rldog.control.KeyState
import com.example.rldog.policy.TopSpeeds
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** The page's keys -> the command: walk packages unchanged (±1), walk to run with the slider and Run. */
class RunKeysTest {
    private val top = TopSpeeds(0.35, 0.26, 0.17, 1.0472)
    private fun cmd(keys: String, run: TopSpeeds?, speed: Double = Double.NaN) = DoubleArray(3).also { KeyState.command(keys, it, run, speed) }

    @Test
    fun aWalkPackageKeepsPlusMinusOneAndIgnoresRunAndSpeed() {
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 0.0), cmd("W", null, 0.1), 0.0)
        assertArrayEquals(doubleArrayOf(-1.0, 1.0, -1.0), cmd("ADES".filter { it != 'D' }, null), 0.0)
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 0.0), cmd("RW", null, 0.1), 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), cmd("R", null), 0.0)
    }

    @Test
    fun walkToRunUsesTheSliderForWAndTheTopSpeedForRun() {
        assertEquals(0.15, cmd("W", top)[0], 0.0) // no slider sent: the walk's 0.15
        assertEquals(0.10, cmd("W", top, 0.10)[0], 0.0)
        assertEquals(0.35, cmd("RW", top, 0.10)[0], 0.0)
        assertEquals(0.35, cmd("R", top, 0.10)[0], 0.0)
        assertEquals(-0.10, cmd("S", top, 0.10)[0], 0.0)
        assertEquals(-0.26, cmd("S", top, 0.35)[0], 0.0) // backwards at most its top speed
        assertEquals(0.35, cmd("W", top, 9.0)[0], 0.0) // slider held to 0.05 .. top
        assertEquals(0.05, cmd("W", top, 0.0)[0], 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 1.0, -1.0), cmd("AE", top, 0.1), 0.0) // A D Q E stay at the top speeds
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), cmd("", top, 0.3), 0.0) // let go: 0 at once, the controller brakes
    }

    @Test
    fun runAndSpeedFallUnderTheDeadMan() {
        val k = KeyState()
        k.onKeys(this, "W", 0L, run = true, speed = 0.2)
        assertEquals("RW", k.activeKeys(1L))
        assertEquals(0.2, k.activeSpeed(1L), 0.0)
        val late = KeyState.DEAD_MAN_NS + 1
        assertEquals("", k.activeKeys(late))
        assertTrue(k.activeSpeed(late).isNaN())
        k.onKeys(this, "W", late, run = false, speed = 0.2)
        k.clear(late + 1) // a stop
        assertEquals("", k.activeKeys(late + 2))
    }
}
