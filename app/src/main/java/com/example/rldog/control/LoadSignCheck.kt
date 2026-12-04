package com.example.rldog.control

import kotlin.math.abs

/**
 * The bench check of the servo-load sign (the ST3215 datasheet says "bit 10 = direction", not which way): torque on, the
 * dog held in the air at the stand pose, each joint pushed by hand. Pushed toward + (its angle grows on the page), the load
 * in the joint's sign (sign(k) x load %) must go negative: the servo pushes back. Pushed toward −, positive.
 */
class LoadSignCheck(val joints: Int) {
    /** null = not pushed that way yet; true = the load read the right way; false = the wrong way. */
    val plus = arrayOfNulls<Boolean>(joints)
    val minus = arrayOfNulls<Boolean>(joints)
    /** The load (joint sign, %) at the furthest push each way. */
    val plusLoad = DoubleArray(joints) { Double.NaN }
    val minusLoad = DoubleArray(joints) { Double.NaN }
    private val plusDisp = DoubleArray(joints)
    private val minusDisp = DoubleArray(joints)

    fun reset() {
        plus.fill(null); minus.fill(null)
        plusLoad.fill(Double.NaN); minusLoad.fill(Double.NaN)
        plusDisp.fill(0.0); minusDisp.fill(0.0)
    }

    /** One reading: joint [j] is [dispDeg] off its target (joint sign), its load reads [loadPct] (joint sign). */
    fun update(j: Int, dispDeg: Double, loadPct: Double) {
        if (abs(dispDeg) < PUSH_DEG || abs(loadPct) < LOAD_PCT || loadPct.isNaN()) return
        if (dispDeg > 0 && dispDeg >= plusDisp[j]) {
            plusDisp[j] = dispDeg; plusLoad[j] = loadPct; plus[j] = loadPct < 0
        } else if (dispDeg < 0 && -dispDeg >= minusDisp[j]) {
            minusDisp[j] = -dispDeg; minusLoad[j] = loadPct; minus[j] = loadPct > 0
        }
    }

    fun passed(j: Int) = plus[j] == true && minus[j] == true
    fun wrong(j: Int) = plus[j] == false || minus[j] == false
    val allPassed get() = (0 until joints).all { passed(it) }
    /** Every joint pushed both ways and every one read backwards: the direction bit means the opposite of what was assumed. */
    val allBackwards get() = (0 until joints).all { plus[it] == false && minus[it] == false }

    companion object {
        const val PUSH_DEG = 4.0
        const val LOAD_PCT = 3.0
    }
}
