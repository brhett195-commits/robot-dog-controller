package com.example.rldog.control

import com.example.rldog.imu.ImuSample
import kotlin.math.abs

data class ImuCheckState(
    val level: Boolean = false,
    val noseDown: Boolean = false,
    val leftDown: Boolean = false,
    val turnLeft: Boolean = false,
    /** The opposite sign was held where a pose's sign was expected: if that was the pose, the mount is wrong. */
    val noseOpposite: Boolean = false,
    val leftOpposite: Boolean = false,
    val turnOpposite: Boolean = false,
) {
    /** Turning left (gyro z) isn't part of it: the phone can't be relied on to show it held by hand. */
    val passed get() = level && noseDown && leftDown

    fun toCode() = listOf(level, noseDown, leftDown, turnLeft).joinToString("") { if (it) "1" else "0" }

    companion object {
        fun fromCode(code: String?) = if (code == null || code.length != 4) ImuCheckState() else
            ImuCheckState(code[0] == '1', code[1] == '1', code[2] == '1', code[3] == '1')
    }
}

/**
 * The check before the first walk, the dog held by hand: level → gravity (0, 0, -1) and acc (0, 0, +1); nose down
 * about 20° → gravity x about +0.34; left side down about 20° → gravity y about +0.34; turning left → gyro z positive.
 * A pose passes once it has been held for a moment, and then stays passed.
 */
class ImuCheck(var state: ImuCheckState = ImuCheckState()) {
    private var levelTicks = 0
    private var noseTicks = 0
    private var leftTicks = 0
    private var turnTicks = 0
    private var noseWrongTicks = 0
    private var leftWrongTicks = 0
    private var turnWrongTicks = 0

    fun reset() {
        state = ImuCheckState()
        levelTicks = 0
        noseTicks = 0
        leftTicks = 0
        turnTicks = 0
        noseWrongTicks = 0
        leftWrongTicks = 0
        turnWrongTicks = 0
    }

    /** True when a pose newly passed. */
    fun update(s: ImuSample): Boolean {
        val g = s.gravity
        val a = s.accG
        val w = s.gyro
        val level = abs(g[0]) < LEVEL_G && abs(g[1]) < LEVEL_G && g[2] < -0.97 &&
            abs(a[0]) < LEVEL_ACC && abs(a[1]) < LEVEL_ACC && abs(a[2] - 1.0) < LEVEL_ACC
        levelTicks = if (level) levelTicks + 1 else 0
        noseTicks = if (g[0] in TILT_LOW..TILT_HIGH && abs(g[1]) < OTHER_AXIS) noseTicks + 1 else 0
        leftTicks = if (g[1] in TILT_LOW..TILT_HIGH && abs(g[0]) < OTHER_AXIS) leftTicks + 1 else 0
        turnTicks = if (w[2] > TURN_RAD_S && abs(w[0]) < w[2] / 2 && abs(w[1]) < w[2] / 2) turnTicks + 1 else 0
        noseWrongTicks = if (-g[0] in TILT_LOW..TILT_HIGH && abs(g[1]) < OTHER_AXIS) noseWrongTicks + 1 else 0
        leftWrongTicks = if (-g[1] in TILT_LOW..TILT_HIGH && abs(g[0]) < OTHER_AXIS) leftWrongTicks + 1 else 0
        turnWrongTicks = if (-w[2] > TURN_RAD_S && abs(w[0]) < -w[2] / 2 && abs(w[1]) < -w[2] / 2) turnWrongTicks + 1 else 0
        val next = ImuCheckState(
            level = state.level || levelTicks >= HOLD_TICKS,
            noseDown = state.noseDown || noseTicks >= HOLD_TICKS,
            leftDown = state.leftDown || leftTicks >= HOLD_TICKS,
            turnLeft = state.turnLeft || turnTicks >= TURN_TICKS,
            noseOpposite = !state.noseDown && (state.noseOpposite || noseWrongTicks >= HOLD_TICKS) && noseTicks < HOLD_TICKS,
            leftOpposite = !state.leftDown && (state.leftOpposite || leftWrongTicks >= HOLD_TICKS) && leftTicks < HOLD_TICKS,
            turnOpposite = !state.turnLeft && (state.turnOpposite || turnWrongTicks >= TURN_TICKS) && turnTicks < TURN_TICKS,
        )
        val passedNow = next.toCode() != state.toCode()
        state = next
        return passedNow
    }

    companion object {
        const val HOLD_TICKS = 25 // 0.5 s at 50 a second
        const val TURN_TICKS = 5
        const val LEVEL_G = 0.08 // about 4.5°
        const val LEVEL_ACC = 0.1
        /** about 13° to 30° of tilt: "about 20°" held by hand */
        const val TILT_LOW = 0.22
        const val TILT_HIGH = 0.5
        const val OTHER_AXIS = 0.12
        const val TURN_RAD_S = 0.5
    }
}
