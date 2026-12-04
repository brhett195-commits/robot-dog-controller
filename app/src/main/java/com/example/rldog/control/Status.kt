package com.example.rldog.control

import com.example.rldog.imu.Mount
import com.example.rldog.imu.SensorsInfo

class PolicyStatus(
    val name: String,
    val title: String,
    val pageNotes: String,
    val notes: String,
    /** "pass", "fail", "running" or "error" */
    val golden: String,
    val goldenText: String,
    val problems: List<String>,
    val servoProblem: String,
    val selected: Boolean,
    val controller: String,
    /** Walk to run: its top speeds (the page shows the speed slider and Run); null for a walk package. */
    val run: com.example.rldog.policy.TopSpeeds? = null,
)

class ServoStatus(
    val id: Int,
    val joint: String,
    val label: String,
    val board: String,
    val answered: Boolean,
    val ageMs: Double,
    val servoDeg: Double,
    val jointDeg: Double,
    val targetDeg: Double,
    val standDeg: Double,
    val loadPct: Double,
    val tempC: Int,
    val volts: Double,
    val currentMa: Double,
    val error: Int,
    /** Load in the joint's sign (sign(k) x load %): what the balance policy sees, x10. */
    val loadJointPct: Double = Double.NaN,
    /** Failed reads over the last 5 s, %. */
    val failedPct: Double = Double.NaN,
    /** Return Delay Time read back from the servo, µs; -1 = not read. */
    val returnDelayUs: Int = -1,
)

/** The balance policy's extras for the page (null for other packages). */
class BalanceStatus(
    val memoryResets: Int,
    val joints: List<String>,
    val signPlus: List<Boolean?>,
    val signMinus: List<Boolean?>,
    val signPlusLoad: DoubleArray,
    val signMinusLoad: DoubleArray,
    val signAllPassed: Boolean,
    val loadSignMismatch: List<String>,
    val loadsHeld: DoubleArray?,
)

/** A snapshot for the page and the phone's screen. Built on the control thread, read anywhere. */
class Status(
    val mode: Mode,
    /** What it's doing, in plain words. */
    val doing: String,
    /** Why it stopped (the last stop), or empty. */
    val stopReason: String,
    /** A refused button or a passing remark, shown for a few seconds. */
    val note: String,
    val policies: List<PolicyStatus>,
    val selected: String,
    val canSwitch: Boolean,
    val standBlockers: List<String>,
    val startBlockers: List<String>,
    val warnings: List<String>,
    val loopHz: Double,
    val late: Long,
    val ticks: Long,
    val worstTickMs: Double,
    val busMs: Double,
    val busWorstMs: Double,
    val syncRead: Boolean,
    val keys: String,
    val command: DoubleArray,
    val raw: DoubleArray,
    /** Walk to run: the command the controller is heading for (after the top speeds); null for a walk port. */
    val asked: DoubleArray?,
    /** Walk to run: the ease-off share (1 = none). */
    val ease: Double,
    val silent: Boolean,
    val gravity: DoubleArray,
    val gyro: DoubleArray,
    val acc: DoubleArray,
    val imuAgeMs: Double,
    val tiltDeg: Double,
    val noseDownDeg: Double,
    val leftDownDeg: Double,
    val sensors: SensorsInfo,
    val check: ImuCheckState,
    val mount: Mount,
    val servos: List<ServoStatus>,
    val boards: Map<String, List<Int>>,
    val missing: List<Int>,
    val scanning: Boolean,
    val conflicts: Set<Int>,
    val batteryV: Double,
    val hottestC: Int,
    val servoSetup: String,
    val servoSetupSaved: Boolean,
    val balance: BalanceStatus? = null,
)
