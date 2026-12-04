package com.example.rldog.policy

import org.json.JSONObject
import kotlin.math.abs
import kotlin.math.max

class GoldenResult(
    val ok: Boolean,
    val steps: Int,
    val observationMaxDiff: Double,
    val targetMaxDiffRad: Double,
    /** Why it couldn't even compare, e.g. the observation is the wrong length. Empty when it ran. */
    val error: String = "",
    /** Walk to run recordings also carry the ease share and the reference's command after each tick: not part of pass /
     *  fail, but when the targets drift they say whether the ease-off or the ramp is the culprit. NaN when absent. */
    val easeMaxDiff: Double = Double.NaN,
    val referenceCommandMaxDiff: Double = Double.NaN,
    /** Balance packages: the network alone (recorded observations in, memory fed back), and the closed loop's actions. */
    val networkMaxDiff: Double = Double.NaN,
    val actionMaxDiff: Double = Double.NaN,
    /** The targets' limit this replay used (the walks 1e-3 rad, the balance policy 1e-4). */
    val targetLimit: Double = TARGET_LIMIT_RAD,
) {
    val summary
        get() = when {
            error.isNotEmpty() -> "couldn't run: $error"
            else -> "%s: %d steps, observations within %.1e (limit %.0e), targets within %.1e rad (limit %.0e)".format(
                if (ok) "passed" else "FAILED", steps, observationMaxDiff, OBS_LIMIT, targetMaxDiffRad,
                targetLimit,
            ) + (if (networkMaxDiff.isNaN()) "" else "; network within %.1e (limit %.0e), actions within %.1e".format(networkMaxDiff, NETWORK_LIMIT, actionMaxDiff)) +
                (if (easeMaxDiff.isNaN()) "" else "; ease within %.1e, reference command within %.1e".format(easeMaxDiff, referenceCommandMaxDiff))
        }

    companion object {
        const val OBS_LIMIT = 1e-4
        const val TARGET_LIMIT_RAD = 1e-3
        /** balance_controller.py check(): the network alone 1e-5; observations, actions and targets 1e-4. */
        const val NETWORK_LIMIT = 1e-5
        const val BALANCE_LIMIT = 1e-4

        fun failed(why: String) = GoldenResult(false, 0, Double.NaN, Double.NaN, why)
    }
}

/**
 * duck_controller.py check(): replay duck_golden.json (ticks recorded in the simulator) through a fresh controller.
 * The same inputs must give the same observations (1e-4) and servo targets (1e-3 rad).
 */
object GoldenReplay {
    fun run(goldenJson: String, controller: WalkController): GoldenResult {
        val steps = JSONObject(goldenJson).getJSONArray("steps")
        controller.reset()
        val input = TickInput(controller.jointCount)
        val command = DoubleArray(3)
        var obsErr = 0.0
        var tgtErr = 0.0
        var easeErr = Double.NaN
        var rawErr = Double.NaN
        for (n in 0 until steps.length()) {
            val s = steps.getJSONObject(n)
            s.getJSONArray("gravity").toDoubles().copyInto(input.gravity)
            s.getJSONArray("gyro").toDoubles().copyInto(input.gyro)
            s.getJSONArray("acc_g").toDoubles().copyInto(input.accG)
            s.getJSONArray("joint_angles").toDoubles().copyInto(input.jointAngles)
            s.getJSONArray("joint_speeds").toDoubles().copyInto(input.jointSpeeds)
            s.optJSONArray("joint_loads")?.toDoubles()?.copyInto(input.jointLoads)
            s.getJSONArray("command_after").toDoubles().copyInto(command)
            val expectedObs = s.getJSONArray("observation").toDoubles()
            if (expectedObs.size != controller.obsSize) {
                return GoldenResult.failed(
                    "the recording's observation has ${expectedObs.size} numbers, this package's controller builds ${controller.obsSize}",
                )
            }
            val targets = controller.step(input, command)
            obsErr = max(obsErr, worst(controller.lastObs, expectedObs))
            tgtErr = max(tgtErr, worst(targets, s.getJSONArray("targets").toDoubles()))
            if (s.has("ease") && !s.isNull("ease")) easeErr = max(if (easeErr.isNaN()) 0.0 else easeErr, abs(controller.ease - s.getDouble("ease")))
            s.optJSONArray("reference_command")?.let { rawErr = max(if (rawErr.isNaN()) 0.0 else rawErr, worst(controller.raw, it.toDoubles())) }
        }
        // NaN never compares below a limit, so a broken port can't pass.
        val ok = steps.length() > 0 && obsErr < GoldenResult.OBS_LIMIT && tgtErr < GoldenResult.TARGET_LIMIT_RAD
        return GoldenResult(ok, steps.length(), obsErr, tgtErr, easeMaxDiff = easeErr, referenceCommandMaxDiff = rawErr)
    }

    /**
     * balance_controller.py check(): the closed loop through the port with the golden's own load_sign (raw load words,
     * flags, reset_memory where marked): observations, actions and targets within the golden's tolerance (1e-4); then the
     * network alone, the recorded observations straight in (its memory fed back, reset where marked): actions within 1e-5.
     */
    fun runBalance(goldenJson: String, controller: BalanceController, network: Policy): GoldenResult {
        val g = JSONObject(goldenJson)
        val steps = g.getJSONArray("steps")
        val tol = g.optJSONObject("tolerance")
        val obsLimit = tol?.optDouble("observation", GoldenResult.BALANCE_LIMIT) ?: GoldenResult.BALANCE_LIMIT
        val actLimit = tol?.optDouble("action", GoldenResult.BALANCE_LIMIT) ?: GoldenResult.BALANCE_LIMIT
        val tgtLimit = tol?.optDouble("target_rad", GoldenResult.BALANCE_LIMIT) ?: GoldenResult.BALANCE_LIMIT
        val netLimit = tol?.optDouble("network", GoldenResult.NETWORK_LIMIT) ?: GoldenResult.NETWORK_LIMIT
        controller.loadSign = g.getJSONArray("load_sign").toDoubles()
        controller.reset()
        val J = controller.jointCount
        val input = TickInput(J)
        val command = DoubleArray(3)
        var obsErr = 0.0
        var actErr = 0.0
        var tgtErr = 0.0
        for (n in 0 until steps.length()) {
            val s = steps.getJSONObject(n)
            if (s.optBoolean("reset_memory", false)) controller.resetMemory()
            s.getJSONArray("gravity").toDoubles().copyInto(input.gravity)
            s.getJSONArray("gyro").toDoubles().copyInto(input.gyro)
            s.getJSONArray("acc_g").toDoubles().copyInto(input.accG)
            s.getJSONArray("joint_angles").toDoubles().copyInto(input.jointAngles)
            s.getJSONArray("joint_speeds").toDoubles().copyInto(input.jointSpeeds)
            s.getJSONArray("command_after").toDoubles().copyInto(command)
            val raw = s.getJSONArray("load_raw")
            val ok = s.getJSONArray("load_ok")
            for (j in 0 until J) {
                input.loadRaw[j] = raw.getInt(j)
                input.loadOk[j] = ok.getBoolean(j)
            }
            val expectedObs = s.getJSONArray("observation").toDoubles()
            if (expectedObs.size != controller.obsSize) {
                return GoldenResult.failed("the recording's observation has ${expectedObs.size} numbers, this package's controller builds ${controller.obsSize}")
            }
            val targets = controller.step(input, command)
            obsErr = max(obsErr, worst(controller.lastObs, expectedObs))
            actErr = max(actErr, worst(controller.lastAction!!, s.getJSONArray("action").toDoubles()))
            tgtErr = max(tgtErr, worst(targets, s.getJSONArray("targets").toDoubles()))
        }
        // the network alone
        network.reset()
        val obsF = FloatArray(controller.obsSize)
        val a = FloatArray(J)
        var netErr = 0.0
        for (n in 0 until steps.length()) {
            val s = steps.getJSONObject(n)
            if (s.optBoolean("reset_memory", false)) network.reset()
            val o = s.getJSONArray("observation")
            for (i in obsF.indices) obsF[i] = o.getDouble(i).toFloat()
            network.run(obsF, a)
            val want = s.getJSONArray("action")
            for (j in 0 until J) netErr = max(netErr, abs(a[j].toDouble() - want.getDouble(j)))
        }
        // NaN never compares below a limit, so a broken port can't pass.
        val ok = steps.length() > 0 && netErr < netLimit && obsErr < obsLimit && actErr < actLimit && tgtErr < tgtLimit
        return GoldenResult(ok, steps.length(), obsErr, tgtErr, networkMaxDiff = netErr, actionMaxDiff = actErr, targetLimit = tgtLimit)
    }

    /**
     * getup_controller.py check(): each scenario from a fresh start (lying down or standing), the simulator's get-up state fed
     * where it decided down / up (it also saw body height and contact; the robot goes by tilt), everything else through the port:
     * observations, actions 1e-4, targets 1e-3 rad; then the network alone on the recorded observations (1e-5).
     */
    fun runGetup(goldenJson: String, controller: GetupController, network: Policy): GoldenResult {
        val g = JSONObject(goldenJson)
        val tol = g.optJSONObject("tolerance")
        val obsLimit = tol?.optDouble("observation", GoldenResult.BALANCE_LIMIT) ?: GoldenResult.BALANCE_LIMIT
        val actLimit = tol?.optDouble("action", GoldenResult.BALANCE_LIMIT) ?: GoldenResult.BALANCE_LIMIT
        val tgtLimit = tol?.optDouble("target_rad", GoldenResult.TARGET_LIMIT_RAD) ?: GoldenResult.TARGET_LIMIT_RAD
        val netLimit = tol?.optDouble("network", GoldenResult.NETWORK_LIMIT) ?: GoldenResult.NETWORK_LIMIT
        val scenarios = g.getJSONArray("scenarios")
        val J = controller.jointCount
        val input = TickInput(J)
        val command = DoubleArray(3)
        var obsErr = 0.0
        var actErr = 0.0
        var tgtErr = 0.0
        var count = 0
        for (k in 0 until scenarios.length()) {
            val steps = scenarios.getJSONObject(k).getJSONArray("steps")
            val st0 = steps.getJSONObject(0).getJSONObject("getup")
            controller.resetTo(if (st0.getBoolean("down")) st0.getJSONArray("q_fall").toDoubles() else null)
            for (n in 0 until steps.length()) {
                val s = steps.getJSONObject(n)
                s.getJSONArray("gravity").toDoubles().copyInto(input.gravity)
                s.getJSONArray("gyro").toDoubles().copyInto(input.gyro)
                s.getJSONArray("acc_g").toDoubles().copyInto(input.accG)
                s.getJSONArray("joint_angles").toDoubles().copyInto(input.jointAngles)
                s.getJSONArray("joint_speeds").toDoubles().copyInto(input.jointSpeeds)
                s.getJSONArray("command_after").toDoubles().copyInto(command)
                val gu = s.getJSONObject("getup")
                val ov = GetupController.Override(gu.getBoolean("down"), gu.getDouble("cyc_dir"), gu.getJSONArray("q_fall").toDoubles())
                val expectedObs = s.getJSONArray("observation").toDoubles()
                if (expectedObs.size != controller.obsSize) {
                    return GoldenResult.failed("the recording's observation has ${expectedObs.size} numbers, this package's controller builds ${controller.obsSize}")
                }
                val targets = controller.stepReplay(input, command, ov, s.getBoolean("down_after"), n > 0)
                obsErr = max(obsErr, worst(controller.lastObs, expectedObs))
                actErr = max(actErr, worst(controller.lastAction, s.getJSONArray("action").toDoubles()))
                tgtErr = max(tgtErr, worst(targets, s.getJSONArray("targets").toDoubles()))
                count++
            }
        }
        network.reset()
        val obsF = FloatArray(controller.obsSize)
        val a = FloatArray(controller.policyOutputs)
        var netErr = 0.0
        for (k in 0 until scenarios.length()) {
            val steps = scenarios.getJSONObject(k).getJSONArray("steps")
            for (n in 0 until steps.length()) {
                val s = steps.getJSONObject(n)
                val o = s.getJSONArray("observation")
                for (i in obsF.indices) obsF[i] = o.getDouble(i).toFloat()
                network.run(obsF, a)
                val want = s.getJSONArray("action")
                for (j in a.indices) netErr = max(netErr, abs(a[j].toDouble() - want.getDouble(j)))
            }
        }
        val ok = count > 0 && netErr < netLimit && obsErr < obsLimit && actErr < actLimit && tgtErr < tgtLimit
        return GoldenResult(ok, count, obsErr, tgtErr, networkMaxDiff = netErr, actionMaxDiff = actErr, targetLimit = tgtLimit)
    }

    private fun worst(actual: DoubleArray, expected: DoubleArray): Double {
        require(actual.size == expected.size) { "${actual.size} values, the recording has ${expected.size}" }
        var w = 0.0
        for (i in actual.indices) {
            val d = abs(actual[i] - expected[i])
            w = if (d.isNaN()) Double.NaN else max(w, d)
            if (w.isNaN()) return w
        }
        return w
    }
}
