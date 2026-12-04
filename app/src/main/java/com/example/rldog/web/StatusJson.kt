package com.example.rldog.web

import com.example.rldog.control.Status
import com.example.rldog.imu.Mount
import com.example.rldog.imu.SensorInfo
import org.json.JSONArray
import org.json.JSONObject

object StatusJson {
    fun build(s: Status): String = JSONObject()
        .put("mode", s.mode.name)
        .put("doing", s.doing)
        .put("stopReason", s.stopReason)
        .put("note", s.note)
        .put("selected", s.selected)
        .put("canSwitch", s.canSwitch)
        .put("policies", JSONArray(s.policies.map {
            JSONObject().put("name", it.name).put("title", it.title).put("pageNotes", it.pageNotes).put("notes", it.notes).put("golden", it.golden).put("goldenText", it.goldenText)
                .put("servoProblem", it.servoProblem).put("selected", it.selected).put("controller", it.controller)
                .put("run", it.run?.let { r -> JSONObject().put("forward", r.forwardMS).put("backward", r.backwardMS) } ?: JSONObject.NULL)
        }))
        .put("standBlockers", JSONArray(s.standBlockers))
        .put("startBlockers", JSONArray(s.startBlockers))
        .put("warnings", JSONArray(s.warnings))
        .put("loop", JSONObject().put("hz", f(s.loopHz)).put("late", s.late).put("ticks", s.ticks).put("worstMs", f(s.worstTickMs))
            .put("busMs", f(s.busMs)).put("busWorstMs", f(s.busWorstMs)).put("syncRead", s.syncRead))
        .put("keys", s.keys)
        .put("command", nums(s.command))
        .put("raw", nums(s.raw))
        .put("asked", s.asked?.let { nums(it) } ?: JSONObject.NULL)
        .put("ease", f(s.ease))
        .put("silent", s.silent)
        .put("imu", JSONObject().put("gravity", nums(s.gravity)).put("gyro", nums(s.gyro)).put("acc", nums(s.acc))
            .put("ageMs", f(s.imuAgeMs)).put("tilt", f(s.tiltDeg)).put("noseDown", f(s.noseDownDeg)).put("leftDown", f(s.leftDownDeg))
            .put("gyroSensor", sensor(s.sensors.gyro)).put("gravitySensor", sensor(s.sensors.gravity)).put("accelSensor", sensor(s.sensors.accel)))
        .put("check", JSONObject().put("level", s.check.level).put("nose", s.check.noseDown).put("left", s.check.leftDown).put("turn", s.check.turnLeft)
            .put("noseOpposite", s.check.noseOpposite).put("leftOpposite", s.check.leftOpposite).put("turnOpposite", s.check.turnOpposite))
        .put("mount", JSONObject().put("front", s.mount.front).put("left", s.mount.left))
        .put("presets", JSONArray(Mount.PRESETS.map { JSONObject().put("label", it.label).put("front", it.mount.front).put("left", it.mount.left) }))
        .put("servos", JSONArray(s.servos.map {
            JSONObject().put("id", it.id).put("joint", it.joint).put("label", it.label).put("board", it.board).put("answered", it.answered)
                .put("ageMs", f(it.ageMs)).put("servoDeg", f(it.servoDeg)).put("jointDeg", f(it.jointDeg)).put("targetDeg", f(it.targetDeg))
                .put("standDeg", f(it.standDeg)).put("load", f(it.loadPct)).put("temp", it.tempC).put("volts", f(it.volts))
                .put("current", f(it.currentMa)).put("error", it.error)
                .put("loadJoint", f(it.loadJointPct)).put("failedPct", f(it.failedPct)).put("returnDelayUs", it.returnDelayUs)
        }))
        .put("balance", s.balance?.let { b ->
            JSONObject().put("memoryResets", b.memoryResets).put("allPassed", b.signAllPassed).put("mismatch", JSONArray(b.loadSignMismatch))
                .put("check", JSONArray(b.joints.indices.map { j ->
                    JSONObject().put("joint", b.joints[j]).put("plus", b.signPlus[j] ?: JSONObject.NULL).put("minus", b.signMinus[j] ?: JSONObject.NULL)
                        .put("plusLoad", f(b.signPlusLoad[j])).put("minusLoad", f(b.signMinusLoad[j]))
                }))
        } ?: JSONObject.NULL)
        .put("boards", JSONObject().also { o -> s.boards.forEach { (k, v) -> o.put(k, JSONArray(v)) } })
        .put("missing", JSONArray(s.missing))
        .put("scanning", s.scanning)
        .put("batteryV", f(s.batteryV))
        .put("hottestC", s.hottestC)
        .put("servoSetup", JSONObject(s.servoSetup))
        .put("servoSetupSaved", s.servoSetupSaved)
        .toString()

    private fun sensor(i: SensorInfo) = JSONObject().put("present", i.present).put("name", i.name).put("hz", f(i.hz))

    // JSON has no NaN: a value that isn't there is null.
    private fun f(v: Double): Any = if (v.isFinite()) v else JSONObject.NULL

    private fun nums(v: DoubleArray) = JSONArray().also { a -> v.forEach { a.put(f(it)) } }
}
