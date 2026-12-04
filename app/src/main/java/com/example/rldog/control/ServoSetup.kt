package com.example.rldog.control

import com.example.rldog.servo.ServoMap
import org.json.JSONArray
import org.json.JSONObject

/**
 * The servo page's leg table (scripts/tools/servo_sliders.py): per leg (front left, front right, back left, back right)
 * the three servo ids and whether each is reversed, and per part (hip, upper, knee) the joint angle at servo 180°.
 * With the model's servo_map.json this gives servos.json exactly as policy_map() does:
 * k = flip * slope, off = flip * (offset - zero).
 */
class ServoSetup(val ids: Array<IntArray>, val flip: Array<IntArray>, val zero: DoubleArray) {
    fun toJson(): JSONObject = JSONObject()
        .put("ids", JSONArray(ids.map { JSONArray(it.toList()) }))
        .put("flip", JSONArray(flip.map { JSONArray(it.toList()) }))
        .put("zero", JSONArray(zero.toList()))

    /** servos.json for these joints, from servo_map.json's "fit". */
    fun servosJson(servoMapJson: String, joints: List<String>): String {
        val fit = JSONObject(servoMapJson).getJSONObject("fit")
        val list = JSONArray()
        for (j in joints) {
            val (leg, part) = j.split("_")
            val li = LEGS.indexOf(leg)
            val pi = PARTS.indexOf(part)
            require(li >= 0 && pi >= 0) { "joint $j isn't leg_part" }
            val mb = fit.getJSONArray(leg).getJSONArray(pi)
            val f = flip[li][pi]
            list.put(JSONObject().put("joint", j).put("servo_id", ids[li][pi]).put("k", f * mb.getDouble(0)).put("off", f * (mb.getDouble(1) - zero[pi])))
        }
        return JSONObject().put("joints", list).toString()
    }

    fun map(servoMapJson: String, joints: List<String>) = ServoMap.parse(servosJson(servoMapJson, joints), joints)

    companion object {
        /** policy_map()'s leg order: the page's legs are front left, front right, back left, back right. */
        val LEGS = listOf("fl", "fr", "rl", "rr")
        val PARTS = listOf("hip", "upper", "knee")

        /** The servo page's own defaults. */
        val DEFAULT = ServoSetup(
            arrayOf(intArrayOf(1, 2, 3), intArrayOf(4, 5, 6), intArrayOf(7, 8, 9), intArrayOf(10, 11, 12)),
            arrayOf(intArrayOf(-1, 1, -1), intArrayOf(1, -1, 1), intArrayOf(-1, 1, -1), intArrayOf(1, -1, 1)),
            doubleArrayOf(0.0, 0.0, 35.0),
        )

        fun parse(json: String): ServoSetup {
            val o = JSONObject(json)
            fun ints(a: JSONArray) = IntArray(a.length()) { a.getInt(it) }
            val ids = o.getJSONArray("ids").let { a -> Array(4) { ints(a.getJSONArray(it)) } }
            val flip = o.getJSONArray("flip").let { a -> Array(4) { ints(a.getJSONArray(it)).map { v -> if (v < 0) -1 else 1 }.toIntArray() } }
            val zero = o.getJSONArray("zero").let { a -> DoubleArray(3) { a.getDouble(it) } }
            require(ids.all { it.size == 3 } && flip.all { it.size == 3 }) { "three servos per leg" }
            return ServoSetup(ids, flip, zero)
        }
    }
}
