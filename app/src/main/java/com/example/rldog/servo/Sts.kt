package com.example.rldog.servo

/** One servo's registers 56..70, decoded as servo_sliders.py read_servo() does (but not rounded). */
class ServoState(
    val positionSteps: Int,
    /** steps/s, signed */
    val speedSteps: Int,
    /** % of max torque, signed, 0.1 % resolution */
    val loadPct: Double,
    val volts: Double,
    val tempC: Int,
    val currentMa: Double,
    /** The status packet's error byte: bit 0 voltage, 1 angle sensor, 2 overheat, 3 overcurrent, 5 overload. */
    val error: Int,
    /** Present Load (address 60-61) as sent: bits 0-9 magnitude (0.1 % of full duty), bit 10 direction. */
    val loadRaw: Int = 0,
) {
    val positionDeg get() = positionSteps * 360.0 / Sts.STEPS
    val speedDegS get() = speedSteps * 360.0 / Sts.STEPS
}

/**
 * Feetech STS bus protocol (Waveshare ST3215-HS), as scripts/tools/servo_sliders.py speaks it.
 * Packet: FF FF id len instr params… checksum, len = params + 2, checksum = ~(id + len + instr + params) & FF.
 * A reply: FF FF id len error data… checksum.
 */
object Sts {
    const val STEPS = 4096
    const val BROADCAST = 0xFE
    const val PING = 0x01
    const val READ = 0x02
    const val WRITE = 0x03
    const val SYNC_READ = 0x82
    const val SYNC_WRITE = 0x83

    const val REG_TORQUE = 40
    /** acceleration (1), goal position (2), goal time (2), goal speed (2) */
    const val REG_MOVE = 41
    const val MOVE_LEN = 7
    const val REG_STATE = 56
    const val STATE_LEN = 15

    fun packet(id: Int, instr: Int, params: IntArray = IntArray(0)): ByteArray {
        val len = params.size + 2
        val out = ByteArray(params.size + 6)
        out[0] = 0xFF.toByte()
        out[1] = 0xFF.toByte()
        out[2] = id.toByte()
        out[3] = len.toByte()
        out[4] = instr.toByte()
        var sum = id + len + instr
        for (i in params.indices) {
            out[5 + i] = params[i].toByte()
            sum += params[i] and 0xFF
        }
        out[out.size - 1] = (sum.inv() and 0xFF).toByte()
        return out
    }

    fun ping(id: Int) = packet(id, PING)

    fun readState(id: Int) = packet(id, READ, intArrayOf(REG_STATE, STATE_LEN))

    /** Read [len] bytes from [address] of one servo (instr 2). */
    fun read(id: Int, address: Int, len: Int) = packet(id, READ, intArrayOf(address, len))

    /** Return Delay Time: how long a servo waits before it answers, in 2 µs units. */
    const val REG_RETURN_DELAY = 7

    /** Write 128 to register 40: the servo saves where it is now as its middle (2048 steps = 180°), like servo_sliders.py /center. */
    fun setMiddle(id: Int) = packet(id, WRITE, intArrayOf(REG_TORQUE, 128))

    fun torque(id: Int, on: Boolean) = packet(id, WRITE, intArrayOf(REG_TORQUE, if (on) 1 else 0))

    /** Sync read (instr 82) of registers 56..70 from several servos; each answers with its own status packet, in order. */
    fun syncReadState(ids: IntArray) = packet(BROADCAST, SYNC_READ, intArrayOf(REG_STATE, STATE_LEN, *ids))

    /** Torque on or off for several servos in one packet, no replies (sync write to register 40). */
    fun syncTorque(ids: IntArray, on: Boolean): ByteArray {
        val params = IntArray(2 + 2 * ids.size)
        params[0] = REG_TORQUE
        params[1] = 1
        for (i in ids.indices) {
            params[2 + 2 * i] = ids[i]
            params[3 + 2 * i] = if (on) 1 else 0
        }
        return packet(BROADCAST, SYNC_WRITE, params)
    }

    class Move(val id: Int, val steps: Int, val speedSteps: Int, val acc: Int)

    /**
     * Move several servos at once: sync write, id FE, instr 83, params [41, 7] then per servo
     * [id, acc, pos_lo, pos_hi, 0, 0, speed_lo, speed_hi]. No reply.
     */
    fun syncMove(moves: List<Move>): ByteArray {
        val params = IntArray(2 + 8 * moves.size)
        params[0] = REG_MOVE
        params[1] = MOVE_LEN
        moves.forEachIndexed { i, m ->
            val o = 2 + 8 * i
            val pos = clampInt(m.steps, 0, STEPS - 1)
            params[o] = m.id
            params[o + 1] = m.acc
            params[o + 2] = pos and 0xFF
            params[o + 3] = pos shr 8
            params[o + 4] = 0
            params[o + 5] = 0
            params[o + 6] = m.speedSteps and 0xFF
            params[o + 7] = (m.speedSteps shr 8) and 0xFF
        }
        return packet(BROADCAST, SYNC_WRITE, params)
    }

    /** round(deg * 4096 / 360), half to even like Python's round(), held inside 0..4095. */
    fun degreesToSteps(deg: Double): Int {
        val raw = deg * STEPS / 360
        if (raw.isNaN()) return STEPS / 2
        return clampInt(Math.rint(raw).coerceIn(-1.0, STEPS.toDouble()).toInt(), 0, STEPS - 1)
    }

    /** A speed limit for a move: degrees/s → steps/s, 1..4000 like servo_sliders.py sync_move(). */
    fun speedSteps(degPerS: Double) = clampInt(Math.rint(degPerS * STEPS / 360).toInt(), 1, 4000)

    fun signed(v: Int, bit: Int) = if (v and (1 shl bit) != 0) -(v and ((1 shl bit) - 1)) else v

    fun decodeState(d: ByteArray, at: Int, error: Int): ServoState {
        fun b(i: Int) = d[at + i].toInt() and 0xFF
        fun w(i: Int) = b(i) or (b(i + 1) shl 8)
        return ServoState(
            positionSteps = w(0),
            speedSteps = signed(w(2), 15),
            loadPct = signed(w(4), 10) / 10.0,
            volts = b(6) / 10.0,
            tempC = b(7),
            currentMa = signed(w(13), 15) * 6.5,
            error = error,
            loadRaw = w(4),
        )
    }

    class Reply(val id: Int, val error: Int, val data: ByteArray, val end: Int)

    /**
     * Find servo [id]'s status packet with [n] data bytes in buf[from, to): FF FF id n+2 error data checksum.
     * Anything before it (an echo of what was sent, line noise) is skipped, and a packet with a bad checksum
     * is passed over. Null if no whole, valid one is there yet.
     */
    fun findReply(buf: ByteArray, from: Int, to: Int, id: Int, n: Int): Reply? {
        var i = from
        val total = n + 6
        while (i + total <= to) {
            if (buf[i] == FF && buf[i + 1] == FF && (buf[i + 2].toInt() and 0xFF) == id && (buf[i + 3].toInt() and 0xFF) == n + 2) {
                var sum = 0
                for (k in i + 2 until i + total - 1) sum += buf[k].toInt() and 0xFF
                if ((sum.inv() and 0xFF) == (buf[i + total - 1].toInt() and 0xFF)) {
                    return Reply(id, buf[i + 4].toInt() and 0xFF, buf.copyOfRange(i + 5, i + 5 + n), i + total)
                }
            }
            i++
        }
        return null
    }

    private const val FF = 0xFF.toByte()
}
