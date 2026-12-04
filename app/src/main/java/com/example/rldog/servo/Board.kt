package com.example.rldog.servo

import java.io.IOException
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

/** Bytes out to one USB serial port. What comes back is handed to [Board.received] by whoever reads the port. */
fun interface ByteLink {
    @Throws(IOException::class)
    fun write(bytes: ByteArray)
}

/**
 * One Waveshare Bus Servo Adapter: one USB serial port, a half-duplex bus, one exchange at a time.
 * Like servo_sliders.py _transact(): empty the input, send, wait for the reply, skipping an echo of what was sent
 * (some adapters echo it). Nothing here retries: the caller decides what a missing answer means.
 */
class Board(val label: String, private val link: ByteLink, private val clock: () -> Long = System::nanoTime) {
    private val exchange = ReentrantLock()
    private val rxLock = ReentrantLock()
    private val arrived = rxLock.newCondition()
    private var rx = ByteArray(1024)
    private var rxLen = 0

    /** Set once the port has gone (unplugged, or a write failed). A dead board is never used again. */
    @Volatile var dead = false
        private set
    @Volatile var deadWhy = ""
        private set

    /** Whatever arrived on the port. Called from the port's reader thread. */
    fun received(data: ByteArray, n: Int = data.size) {
        rxLock.withLock {
            if (rxLen + n > rx.size) {
                // nobody is waiting for this much: keep the newest bytes
                if (n >= rx.size) {
                    System.arraycopy(data, n - rx.size, rx, 0, rx.size)
                    rxLen = rx.size
                } else {
                    val keep = rx.size - n
                    System.arraycopy(rx, rxLen - keep, rx, 0, keep)
                    System.arraycopy(data, 0, rx, keep, n)
                    rxLen = rx.size
                }
            } else {
                System.arraycopy(data, 0, rx, rxLen, n)
                rxLen += n
            }
            arrived.signalAll()
        }
    }

    fun markDead(why: String) {
        deadWhy = why
        dead = true
    }

    /** A packet that gets no reply (sync write). */
    fun send(packet: ByteArray) {
        exchange.withLock { write(packet) }
    }

    /** Ping (instr 1). True when the servo answers. */
    fun ping(id: Int, timeoutNs: Long): Boolean {
        val request = Sts.ping(id)
        val got = exchange.withLock { transact(request, intArrayOf(id), 0, timeoutNs) }
        if (got.replies.containsKey(id)) return true
        // A ping's echo looks exactly like a reply with error byte 1. Only the echo came back, or a reply that
        // happens to be identical to it: a read, whose reply can't be mistaken for its echo, tells which.
        return got.onlyEcho && readState(id, timeoutNs) != null
    }

    /** Read registers 56..70 of one servo (instr 2, params [56, 15]). */
    fun readState(id: Int, timeoutNs: Long): ServoState? {
        val got = exchange.withLock { transact(Sts.readState(id), intArrayOf(id), Sts.STATE_LEN, timeoutNs) }
        val r = got.replies[id] ?: return null
        return Sts.decodeState(r.data, 0, r.error)
    }

    /** Read [len] bytes from [address] of one servo; null when it didn't answer. */
    fun readBytes(id: Int, address: Int, len: Int, timeoutNs: Long): ByteArray? {
        val got = exchange.withLock { transact(Sts.read(id, address, len), intArrayOf(id), len, timeoutNs) }
        return got.replies[id]?.data
    }

    /** Sync read (instr 82): one request, each servo answers in turn. Only the servos that answered are in the map. */
    fun syncReadStates(ids: IntArray, timeoutNs: Long): Map<Int, ServoState> {
        if (ids.isEmpty()) return emptyMap()
        val got = exchange.withLock { transact(Sts.syncReadState(ids), ids, Sts.STATE_LEN, timeoutNs) }
        return got.replies.mapValues { (_, r) -> Sts.decodeState(r.data, 0, r.error) }
    }

    /** Any packet that gets a plain acknowledgement (a write); true when it came. */
    fun writeAcked(id: Int, packet: ByteArray, timeoutNs: Long): Boolean {
        val got = exchange.withLock { transact(packet, intArrayOf(id), 0, timeoutNs) }
        return got.replies.containsKey(id)
    }

    /** Write register 40 (torque) on one servo; true when it acknowledged. */
    fun writeTorque(id: Int, on: Boolean, timeoutNs: Long): Boolean {
        val got = exchange.withLock { transact(Sts.torque(id, on), intArrayOf(id), 0, timeoutNs) }
        return got.replies.containsKey(id)
    }

    private class Got(val replies: Map<Int, Sts.Reply>, val onlyEcho: Boolean)

    private fun transact(request: ByteArray, ids: IntArray, n: Int, timeoutNs: Long): Got {
        rxLock.withLock { rxLen = 0 }
        write(request)
        val deadline = clock() + timeoutNs
        val replies = HashMap<Int, Sts.Reply>()
        var echoEnd = -1
        rxLock.withLock {
            while (true) {
                if (echoEnd < 0) echoEnd = indexOf(rx, rxLen, request).let { if (it < 0) -1 else it + request.size }
                val from = if (echoEnd < 0) 0 else echoEnd
                for (id in ids) {
                    if (id !in replies) Sts.findReply(rx, from, rxLen, id, n)?.let { replies[id] = it }
                }
                if (replies.size == ids.size) break
                val left = deadline - clock()
                if (left <= 0) break
                arrived.awaitNanos(left)
            }
            return Got(replies, onlyEcho = replies.isEmpty() && echoEnd == rxLen && echoEnd > 0)
        }
    }

    private fun write(bytes: ByteArray) {
        if (dead) throw IOException("$label is gone: $deadWhy")
        link.write(bytes) // a failed write is that exchange's failure; only unplugging makes a board dead
    }

    private companion object {
        fun indexOf(buf: ByteArray, len: Int, what: ByteArray): Int {
            var i = 0
            while (i + what.size <= len) {
                var k = 0
                while (k < what.size && buf[i + k] == what[k]) k++
                if (k == what.size) return i
                i++
            }
            return -1
        }
    }
}
