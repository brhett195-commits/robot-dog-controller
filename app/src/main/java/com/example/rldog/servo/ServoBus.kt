package com.example.rldog.servo

import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.Future
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit

/** What one servo said this tick. */
class Answer(val state: ServoState, val atNs: Long)

/**
 * Both boards and the twelve servos on them. Which servo is on which board is found by pinging ids 1–12 on every
 * board, at start and whenever a board comes (back); the first pings after a port opens often get no answer, so the
 * missing ids are pinged again every second, for as long as any is missing.
 *
 * Each board has its own I/O thread, so the two boards are read at the same time.
 */
class ServoBus(
    val wantedIds: IntArray = IntArray(12) { it + 1 },
    private val clock: () -> Long = System::nanoTime,
    private val threads: (Runnable, String) -> Thread = { r, name -> Thread(r, name) },
) : ServoIO {
    private class Attached(val board: Board, val io: ExecutorService) {
        @Volatile var pending: Future<Map<Int, Answer>>? = null
    }

    private val attached = CopyOnWriteArrayList<Attached>()
    private val where = ConcurrentHashMap<Int, Board>()
    private val wake = LinkedBlockingQueue<Unit>()

    /** Read with one sync read (instr 82) per board instead of one read per servo. */
    @Volatile override var syncRead = false

    /** Goes up by one each time a board drops off USB; the supervisor compares it with what it last saw. */
    @Volatile override var drops = 0
        private set
    @Volatile override var lastDrop = ""
        private set
    @Volatile override var scanning = false
        private set
    /** Servo ids that answered on two boards: the boards' wiring or numbering is wrong. */
    @Volatile override var conflicts: Set<Int> = emptySet()
        private set

    @Volatile private var running = true
    @Volatile private var scanRequested = true
    private var scanner: Thread? = null

    val boards: List<Board> get() = attached.map { it.board }

    fun boardOf(id: Int): Board? = where[id]

    override fun missing(): List<Int> = wantedIds.filter { !where.containsKey(it) }

    /** Ids on each board, in id order. */
    fun layout(): Map<Board, List<Int>> = boards.associateWith { b -> wantedIds.filter { where[it] === b } }

    override fun layoutText(): Map<String, List<Int>> = layout().mapKeys { it.key.label }

    /** Start pinging missing ids in the background. */
    fun start() {
        if (scanner != null) return
        scanner = threads(Runnable { scanLoop() }, "servo-scan").also {
            it.isDaemon = true
            it.start()
        }
    }

    fun stop() {
        running = false
        scanner?.interrupt()
        for (a in attached) a.io.shutdownNow()
    }

    fun attach(board: Board) {
        val io = Executors.newSingleThreadExecutor { r -> threads(r, "bus-${board.label}").also { it.isDaemon = true } }
        attached += Attached(board, io)
        rescan()
    }

    /** The board has gone: its servos are unassigned until a board answers for them again. */
    fun detach(board: Board, why: String) {
        val a = attached.firstOrNull { it.board === board } ?: return
        board.markDead(why)
        attached.remove(a)
        a.io.shutdownNow()
        where.entries.removeIf { it.value === board }
        lastDrop = "${board.label}: $why"
        drops++
    }

    /** Look for every missing id again now (the page's "Look for servos again", or a board that came back). */
    override fun rescan() {
        scanRequested = true
        wake.offer(Unit)
    }

    private fun scanLoop() {
        while (running) {
            try {
                // A port that has just opened needs a moment before its first answers.
                if (scanRequested) Thread.sleep(FIRST_PING_DELAY_MS)
                scanRequested = false
                if (missing().isNotEmpty() && attached.isNotEmpty()) scanOnce()
                if (!scanRequested) wake.poll(SCAN_EVERY_MS, TimeUnit.MILLISECONDS)
                wake.clear()
            } catch (_: InterruptedException) {
                return
            }
        }
    }

    /** One pass: ping every missing id on every board. Retries come from the loop. */
    fun scanOnce() {
        scanning = true
        try {
            for (id in missing()) {
                for (a in attached.toList()) {
                    if (a.board.dead) continue
                    val ok = try {
                        a.board.ping(id, PING_TIMEOUT_NS)
                    } catch (_: Exception) {
                        false
                    }
                    if (ok) {
                        where[id] = a.board
                        // the same id on another board too? Best effort: one ping each.
                        val others = attached.filter { it !== a && !it.board.dead }.any {
                            try {
                                it.board.ping(id, PING_TIMEOUT_NS)
                            } catch (_: Exception) {
                                false
                            }
                        }
                        conflicts = if (others) conflicts + id else conflicts - id
                        break
                    }
                }
            }
        } finally {
            scanning = false
        }
    }

    /**
     * Read every assigned servo's registers 56..70, both boards at once. Returns what answered by [deadlineNs]
     * (a board still busy from the tick before is skipped). Never throws: a board that fails is detached.
     */
    override fun readAll(deadlineNs: Long): Map<Int, Answer> {
        val out = HashMap<Int, Answer>()
        val jobs = ArrayList<Pair<Attached, Future<Map<Int, Answer>>>>()
        for (a in attached) {
            val ids = wantedIds.filter { where[it] === a.board }.toIntArray()
            if (ids.isEmpty()) continue
            val busy = a.pending?.isDone == false
            if (busy) continue
            val f = try {
                a.io.submit<Map<Int, Answer>> { readBoard(a.board, ids, deadlineNs) }
            } catch (_: Exception) {
                continue
            }
            a.pending = f
            jobs += a to f
        }
        for ((a, f) in jobs) {
            val left = deadlineNs + COLLECT_SLACK_NS - clock()
            try {
                out.putAll(f.get(maxOf(left, 0L), TimeUnit.NANOSECONDS))
            } catch (e: java.util.concurrent.TimeoutException) {
                // still reading: its servos simply have no answer this tick
            } catch (e: Exception) {
                val cause = (e.cause ?: e)
                if (a.board.dead) detach(a.board, a.board.deadWhy.ifEmpty { cause.toString() })
            }
        }
        return out
    }

    private fun readBoard(board: Board, ids: IntArray, deadlineNs: Long): Map<Int, Answer> {
        val out = HashMap<Int, Answer>()
        if (syncRead) {
            val left = minOf(SYNC_READ_TIMEOUT_NS, deadlineNs - clock())
            if (left > 0) for ((id, s) in board.syncReadStates(ids, left)) out[id] = Answer(s, clock())
        } else {
            for (id in ids) {
                val left = minOf(READ_TIMEOUT_NS, deadlineNs - clock())
                if (left <= 0) break
                board.readState(id, left)?.let { out[id] = Answer(it, clock()) }
            }
        }
        return out
    }

    /** One sync write per board with that board's servos. No replies. */
    override fun syncMove(moves: List<Sts.Move>) {
        for (a in attached) {
            val mine = moves.filter { where[it.id] === a.board }
            if (mine.isEmpty()) continue
            try {
                a.board.send(Sts.syncMove(mine))
            } catch (e: Exception) {
                // not answered this time; unplugging is what detaches a board
            }
        }
    }

    /**
     * Torque on or off for these servos: one sync write per board (no replies, so every servo hears it at once),
     * then each servo is written to on its own until it acknowledges, up to [tries] times.
     * Returns the ids that never acknowledged (including any on no board).
     */
    override fun torque(ids: IntArray, on: Boolean, tries: Int): List<Int> {
        for (a in attached) {
            val mine = ids.filter { where[it] === a.board }.toIntArray()
            if (mine.isEmpty()) continue
            try {
                a.board.send(Sts.syncTorque(mine, on))
            } catch (e: Exception) {
                // not answered this time; unplugging is what detaches a board
            }
        }
        val unconfirmed = ArrayList<Int>()
        for (id in ids) {
            var ok = false
            repeat(tries) {
                if (!ok) {
                    val b = where[id]
                    ok = b != null && !b.dead && try {
                        b.writeTorque(id, on, WRITE_TIMEOUT_NS)
                    } catch (_: Exception) {
                        false
                    }
                }
            }
            if (!ok) unconfirmed += id
        }
        return unconfirmed
    }

    override fun readRegister(id: Int, address: Int, len: Int): ByteArray? {
        val b = where[id] ?: return null
        return try {
            b.readBytes(id, address, len, READ_TIMEOUT_NS)
        } catch (_: Exception) {
            null
        }
    }

    override fun writeOne(id: Int, packet: ByteArray): Boolean {
        repeat(3) {
            val b = where[id] ?: return false
            val ok = try {
                b.writeAcked(id, packet, WRITE_TIMEOUT_NS)
            } catch (_: Exception) {
                false
            }
            if (ok) return true
        }
        return false
    }

    companion object {
        const val PING_TIMEOUT_NS = 10_000_000L
        const val READ_TIMEOUT_NS = 5_000_000L
        const val SYNC_READ_TIMEOUT_NS = 8_000_000L
        const val WRITE_TIMEOUT_NS = 10_000_000L
        const val COLLECT_SLACK_NS = 1_000_000L
        const val FIRST_PING_DELAY_MS = 500L
        const val SCAN_EVERY_MS = 1000L
    }
}
