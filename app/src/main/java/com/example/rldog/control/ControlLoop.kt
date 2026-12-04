package com.example.rldog.control

import android.os.Process
import android.util.Log
import java.util.concurrent.locks.LockSupport
import kotlin.math.roundToLong

/** Runs the supervisor at control_hz on its own thread, on a grid from a monotonic clock so it doesn't drift. */
class ControlLoop(private val supervisor: Supervisor, hz: Double) {
    private val periodNs = (1e9 / hz).roundToLong()
    @Volatile private var running = false
    private var thread: Thread? = null

    fun start() {
        running = true
        thread = Thread(::run, "control-loop").also { it.start() }
    }

    fun stop() {
        running = false
        thread?.join(1000)
        supervisor.shutdown()
    }

    private fun run() {
        Process.setThreadPriority(Process.THREAD_PRIORITY_URGENT_AUDIO)
        var next = System.nanoTime() + periodNs
        while (running) {
            var wait = next - System.nanoTime()
            while (wait > 0) {
                LockSupport.parkNanos(wait)
                wait = next - System.nanoTime()
            }
            val start = System.nanoTime()
            try {
                supervisor.tick(start)
            } catch (t: Throwable) {
                // tick catches its own failures; if one ever gets out, stop sending: the servos hold the last pose.
                Log.e("ControlLoop", "tick failed", t)
                running = false
            }
            val end = System.nanoTime()
            val scheduled = next
            next += periodNs
            // Far behind: skip the missed slots rather than rush through them (the gait's clock assumes 20 ms a tick).
            val missed = if (end - next >= periodNs) (end - next) / periodNs else 0L
            next += missed * periodNs
            supervisor.stats.record(scheduled, start, end, periodNs, missed)
        }
    }
}

/** Ticks a second, ticks that ran late, and how long the work and the bus reads take. */
class LoopStats {
    @Volatile var hz = 0.0
        private set
    @Volatile var worstMs = 0.0
        private set
    /** Ticks that finished after the next one was due, plus slots skipped altogether. Since the last [resetCounts]. */
    @Volatile var late = 0L
        private set
    @Volatile var ticks = 0L
        private set
    @Volatile var busMs = 0.0
        private set
    @Volatile var busWorstMs = 0.0
        private set

    private var windowStart = 0L
    private var windowTicks = 0
    private var windowWorst = 0L
    private var previousWorst = 0L
    private var busSum = 0L
    private var busCount = 0
    private var busWindowWorst = 0L

    fun recordBus(ns: Long) {
        busSum += ns
        busCount++
        if (ns > busWindowWorst) busWindowWorst = ns
    }

    fun record(scheduledNs: Long, startNs: Long, endNs: Long, periodNs: Long, missed: Long) {
        ticks++
        if (endNs - scheduledNs > periodNs) late++
        late += missed
        val took = endNs - startNs
        if (took > windowWorst) windowWorst = took
        windowTicks++
        if (windowStart == 0L) windowStart = startNs
        val elapsed = startNs - windowStart
        if (elapsed >= WINDOW_NS) {
            hz = (windowTicks - 1) * 1e9 / elapsed
            worstMs = maxOf(windowWorst, previousWorst) / 1e6
            previousWorst = windowWorst
            windowWorst = 0
            windowTicks = 1
            windowStart = startNs
            busMs = if (busCount > 0) busSum / busCount / 1e6 else 0.0
            busWorstMs = busWindowWorst / 1e6
            busSum = 0
            busCount = 0
            busWindowWorst = 0
        }
    }

    fun resetCounts() {
        late = 0
        ticks = 0
    }

    private companion object {
        const val WINDOW_NS = 1_000_000_000L
    }
}
