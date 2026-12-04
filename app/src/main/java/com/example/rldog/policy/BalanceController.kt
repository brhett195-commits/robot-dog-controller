package com.example.rldog.policy

/**
 * Line-by-line port of balance_controller.py (sha256 a83672b5…): the walk-to-run loop ([RunController], whose port is
 * verified by walk_and_run's golden test) with the policy's memory and the servo-load inputs.
 *
 * step(): first the load block from this tick's reads (held values where a read failed, then the "missing" flags),
 * then exactly RunController.step, whose observation gets the block just before the run target:
 * base 0..50, phase 51..52, duck 53..95, servo load 96..119 (values, then flags), run target 120..122.
 * The policy keeps its own hidden state (RecurrentOnnxPolicy): reset() and resetMemory() empty it.
 */
class BalanceController(
    c: DuckConfig,
    ref: Reference,
    policy: Policy,
    /** One ±1 per joint: the direction that turns the servo's position into the joint angle (servos.json's sign(k)). */
    loadSign: DoubleArray,
) : RunController(c, ref, policy, extraInputs = blockSize(c)) {
    private val b = c.balance ?: throw IllegalArgumentException("robot_config.json has no \"balance\" block")
    private val J = c.jointCount
    private val flags = b.flags

    var loadSign: DoubleArray = loadSign.copyOf()
        set(v) {
            require(v.size == J && v.all { it == 1.0 || it == -1.0 }) { "load_sign must be one +1 or -1 per joint" }
            field = v.copyOf()
        }

    /** The last good reading of each servo (register / 1000, the joint's sign), this tick's (NaN where it failed), the flags. */
    val loadHeld = DoubleArray(J)
    val loadNow = DoubleArray(J)
    val loadFlag = DoubleArray(J)
    private val block = DoubleArray(blockSize(c))

    init {
        val names = b.layout.map { it.first }
        require(names == PARTS) { "this loop builds the observation $PARTS, the package's policy wants $names" }
        require(c.run?.targetObs == true) { "a balance package carries the walk-to-run target input (\"run\" \"target_obs\")" }
        require(b.outputs == J) { "robot_config.json balance.policy.outputs is ${b.outputs}, the joints are $J" }
        require(obsSize == b.inputs) { "built $obsSize inputs, the policy takes ${b.inputs}" }
        this.loadSign = loadSign
        resetLoads()
    }

    override fun reset() {
        resetRun()
        resetLoads()
        resetMemory()
    }

    override fun resetMemory() {
        policy.reset()
    }

    private fun resetLoads() {
        loadHeld.fill(0.0)
        loadFlag.fill(0.0)
        loadNow.fill(0.0)
    }

    override fun step(input: TickInput, command: DoubleArray): DoubleArray {
        // the load block first, from this tick's reads
        for (j in 0 until J) {
            val ok = input.loadOk[j]
            val v = loadSign[j] * signedLoad(input.loadRaw[j]) / FULL
            loadNow[j] = if (ok) v else Double.NaN
            if (ok) loadHeld[j] = v
            loadFlag[j] = if (ok) 0.0 else 1.0
        }
        loadHeld.copyInto(block, 0)
        if (flags) loadFlag.copyInto(block, J)
        return stepRun(input, command)
    }

    override fun fillExtra(obs: DoubleArray, at: Int) {
        block.copyInto(obs, at)
    }

    companion object {
        const val DIR_BIT = 10
        const val FULL = 1000.0
        val PARTS = listOf("base", "phase", "duck", "servo_load", "run_target")

        /** signed(w) = -(w & 0x3FF) if w & 0x400 else w & 0x3FF */
        fun signedLoad(raw: Int): Int {
            val mag = raw and ((1 shl DIR_BIT) - 1)
            return if (raw and (1 shl DIR_BIT) != 0) -mag else mag
        }

        private fun blockSize(c: DuckConfig): Int {
            val b = c.balance ?: return 0
            return if (b.flags) 2 * c.jointCount else c.jointCount
        }
    }
}
