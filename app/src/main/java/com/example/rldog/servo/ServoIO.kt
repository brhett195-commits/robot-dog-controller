package com.example.rldog.servo

/** What the supervisor needs from the servo bus. [ServoBus] on the phone; a fake in the tests. */
interface ServoIO {
    /** Every assigned servo's registers 56..70, read by [deadlineNs]. Servos that didn't answer are missing. */
    fun readAll(deadlineNs: Long): Map<Int, Answer>

    /** One sync write per board. No replies. */
    fun syncMove(moves: List<Sts.Move>)

    /** Torque on or off; returns the ids that didn't acknowledge. */
    fun torque(ids: IntArray, on: Boolean, tries: Int = 3): List<Int>

    /** Wanted ids that no board has answered for. */
    fun missing(): List<Int>

    /** Board label → its servo ids. */
    fun layoutText(): Map<String, List<Int>>

    val drops: Int
    val lastDrop: String
    val scanning: Boolean
    val conflicts: Set<Int>
    var syncRead: Boolean
    fun rescan()

    /** Send one write to one servo until it acknowledges (up to 3 times). */
    fun writeOne(id: Int, packet: ByteArray): Boolean

    /** Read [len] bytes from [address] of one servo; null when it didn't answer (or there's no bus to ask). */
    fun readRegister(id: Int, address: Int, len: Int): ByteArray? = null
}
