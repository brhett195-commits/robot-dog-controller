package com.example.rldog

import com.example.rldog.policy.GoldenReplay
import com.example.rldog.policy.GoldenResult
import com.example.rldog.policy.Policy
import com.example.rldog.policy.PolicyPackage
import com.example.rldog.policy.TickInput
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * duck_controller.py check() against the Kotlin port, for every package in assets/policies/. onnxruntime-android
 * can't run in a local JVM, so the actions recorded in duck_golden.json stand in for the network here: this checks
 * every number the port computes itself. app/src/androidTest runs the same replay through the real policy.onnx.
 */
class DuckGoldenTest {
    /** The network's outputs as the recording has them, one step at a time. */
    private class RecordedPolicy(golden: String) : Policy {
        private val actions = JSONObject(golden).let { g ->
            // (a get-up golden: scenarios one after another)
            val all = if (g.has("scenarios")) g.getJSONArray("scenarios").let { sc -> (0 until sc.length()).map { sc.getJSONObject(it).getJSONArray("steps") } }
            else listOf(g.getJSONArray("steps"))
            all.flatMap { steps -> List(steps.length()) { n -> steps.getJSONObject(n).getJSONArray("action").let { a -> FloatArray(a.length()) { a.getDouble(it).toFloat() } } } }
        }
        var calls = 0

        override fun run(obs: FloatArray, action: FloatArray) {
            actions[calls++].copyInto(action)
        }
    }

    private fun replay(pkg: PolicyPackage): Pair<GoldenResult, RecordedPolicy> {
        val policy = RecordedPolicy(pkg.golden!!)
        // (a balance package's network pass gets its own copy of the recording: the closed loop has used this one up)
        return pkg.goldenTest(policy, network = RecordedPolicy(pkg.golden)) to policy
    }

    @Test
    fun everyShippedPackageLoadsAndPassesItsGoldenTest() {
        assertTrue("no packages in ${Fixtures.policiesDir.absolutePath}", Fixtures.packages.isNotEmpty())
        for (pkg in Fixtures.packages) {
            assertTrue("${pkg.name}: ${pkg.problems}", pkg.runnable)
            val (result, _) = replay(pkg)
            println("${pkg.name}: ${result.summary}")
            assertTrue("${pkg.name}: ${result.summary}", result.ok)
        }
    }

    @Test
    fun walkReplaysAll240TicksWithinTheLimits() {
        val (result, policy) = replay(Fixtures.walk)
        println("walk: ${result.summary}")
        assertEquals(240, result.steps)
        assertEquals("the network runs every tick", 240, policy.calls)
        assertTrue(result.summary, result.observationMaxDiff < 1e-4)
        assertTrue(result.summary, result.targetMaxDiffRad < 1e-3)
    }

    @Test
    fun rubberFeetWalkReplaysAll240TicksWithinTheLimits() {
        val pkg = Fixtures.rubberFeetWalk
        assertTrue(pkg.problems.toString(), pkg.runnable)
        val (result, policy) = replay(pkg)
        println("rubber_feet_walk: ${result.summary}")
        assertEquals(240, result.steps)
        assertEquals("the network runs every tick", 240, policy.calls)
        assertTrue(result.summary, result.observationMaxDiff < 1e-4)
        assertTrue(result.summary, result.targetMaxDiffRad < 1e-3)
    }

    @Test
    fun rubberFeetWalkUsesWalksPortAndConfig() {
        val walk = Fixtures.walk
        val rubber = Fixtures.rubberFeetWalk
        assertEquals("4167d2a7fbc29567fab5ba0c97d4c1b384d1759970fe4427d6e9d509b83fea35", rubber.controllerSha256)
        assertTrue("same Kotlin port as walk", rubber.port === walk.port)
        assertEquals(walk.config!!.joints, rubber.config!!.joints)
        assertTrue(walk.config.standRad.contentEquals(rubber.config.standRad))
        val c = rubber.newController { _, _ -> }
        assertEquals(96, c.obsSize)
        assertEquals(12, c.actionSize)
        assertEquals(50.0, c.controlHz, 0.0)
    }

    @Test
    fun walkAndRunReplaysAll420TicksOnTheRunPort() {
        val pkg = Fixtures.walkAndRun
        assertTrue(pkg.problems.toString(), pkg.runnable)
        assertEquals("af93d7f7f67f53c319da2b0352e4770c492c4257b22a85a7209e412337d066f2", pkg.controllerSha256)
        assertTrue(pkg.port!!.name, pkg.port.name.startsWith("RunController"))
        val c = pkg.newController { _, _ -> }
        assertEquals("the walk's 96 + the target command (3)", 99, c.obsSize)
        val (result, policy) = replay(pkg)
        println("walk_and_run: ${result.summary}")
        assertEquals(420, result.steps)
        assertEquals(420, policy.calls)
        assertTrue(result.summary, result.ok)
        assertTrue("ease: ${result.summary}", result.easeMaxDiff < 1e-6)
        assertTrue("reference command: ${result.summary}", result.referenceCommandMaxDiff < 1e-6)
    }

    @Test
    fun balanceReplaysAll500TicksOnTheBalancePort() {
        val pkg = Fixtures.balance
        assertTrue(pkg.problems.toString(), pkg.runnable)
        assertTrue(pkg.isBalance)
        assertEquals("a83672b5d0285e0e46985358c77cb4bafede12a39975dca22ba3b104032e3cd0", pkg.controllerSha256)
        assertTrue(pkg.port!!.name, pkg.port.name.startsWith("BalanceController"))
        assertEquals("Walk, run and balance", pkg.title)
        val c = pkg.newController { _, _ -> }
        assertEquals("51 base + 2 phase + 43 duck + 24 servo load + 3 run target", 123, c.obsSize)
        val (result, policy) = replay(pkg)
        println("balance_v2: ${result.summary}")
        assertEquals(500, result.steps)
        assertEquals(500, policy.calls)
        assertTrue(result.summary, result.ok)
        assertTrue(result.summary, result.actionMaxDiff < 1e-4 && result.targetMaxDiffRad < 1e-4)
    }

    @Test
    fun balanceLoadBlockHoldsOnAFailedReadAndFlagsIt() {
        val pkg = Fixtures.balance
        val c = pkg.newController { _, _ -> } as com.example.rldog.policy.BalanceController
        c.loadSign = DoubleArray(12) { if (it == 1) -1.0 else 1.0 }
        assertEquals(-25, com.example.rldog.policy.BalanceController.signedLoad(1049)) // 1049 = 0x400 | 25
        assertEquals(25, com.example.rldog.policy.BalanceController.signedLoad(25))
        val input = TickInput(12)
        pkg.config!!.standRad.copyInto(input.jointAngles)
        input.loadOk.fill(true)
        input.loadRaw.fill(100); input.loadRaw[1] = 100
        c.step(input, DoubleArray(3))
        input.loadOk[0] = false; input.loadRaw[0] = 0
        c.step(input, DoubleArray(3))
        val o = c.lastObs
        assertEquals("held value", 0.1, o[96], 1e-12)
        assertEquals("joint 1 in its sign", -0.1, o[97], 1e-12)
        assertEquals("joint 0 flagged missing", 1.0, o[108], 0.0)
        assertEquals(0.0, o[109], 0.0)
    }

    @Test
    fun balanceMemoryResetsAtStartAndOnRequestOnly() {
        var resets = 0
        val pkg = Fixtures.balance
        val p = object : com.example.rldog.policy.Policy {
            override fun run(obs: FloatArray, action: FloatArray) = action.fill(0f)
            override fun reset() { resets++ }
        }
        val c = pkg.newController(p)
        val before = resets
        val input = TickInput(12)
        repeat(10) { c.step(input, DoubleArray(3)) }
        assertEquals("never while it drives", before, resets)
        c.resetMemory()
        assertEquals(before + 1, resets)
        c.reset()
        assertEquals(before + 2, resets)
    }

    @Test
    fun getupReplaysEveryFallAndGetUp() {
        val pkg = Fixtures.getup
        assertTrue(pkg.problems.toString(), pkg.runnable)
        assertTrue(pkg.isGetup)
        assertEquals("51c6645d6cfc2fc62ddd780a8b2212fc574bb88a5fc293e1150f44578f1e0864", pkg.controllerSha256)
        assertTrue(pkg.port!!.name, pkg.port.name.startsWith("GetupController"))
        assertEquals("Walk and get up", pkg.title)
        val c = pkg.newController { _, _ -> }
        assertEquals("walker 96 + memory 150 + its 21 outputs + get-up 4", 271, c.obsSize)
        assertEquals(21, c.policyOutputs)
        val (result, policy) = replay(pkg)
        println("walk_and_get_up: ${result.summary}")
        assertEquals("left side, back, belly, knocked over walking", 1450, result.steps)
        assertEquals(1450, policy.calls)
        assertTrue(result.summary, result.ok)
    }

    @Test
    fun carpetGetupReplaysEveryFallAndTheRun() {
        val pkg = Fixtures.carpetGetup
        assertTrue(pkg.problems.toString(), pkg.runnable)
        assertTrue(pkg.isGetup)
        assertEquals("03e03193e3f15d992151fdcf429f496be380a8672e04f047044179b84c83499f", pkg.controllerSha256)
        assertTrue(pkg.port!!.name, pkg.port.name.startsWith("GetupController"))
        assertEquals("Carpet walk, run and get up", pkg.title)
        assertTrue("has the run block (Run key, ramps, ease-off)", pkg.config!!.run != null)
        val c = pkg.newController { _, _ -> }
        assertEquals("walker 96 + memory 150 + its 21 outputs + get-up 4 + run target 3", 274, c.obsSize)
        assertEquals(21, c.policyOutputs)
        val (result, policy) = replay(pkg)
        println("carpet_walk_run_get_up: ${result.summary}")
        assertEquals("left side, back, belly, knocked over walking, walk to the top speed / turn / stop", 1750, result.steps)
        assertEquals(1750, policy.calls)
        assertTrue(result.summary, result.ok)
    }

    @Test
    fun hardwoodGetupReplaysEveryFallAndTheRun() {
        val pkg = Fixtures.hardwoodGetup
        assertTrue(pkg.problems.toString(), pkg.runnable)
        assertTrue(pkg.isGetup)
        assertEquals("03e03193e3f15d992151fdcf429f496be380a8672e04f047044179b84c83499f", pkg.controllerSha256)
        assertTrue(pkg.port!!.name, pkg.port.name.startsWith("GetupController"))
        assertEquals("Hardwood walk, run and get up", pkg.title)
        assertTrue("has the run block (Run key, ramps, ease-off)", pkg.config!!.run != null)
        val c = pkg.newController { _, _ -> }
        assertEquals(274, c.obsSize)
        assertEquals(21, c.policyOutputs)
        val (result, policy) = replay(pkg)
        println("hardwood_walk_run_get_up: ${result.summary}")
        assertEquals(1750, result.steps)
        assertEquals(1750, policy.calls)
        assertTrue(result.summary, result.ok)
    }

    @Test
    fun hardwoodGetupByTiltAloneOnTheRobot() = byTiltAlone(Fixtures.hardwoodGetup)

    @Test
    fun mainGetupReplaysEveryFallAndTheRun() {
        val pkg = Fixtures.mainGetup
        assertTrue(pkg.problems.toString(), pkg.runnable)
        assertTrue(pkg.isGetup)
        assertEquals("03e03193e3f15d992151fdcf429f496be380a8672e04f047044179b84c83499f", pkg.controllerSha256)
        assertTrue(pkg.port!!.name, pkg.port.name.startsWith("GetupController"))
        assertEquals("Main: straight walk, run and get up", pkg.title)
        assertTrue("has the run block (Run key, ramps, ease-off)", pkg.config!!.run != null)
        val c = pkg.newController { _, _ -> }
        assertEquals(274, c.obsSize)
        assertEquals(21, c.policyOutputs)
        val (result, policy) = replay(pkg)
        println("main_walk_run_get_up: ${result.summary}")
        assertEquals(1750, result.steps)
        assertEquals(1750, policy.calls)
        assertTrue(result.summary, result.ok)
    }

    @Test
    fun mainGetupByTiltAloneOnTheRobot() = byTiltAlone(Fixtures.mainGetup)

    @Test
    fun getupByTiltAloneOnTheRobot() = byTiltAlone(Fixtures.getup)

    @Test
    fun carpetGetupByTiltAloneOnTheRobot() = byTiltAlone(Fixtures.carpetGetup)

    private fun byTiltAlone(pkg: com.example.rldog.policy.PolicyPackage) {
        val c = pkg.newController { _, a -> a.fill(0f) } as com.example.rldog.policy.GetupController
        val input = TickInput(12)
        pkg.config!!.standRad.copyInto(input.jointAngles)
        val w = doubleArrayOf(0.2, 0.0, 0.0)
        repeat(20) { c.step(input, w) }
        assertTrue("walking", !c.down && c.raw[0] > 0)
        // on its side: gravity along the body's y
        input.gravity[0] = 0.0; input.gravity[1] = 1.0; input.gravity[2] = 0.0
        c.step(input, w)
        assertTrue("down past 55 deg", c.down)
        repeat(100) { c.step(input, w) }
        assertEquals("command zero while down", 0.0, c.raw[0], 0.0)
        assertTrue(c.downS > 1.9)
        // level again: up after 0.65 s, not before
        input.gravity[1] = 0.0; input.gravity[2] = -1.0
        repeat(31) { c.step(input, w) }
        assertTrue("still down at 0.62 s level", c.down)
        repeat(3) { c.step(input, w) }
        assertTrue("up after 0.65 s level", !c.down)
        assertEquals(0.0, c.downS, 0.0)
    }

    @Test
    fun theOldPackagesKeepTheirPorts() {
        assertTrue(Fixtures.walk.port!!.name.startsWith("DuckController"))
        assertTrue(Fixtures.rubberFeetWalk.port!!.name.startsWith("DuckController"))
        assertTrue(Fixtures.walkAndRun.port!!.name.startsWith("RunController"))
        assertTrue(!Fixtures.walkAndRun.isBalance)
    }

    @Test
    fun theNewControllerRunsAWalkPackage() {
        for (dir in listOf("rubber_feet_walk", "walk")) {
            val pkg = Fixtures.withNewController(dir)
            assertTrue(pkg.problems.toString(), pkg.runnable)
            assertTrue(pkg.port!!.name, pkg.port.name.startsWith("RunController"))
            assertEquals(null, pkg.config!!.run)
            assertEquals(null, pkg.reference!!.rates)
            assertEquals(96, pkg.newController { _, _ -> }.obsSize)
            val (result, policy) = replay(pkg)
            println("$dir with the new duck_controller.py: ${result.summary}")
            assertEquals(240, policy.calls)
            assertTrue("$dir: ${result.summary}", result.ok)
        }
    }

    @Test
    fun theOldHashStillMapsToTheWalkPort() {
        for (pkg in listOf(Fixtures.walk, Fixtures.rubberFeetWalk)) {
            assertTrue(pkg.port!!.name, pkg.port.name.startsWith("DuckController"))
        }
    }

    @Test
    fun pickerNames() {
        assertEquals("Walk and run", Fixtures.walkAndRun.title)
        assertEquals("Walk", Fixtures.walk.title)
        assertEquals("Walk (rubber feet)", Fixtures.rubberFeetWalk.title)
        assertTrue(Fixtures.rubberFeetWalk.pageNotes.contains("1 mm rubber tape"))
    }

    @Test
    fun walkHas96InputsAnd12Outputs() {
        val c = Fixtures.walk.newController { _, _ -> }
        assertEquals(96, c.obsSize)
        assertEquals(12, c.actionSize)
        assertEquals(50.0, c.controlHz, 0.0)
    }

    @Test
    fun aModelOfTheWrongSizeFailsBeforeTheReplay() {
        val pkg = Fixtures.walk
        val r = pkg.goldenTest(RecordedPolicy(pkg.golden!!), modelInputs = 310, modelOutputs = 21)
        assertFalse(r.ok)
        assertTrue(r.error, r.error.contains("310 inputs") && r.error.contains("builds 96"))
        val r2 = pkg.goldenTest(RecordedPolicy(pkg.golden), modelInputs = 96, modelOutputs = 21)
        assertFalse(r2.ok)
        assertTrue(r2.error, r2.error.contains("21 outputs"))
    }

    @Test
    fun aWrongNetworkFailsTheGoldenTest() {
        val pkg = Fixtures.walk
        val r = pkg.goldenTest({ _, action -> action.fill(0.5f) })
        println("zeros: ${r.summary}")
        assertFalse(r.ok)
    }

    @Test
    fun aChangedControllerHasNoPort() {
        val dir = java.io.File(Fixtures.policiesDir, "walk")
        val pkg = PolicyPackage("edited") { name ->
            val bytes = java.io.File(dir, name).takeIf { it.isFile }?.readBytes()
            if (name == "duck_controller.py") bytes!! + "\n# changed\n".toByteArray() else bytes
        }
        assertFalse(pkg.runnable)
        assertTrue(pkg.problems.toString(), pkg.problems.any { it.contains("Kotlin port") })
        assertFalse(pkg.goldenTest(RecordedPolicy(pkg.golden!!)).ok)
    }

    @Test
    fun standingStillWithNoCommandStaysNearTheStandPose() {
        val pkg = Fixtures.walk
        val c = pkg.newController { _, action -> action.fill(0f) }
        val input = TickInput(12)
        pkg.config!!.standRad.copyInto(input.jointAngles)
        val zero = DoubleArray(3)
        repeat(100) {
            val t = c.step(input, zero)
            for (i in 0 until 12) assertEquals("joint $i", pkg.config.standRad[i], t[i], 0.2)
        }
        assertEquals("raw command stays zero", 0.0, c.raw.sumOf { kotlin.math.abs(it) }, 0.0)
    }

    @Test
    fun commandsAreHeldAtTheTopSpeeds() {
        val pkg = Fixtures.walk
        val c = pkg.newController { _, action -> action.fill(0f) }
        val input = TickInput(12)
        pkg.config!!.standRad.copyInto(input.jointAngles)
        c.step(input, doubleArrayOf(1.0, -1.0, 1.0))
        assertEquals(0.1999, c.raw[0], 1e-12)
        assertEquals(-0.1, c.raw[1], 1e-12)
        assertEquals(0.8726646259971648, c.raw[2], 1e-12)
        c.step(input, doubleArrayOf(-1.0, 1.0, -1.0))
        assertEquals(-0.1509, c.raw[0], 1e-12)
    }
}
