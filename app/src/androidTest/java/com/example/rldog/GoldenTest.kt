package com.example.rldog

import android.util.Log
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.example.rldog.policy.openNetwork
import com.example.rldog.policy.PackageFiles
import com.example.rldog.policy.PolicyPackage
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/** Every shipped package's golden test through the real policy.onnx, on the phone: ./gradlew connectedDebugAndroidTest */
@RunWith(AndroidJUnit4::class)
class GoldenTest {
    private val assets = InstrumentationRegistry.getInstrumentation().targetContext.assets

    private fun pkg(name: String) = PolicyPackage(name, PackageFiles { f ->
        try { assets.open("policies/$name/$f").use { it.readBytes() } } catch (_: Exception) { null }
    })

    @Test
    fun everyPackagePassesWithTheRealNetwork() {
        val names = assets.list("policies")!!.sorted()
        assertTrue(names.toString(), "walk" in names && "rubber_feet_walk" in names && "walk_and_run" in names && "balance_v2" in names && "walk_and_get_up" in names && "carpet_walk_run_get_up" in names)
        for (name in names) {
            val p = pkg(name)
            val r = openNetwork(p).use { net -> p.goldenTest(net, net.inputSize, net.outputSize) }
            Log.i("GoldenTest", "$name: ${r.summary}")
            assertTrue("$name: ${r.summary}", r.ok)
        }
    }

    @Test
    fun reportInferenceTime() {
        val p = pkg("walk")
        openNetwork(p).use { net ->
            val obs = FloatArray(net.inputSize); val a = FloatArray(net.outputSize)
            repeat(100) { net.run(obs, a) }
            val times = LongArray(1000) { val s = System.nanoTime(); net.run(obs, a); System.nanoTime() - s }.sorted()
            Log.i("GoldenTest", "inference ms: median ${times[500] / 1e6}, 99% ${times[990] / 1e6}")
        }
    }

    @Test
    fun reportBalanceInferenceTime() {
        val p = pkg("balance_v2")
        assertTrue(p.isBalance)
        openNetwork(p).use { net ->
            assertTrue("obs input ${net.inputSize}", net.inputSize == 123 && net.outputSize == 12)
            val obs = FloatArray(net.inputSize); val a = FloatArray(net.outputSize)
            repeat(100) { net.run(obs, a) }
            val times = LongArray(1000) { val s = System.nanoTime(); net.run(obs, a); System.nanoTime() - s }.sorted()
            Log.i("GoldenTest", "balance inference ms (with memory): median ${times[500] / 1e6}, 99% ${times[990] / 1e6}")
        }
    }
}
