package com.example.rldog.policy

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import ai.onnxruntime.TensorInfo
import java.io.Closeable
import java.nio.ByteBuffer
import java.nio.ByteOrder

/** A policy.onnx on the phone: its own input / output sizes (the obs input, the actions output), closed when done. */
interface NetworkPolicy : Policy, Closeable {
    val inputSize: Int
    val outputSize: Int
}

/** The right network for a package: recurrent (obs, h -> actions, h_out) for a balance package, else the plain one. */
fun openNetwork(pkg: PolicyPackage): NetworkPolicy {
    val b = pkg.config?.balance
    return if (pkg.isBalance && b != null) RecurrentOnnxPolicy(pkg.model!!, b.hiddenShape) else OnnxPolicy(pkg.model!!)
}

/** policy.onnx. One session and one input buffer, reused every tick from one thread. */
class OnnxPolicy(model: ByteArray) : NetworkPolicy {
    private val env = OrtEnvironment.getEnvironment()
    private val session = OrtSession.SessionOptions().use { options ->
        options.setIntraOpNumThreads(1)
        options.setInterOpNumThreads(1)
        env.createSession(model, options)
    }
    private val inputName = session.inputNames.first()
    private val outputName = if ("actions" in session.outputNames) "actions" else session.outputNames.first()

    /** How many numbers the model takes and gives, from its own input and output shapes. */
    override val inputSize = lastDim(session.inputInfo.getValue(inputName).info)
    override val outputSize = lastDim(session.outputInfo.getValue(outputName).info)

    private val inputBuffer = ByteBuffer.allocateDirect(inputSize * Float.SIZE_BYTES).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val inputTensor = OnnxTensor.createTensor(env, inputBuffer, longArrayOf(1, inputSize.toLong()))
    private val inputs = mapOf(inputName to inputTensor)

    override fun run(obs: FloatArray, action: FloatArray) {
        inputBuffer.rewind()
        inputBuffer.put(obs)
        session.run(inputs, setOf(outputName)).use { result ->
            val output = (result.get(0) as OnnxTensor).floatBuffer
            output.get(action, 0, action.size)
        }
    }

    override fun close() {
        inputTensor.close()
        session.close()
    }

    internal companion object {
        fun lastDim(info: Any): Int {
            val shape = (info as TensorInfo).shape
            return shape.last().toInt()
        }
    }
}

/**
 * The balance policy.onnx, with its memory: inputs by name obs [1, n] and h [layers, 1, size], outputs actions [1, J] and
 * h_out (h's shape). h lives in a direct float buffer; after each run h_out is copied into it, so the next tick gets it.
 * [reset] zeros it. The shapes come from the model and must match robot_config.json balance.policy.hidden_shape.
 */
class RecurrentOnnxPolicy(model: ByteArray, expectedHidden: IntArray) : NetworkPolicy {
    private val env = OrtEnvironment.getEnvironment()
    private val session = OrtSession.SessionOptions().use { options ->
        options.setIntraOpNumThreads(1)
        options.setInterOpNumThreads(1)
        env.createSession(model, options)
    }
    private val hiddenShape: LongArray
    override val inputSize: Int
    override val outputSize: Int

    init {
        for (n in listOf("obs", "h")) require(n in session.inputNames) { "policy.onnx has no input \"$n\" (it has ${session.inputNames})" }
        for (n in listOf("actions", "h_out")) require(n in session.outputNames) { "policy.onnx has no output \"$n\" (it has ${session.outputNames})" }
        hiddenShape = (session.inputInfo.getValue("h").info as TensorInfo).shape
        require(hiddenShape.map { it.toInt() } == expectedHidden.toList()) {
            "policy.onnx's memory is ${hiddenShape.toList()}, robot_config.json says ${expectedHidden.toList()}"
        }
        inputSize = OnnxPolicy.lastDim(session.inputInfo.getValue("obs").info)
        outputSize = OnnxPolicy.lastDim(session.outputInfo.getValue("actions").info)
    }

    private val hiddenSize = hiddenShape.fold(1L) { a, v -> a * v }.toInt()
    private val obsBuffer = ByteBuffer.allocateDirect(inputSize * Float.SIZE_BYTES).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val hBuffer = ByteBuffer.allocateDirect(hiddenSize * Float.SIZE_BYTES).order(ByteOrder.nativeOrder()).asFloatBuffer()
    private val obsTensor = OnnxTensor.createTensor(env, obsBuffer, longArrayOf(1, inputSize.toLong()))
    private val hTensor = OnnxTensor.createTensor(env, hBuffer, hiddenShape)
    private val inputs = mapOf("obs" to obsTensor, "h" to hTensor)
    private val outputs = setOf("actions", "h_out")
    private val hNext = FloatArray(hiddenSize)

    override fun run(obs: FloatArray, action: FloatArray) {
        obsBuffer.rewind()
        obsBuffer.put(obs)
        hBuffer.rewind()
        session.run(inputs, outputs).use { result ->
            (result.get("actions").get() as OnnxTensor).floatBuffer.get(action, 0, action.size)
            (result.get("h_out").get() as OnnxTensor).floatBuffer.get(hNext, 0, hiddenSize)
        }
        hBuffer.rewind()
        hBuffer.put(hNext)
    }

    override fun reset() {
        hBuffer.rewind()
        for (i in 0 until hiddenSize) hBuffer.put(0f)
    }

    override fun close() {
        obsTensor.close()
        hTensor.close()
        session.close()
    }
}
