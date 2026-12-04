package com.example.rldog.imu

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.os.Process

/** The phone's gyroscope, gravity and accelerometer, as fast as the phone allows. The callbacks only keep the newest value. */
class ImuReader(context: Context) : ImuSource, SensorEventListener {
    private val manager = context.getSystemService(SensorManager::class.java)
    private val gyroSensor = manager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val gravitySensor = manager.getDefaultSensor(Sensor.TYPE_GRAVITY)
    private val accelSensor = manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)

    private class Latest {
        val raw = DoubleArray(3)
        var at = 0L
        var seen = false
        var count = 0
        var windowStart = 0L
        var hz = 0.0
    }

    private val lock = Any()
    private val gyro = Latest()
    private val gravity = Latest()
    private val accel = Latest()

    private val scratch = DoubleArray(3)
    private val gyroRaw = DoubleArray(3)
    private val gravityRaw = DoubleArray(3)
    private val accelRaw = DoubleArray(3)

    private var thread: HandlerThread? = null

    @Volatile override var mount = Mount()

    fun start() {
        val t = HandlerThread("imu", Process.THREAD_PRIORITY_URGENT_DISPLAY).also { it.start() }
        thread = t
        val handler = Handler(t.looper)
        for (sensor in listOfNotNull(gyroSensor, gravitySensor, accelSensor)) {
            manager.registerListener(this, sensor, SensorManager.SENSOR_DELAY_FASTEST, handler)
        }
    }

    fun stop() {
        manager.unregisterListener(this)
        thread?.quitSafely()
        thread = null
    }

    override fun onSensorChanged(event: SensorEvent) {
        val now = System.nanoTime()
        val latest = when (event.sensor.type) {
            Sensor.TYPE_GYROSCOPE -> gyro
            Sensor.TYPE_GRAVITY -> gravity
            Sensor.TYPE_ACCELEROMETER -> accel
            else -> return
        }
        synchronized(lock) {
            for (i in 0 until 3) latest.raw[i] = event.values[i].toDouble()
            latest.at = now
            latest.seen = true
            latest.count++
            if (latest.windowStart == 0L) latest.windowStart = now
            val elapsed = now - latest.windowStart
            if (elapsed >= 1_000_000_000L) {
                latest.hz = latest.count * 1e9 / elapsed
                latest.count = 0
                latest.windowStart = now
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) = Unit

    override fun read(into: ImuSample, nowNs: Long) {
        val stalest: Long
        synchronized(lock) {
            gyro.raw.copyInto(gyroRaw)
            gravity.raw.copyInto(gravityRaw)
            accel.raw.copyInto(accelRaw)
            stalest = if (gyro.seen && gravity.seen && accel.seen) minOf(gyro.at, gravity.at, accel.at) else 0L
        }
        if (stalest == 0L) {
            into.ageNs = Long.MAX_VALUE // keep the level, still defaults until every sensor has spoken
            return
        }
        val m = mount
        ImuMath.gravity(gravityRaw, m, scratch, into.gravity)
        ImuMath.gyro(gyroRaw, m, into.gyro)
        ImuMath.accG(accelRaw, m, scratch, into.accG)
        into.ageNs = nowNs - stalest
    }

    override fun info(): SensorsInfo = synchronized(lock) {
        val now = System.nanoTime()
        SensorsInfo(describe(gyroSensor, gyro, now), describe(gravitySensor, gravity, now), describe(accelSensor, accel, now))
    }

    private fun describe(sensor: Sensor?, latest: Latest, now: Long) = SensorInfo(
        present = sensor != null,
        name = sensor?.name ?: "",
        // A sensor that has stopped has no rate, whatever it last measured.
        hz = if (latest.seen && now - latest.at < 1_000_000_000L) latest.hz else 0.0,
    )
}
