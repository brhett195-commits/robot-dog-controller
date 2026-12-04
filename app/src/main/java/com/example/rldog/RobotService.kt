package com.example.rldog

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.net.wifi.WifiManager
import android.os.Build
import android.os.IBinder
import android.os.PowerManager
import android.os.Process
import android.util.Log
import androidx.core.app.NotificationCompat
import androidx.core.app.ServiceCompat
import com.example.rldog.control.ControlLoop
import com.example.rldog.control.PolicySlot
import com.example.rldog.control.Settings
import com.example.rldog.control.Supervisor
import com.example.rldog.imu.ImuReader
import com.example.rldog.policy.NetworkPolicy
import com.example.rldog.policy.openNetwork
import com.example.rldog.policy.PackageFiles
import com.example.rldog.policy.PolicyPackage
import com.example.rldog.servo.ServoBus
import com.example.rldog.servo.UsbBoards
import com.example.rldog.web.WebServer
import kotlin.concurrent.thread

/** Keeps the control loop, sensors, USB and web server alive in the foreground (the screen may sleep). */
class RobotService : Service() {
    @Volatile var supervisor: Supervisor? = null
        private set
    @Volatile var startError: String? = null
        private set
    @Volatile var usbStatus = ""
        get() = boards?.status ?: field
        private set

    private var imu: ImuReader? = null
    private var bus: ServoBus? = null
    private var boards: UsbBoards? = null
    private var loop: ControlLoop? = null
    private var web: WebServer? = null
    private val policies = ArrayList<NetworkPolicy>()
    private var wakeLock: PowerManager.WakeLock? = null
    private var wifiLock: WifiManager.WifiLock? = null

    override fun onCreate() {
        super.onCreate()
        instance = this
        ServiceCompat.startForeground(
            this, NOTIFICATION_ID, buildNotification(),
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE else 0,
        )
        acquireLocks()
        thread(name = "robot-start") { startRobot() }
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int) = START_NOT_STICKY

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onDestroy() {
        web?.stopServing()
        loop?.stop()
        imu?.stop()
        boards?.stop()
        bus?.stop()
        policies.forEach { it.close() }
        wifiLock?.takeIf { it.isHeld }?.release()
        wakeLock?.takeIf { it.isHeld }?.release()
        instance = null
        super.onDestroy()
    }

    fun scanUsb() {
        boards?.scan()
    }

    private fun startRobot() {
        try {
            val names = assets.list("policies")?.sortedBy { if (it == Supervisor.MAIN_POLICY) "" else it }.orEmpty()
            val slots = names.map { name ->
                val pkg = PolicyPackage(name, assetFiles("policies/$name"))
                var error = ""
                val controller = if (!pkg.runnable) null else try {
                    val p = openNetwork(pkg).also { policies += it } // recurrent for a balance package
                    pkg.newController(p)
                } catch (t: Throwable) {
                    error = t.toString()
                    null
                }
                PolicySlot(pkg, controller, error)
            }.sortedBy { it.pkg.title } // "Walk" first (and the default with nothing saved), then "Walk (rubber feet)"
            val prefs = getSharedPreferences("robot", Context.MODE_PRIVATE)
            val settings = object : Settings {
                override fun get(key: String) = prefs.getString(key, null)
                override fun put(key: String, value: String) = prefs.edit().putString(key, value).apply()
            }
            val servoBus = ServoBus(threads = { r, n ->
                Thread({ Process.setThreadPriority(Process.THREAD_PRIORITY_URGENT_AUDIO); r.run() }, n)
            }).also { bus = it }
            val sensors = ImuReader(this).also { imu = it }
            val sup = Supervisor(slots, servoBus, sensors, settings)
            supervisor = sup
            sensors.start()
            servoBus.start()
            loop = ControlLoop(sup, sup.controlHz).also { it.start() }
            web = WebServer(PORT, assetText("web/index.html"), assetText("web/remote.html"), assetText("web/qrcode.js"), sup).also { it.startServing() }
            // Last: these boards make opening slow (they refuse the baud-rate request and the library waits it out).
            boards = UsbBoards(this, servoBus).also { it.start() }

            // The golden test of every package, with the real network, before any of them may power the legs.
            for (slot in slots) {
                val result = try {
                    if (!slot.pkg.runnable) slot.pkg.goldenTest(com.example.rldog.policy.Policy { _, _ -> }) else openNetwork(slot.pkg).use { p ->
                        slot.pkg.goldenTest(p, p.inputSize, p.outputSize)
                    }
                } catch (t: Throwable) {
                    com.example.rldog.policy.GoldenResult.failed(t.toString())
                }
                Log.i(TAG, "golden ${slot.pkg.name}: ${result.summary}")
                slot.golden = result
            }
        } catch (t: Throwable) {
            Log.e(TAG, "Couldn't start", t)
            startError = t.toString()
        }
    }

    private fun assetFiles(dir: String) = PackageFiles { name ->
        try {
            assets.open("$dir/$name").use { it.readBytes() }
        } catch (_: Exception) {
            null
        }
    }

    private fun assetText(name: String) = assets.open(name).bufferedReader().use { it.readText() }

    private fun acquireLocks() {
        wakeLock = getSystemService(PowerManager::class.java)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "rldog:control")
            .apply { setReferenceCounted(false); acquire() }
        val wifiMode = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) WifiManager.WIFI_MODE_FULL_LOW_LATENCY
        else @Suppress("DEPRECATION") WifiManager.WIFI_MODE_FULL_HIGH_PERF
        wifiLock = applicationContext.getSystemService(WifiManager::class.java)
            .createWifiLock(wifiMode, "rldog:keys")
            .apply { setReferenceCounted(false); acquire() }
    }

    private fun buildNotification(): Notification {
        getSystemService(NotificationManager::class.java).createNotificationChannel(
            NotificationChannel(CHANNEL_ID, getString(R.string.notification_channel), NotificationManager.IMPORTANCE_LOW),
        )
        val open = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE)
        return NotificationCompat.Builder(this, CHANNEL_ID)
            .setSmallIcon(R.drawable.ic_launcher_foreground)
            .setContentTitle(getString(R.string.app_name))
            .setContentText(getString(R.string.notification_text, PORT))
            .setContentIntent(open)
            .setOngoing(true)
            .build()
    }

    companion object {
        const val PORT = 8081
        private const val TAG = "RobotService"
        private const val NOTIFICATION_ID = 1
        private const val CHANNEL_ID = "robot"

        @Volatile var instance: RobotService? = null
            private set
    }
}
