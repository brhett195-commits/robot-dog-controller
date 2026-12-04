package com.example.rldog.servo

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Process
import android.util.Log
import androidx.core.content.ContextCompat
import androidx.core.content.IntentCompat
import com.hoho.android.usbserial.driver.CdcAcmSerialDriver
import com.hoho.android.usbserial.driver.ProbeTable
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import java.io.IOException

/**
 * The Waveshare Bus Servo Adapters on the phone's USB-C hub: CH343 (VID 1A86, PID 55D3), CDC, 1,000,000 baud, 8N1.
 * Each one that is plugged in (and allowed) becomes a [Board] on the [ServoBus]; one that is unplugged is detached.
 */
class UsbBoards(private val context: Context, private val bus: ServoBus) {
    private val usb = context.getSystemService(UsbManager::class.java)

    private class Open(
        val device: UsbDevice,
        val connection: UsbDeviceConnection,
        val port: UsbSerialPort,
        var io: SerialInputOutputManager,
        val board: Board,
    )

    private val open = HashMap<String, Open>() // by device name
    /** Every open and close happens here, one at a time: a board is never opened twice, and the main thread never waits. */
    private val worker = java.util.concurrent.Executors.newSingleThreadExecutor { r -> Thread(r, "usb-boards").apply { isDaemon = true } }
    private var asking: String? = null
    @Volatile var status = "No board plugged in"
        private set

    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context, intent: Intent) {
            val device = IntentCompat.getParcelableExtra(intent, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
            when (intent.action) {
                UsbManager.ACTION_USB_DEVICE_ATTACHED -> scan()
                UsbManager.ACTION_USB_DEVICE_DETACHED -> if (device != null) worker.execute { close(device.deviceName, "unplugged") }
                ACTION_PERMISSION -> {
                    val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                    worker.execute {
                        asking = null
                        if (!granted) status = "USB permission refused for a board. Unplug it and plug it in again to be asked again."
                    }
                    scan() // opens it if allowed, then asks for the next board
                }
            }
        }
    }

    fun start() {
        val filter = IntentFilter().apply {
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
            addAction(ACTION_PERMISSION)
        }
        ContextCompat.registerReceiver(context, receiver, filter, ContextCompat.RECEIVER_NOT_EXPORTED)
        scan()
    }

    fun stop() {
        try {
            context.unregisterReceiver(receiver)
        } catch (_: Exception) {
        }
        worker.execute { synchronized(open) { open.keys.toList() }.forEach { close(it, "the app stopped") } }
        worker.shutdown()
    }

    /** Open every adapter that is plugged in, asking for permission one board at a time. */
    fun scan() {
        try {
            worker.execute { scanNow() }
        } catch (_: java.util.concurrent.RejectedExecutionException) {
        }
    }

    private fun scanNow() {
        val boards = usb.deviceList.values.filter { it.vendorId == VID_WCH && it.productId == PID_CH343 }
        val opened = synchronized(open) { open.keys.toSet() }
        for (device in boards.sortedBy { it.deviceName }) {
            if (device.deviceName in opened) continue
            if (usb.hasPermission(device)) {
                openDevice(device)
            } else if (asking == null) {
                asking = device.deviceName
                status = "Waiting for USB permission: answer the dialog on the phone"
                // The system fills in the extras, so this has to be mutable, and mutable needs an explicit package.
                val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
                val intent = Intent(ACTION_PERMISSION).setPackage(context.packageName)
                usb.requestPermission(device, PendingIntent.getBroadcast(context, device.deviceId, intent, flags))
            }
        }
        val n = synchronized(open) { open.size }
        if (asking == null) status = if (n == 0) "No board plugged in" else "$n board${if (n == 1) "" else "s"} open"
    }

    private fun openDevice(device: UsbDevice) {
        synchronized(open) { if (device.deviceName in open) return }
        try {
            val table = ProbeTable().addProduct(VID_WCH, PID_CH343, CdcAcmSerialDriver::class.java)
            val driver = UsbSerialProber(table).probeDevice(device) ?: throw IOException("no serial driver for this board")
            val connection = usb.openDevice(device) ?: throw IOException("Android wouldn't open the device")
            val port = driver.ports[0]
            try {
                port.open(connection)
                try {
                    port.setParameters(BAUD, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                } catch (e: IOException) {
                    // These CH343 boards refuse SET_LINE_CODING, yet their servos answer at 1 Mbaud: carry on.
                    Log.w(TAG, "the board refused the baud-rate request (${e.message}); using it anyway")
                }
                // pyserial (servo_sliders.py on the Mac) raises both lines when it opens a port; do the same.
                try {
                    port.dtr = true
                    port.rts = true
                } catch (_: Exception) {
                }
            } catch (e: Exception) {
                try {
                    port.close()
                } catch (_: Exception) {
                }
                connection.close()
                throw e
            }
            val label = boardLabel(device)
            val board = Board(label, { bytes -> port.write(bytes, WRITE_TIMEOUT_MS) })
            val io = SerialInputOutputManager(port, object : SerialInputOutputManager.Listener {
                override fun onNewData(data: ByteArray) = board.received(data)
                override fun onRunError(e: Exception) {
                    // The reader asks the board for its USB status after an empty read, and these CH343s refuse it:
                    // that is not the board going away (unplugging is), so start reading again.
                    Log.w(TAG, "$label: the reader stopped (${e.message}); starting it again")
                    worker.execute { restartReader(device.deviceName) }
                }
            })
            io.setThreadPriority(Process.THREAD_PRIORITY_URGENT_AUDIO)
            io.readTimeout = 0
            io.start()
            synchronized(open) { open[device.deviceName] = Open(device, connection, port, io, board) }
            bus.attach(board)
            Log.i(TAG, "opened $label")
        } catch (e: Exception) {
            Log.e(TAG, "couldn't open ${device.deviceName}", e)
            status = "Couldn't open a board: ${e.message}"
        }
    }

    private fun close(deviceName: String, why: String) {
        Log.w(TAG, "closing $deviceName: $why")
        val o = synchronized(open) { open.remove(deviceName) } ?: return
        bus.detach(o.board, why)
        try {
            o.io.stop()
        } catch (_: Exception) {
        }
        try {
            o.port.close()
        } catch (_: Exception) {
        }
        try {
            o.connection.close()
        } catch (_: Exception) {
        }
        val n = synchronized(open) { open.size }
        status = "A board went away ($why). $n open."
    }

    private fun restartReader(deviceName: String) {
        val o = synchronized(open) { open[deviceName] } ?: return
        try {
            o.io.stop()
        } catch (_: Exception) {
        }
        Thread.sleep(50)
        val io = SerialInputOutputManager(o.port, object : SerialInputOutputManager.Listener {
            override fun onNewData(data: ByteArray) = o.board.received(data)
            override fun onRunError(e: Exception) {
                worker.execute { restartReader(deviceName) }
            }
        })
        io.setThreadPriority(Process.THREAD_PRIORITY_URGENT_AUDIO)
        io.readTimeout = 0
        io.start()
        o.io = io
    }

    /** Which USB port of the hub it is on, so the page can tell the two apart. */
    private fun boardLabel(device: UsbDevice) =
        "board ${device.deviceName.substringAfterLast('/')}" + (device.serialNumberOrNull()?.let { " ($it)" } ?: "")

    private fun UsbDevice.serialNumberOrNull(): String? = try {
        serialNumber?.takeIf { it.isNotBlank() }
    } catch (_: SecurityException) {
        null
    }

    companion object {
        const val VID_WCH = 0x1A86
        const val PID_CH343 = 0x55D3
        const val BAUD = 1_000_000
        private const val WRITE_TIMEOUT_MS = 100
        private const val ACTION_PERMISSION = "com.example.rldog.USB_PERMISSION"
        private const val TAG = "UsbBoards"
    }
}
