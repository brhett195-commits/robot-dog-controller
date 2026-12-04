package com.example.rldog.web

import android.util.Log
import com.example.rldog.control.Supervisor
import com.example.rldog.control.UiCommand
import fi.iki.elonen.NanoWSD
import org.json.JSONException
import org.json.JSONObject
import java.io.IOException
import java.net.Inet4Address
import java.net.NetworkInterface
import java.util.concurrent.CopyOnWriteArraySet
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/**
 * The page, the phone remote (/remote: the driving controls only, sized for a phone's screen) and one WebSocket.
 * Also /qrcode.js (qrcode-generator, MIT) and /addresses (the phone's Wi-Fi addresses: the page's QR code for the remote).
 * It never touches the servos: it only posts to the supervisor.
 */
class WebServer(
    private val port: Int,
    private val page: String,
    private val remote: String,
    private val qrJs: String,
    private val supervisor: Supervisor,
) : NanoWSD(port) {
    private val sockets = CopyOnWriteArraySet<PageSocket>()
    private val publisher = Executors.newSingleThreadScheduledExecutor { r -> Thread(r, "web-status").apply { isDaemon = true } }

    fun startServing() {
        start(0, true)
        publisher.scheduleWithFixedDelay(::publish, 0, STATUS_MS, TimeUnit.MILLISECONDS)
    }

    fun stopServing() {
        publisher.shutdownNow()
        stop()
    }

    override fun serve(session: IHTTPSession): Response {
        // Another site open in the computer's browser must not be able to open this socket and drive the dog.
        if (isWebsocketRequested(session)) {
            val origin = session.headers["origin"]
            if (origin != null && origin.substringAfter("://") != session.headers["host"]) {
                return newFixedLengthResponse(Response.Status.FORBIDDEN, MIME_PLAINTEXT, "Wrong origin")
            }
        }
        return super.serve(session)
    }

    override fun serveHttp(session: IHTTPSession): Response {
        val (type, body) = when (session.uri) {
            "/", "/index.html" -> "text/html; charset=utf-8" to page
            "/remote", "/remote.html" -> "text/html; charset=utf-8" to remote
            "/qrcode.js" -> "text/javascript; charset=utf-8" to qrJs
            "/addresses" -> "application/json" to addressesJson()
            else -> return newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "Not found")
        }
        return newFixedLengthResponse(Response.Status.OK, type, body).apply { addHeader("Cache-Control", "no-store") }
    }

    /** {"port": 8081, "addresses": ["192.168.0.181", ...]}: IPv4 of the interfaces that are up, Wi-Fi (wlan) first. */
    private fun addressesJson(): String {
        val list = try {
            NetworkInterface.getNetworkInterfaces().toList()
                .filter { it.isUp && !it.isLoopback }
                .sortedBy { if (it.name.startsWith("wlan")) 0 else 1 }
                .flatMap { it.inetAddresses.toList() }
                .filterIsInstance<Inet4Address>()
                .mapNotNull { it.hostAddress }
        } catch (_: Exception) {
            emptyList()
        }
        return JSONObject().put("port", port).put("addresses", org.json.JSONArray(list)).toString()
    }

    override fun openWebSocket(handshake: IHTTPSession): WebSocket = PageSocket(handshake)

    private fun publish() {
        try {
            val status = supervisor.status ?: return
            if (sockets.isEmpty()) return
            val json = StatusJson.build(status)
            for (socket in sockets) {
                try {
                    socket.send(json)
                } catch (_: IOException) {
                    sockets.remove(socket)
                }
            }
        } catch (t: Throwable) {
            Log.e("WebServer", "publish failed", t) // scheduleWithFixedDelay stops for good after a throw
        }
    }

    private fun onMessage(client: Any, text: String) {
        val m = try {
            JSONObject(text)
        } catch (_: JSONException) {
            return
        }
        val command = when (m.optString("t")) {
            "keys" -> {
                supervisor.keys.onKeys(client, m.optString("k"), System.nanoTime(), m.optBoolean("run", false), m.optDouble("speed", Double.NaN))
                return
            }
            "stand" -> UiCommand.Stand
            "center" -> UiCommand.Center
            "sit" -> UiCommand.Sit
            "preset" -> UiCommand.Preset(m.optString("name"))
            "load_sign_reset" -> UiCommand.LoadSignReset
            "start" -> UiCommand.Start
            "stop" -> UiCommand.Stop(m.optString("why").ifEmpty { "Stop was pressed on the page" })
            "torque_off" -> UiCommand.TorqueOff("Torque off was pressed on the page")
            "select" -> UiCommand.Select(m.optString("name"))
            "mount" -> UiCommand.SetMount(m.optInt("front"), m.optInt("left"))
            "check_reset" -> UiCommand.ResetImuCheck
            "rescan" -> {
                com.example.rldog.RobotService.instance?.scanUsb() // reopen any board that isn't open
                UiCommand.Rescan
            }
            "sync_read" -> UiCommand.SyncRead(m.optBoolean("on"))
            "set_middle" -> UiCommand.SetMiddle(m.optInt("id"))
            "nudge" -> UiCommand.Nudge(m.optInt("id"), m.optDouble("deg", 0.0))
            "torque_one" -> UiCommand.TorqueOne(m.optInt("id"), m.optBoolean("on"))
            "servo_setup" -> UiCommand.SetServoSetup(m.optJSONObject("setup")?.toString() ?: return)
            else -> return
        }
        supervisor.post(command)
    }

    private inner class PageSocket(handshake: IHTTPSession) : WebSocket(handshake) {
        override fun onOpen() {
            sockets.add(this)
        }

        override fun onClose(code: WebSocketFrame.CloseCode?, reason: String?, initiatedByRemote: Boolean) {
            sockets.remove(this)
        }

        override fun onMessage(message: WebSocketFrame) = onMessage(this, message.textPayload)

        override fun onPong(pong: WebSocketFrame?) = Unit

        override fun onException(exception: IOException?) {
            sockets.remove(this)
        }
    }

    private companion object {
        const val STATUS_MS = 100L
    }
}
