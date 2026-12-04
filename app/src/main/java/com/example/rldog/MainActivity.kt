package com.example.rldog

import android.Manifest
import android.content.Intent
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import com.example.rldog.control.Status
import com.example.rldog.control.UiCommand
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext
import java.net.Inet4Address
import java.net.NetworkInterface

/** The phone shows the state, the page's address, STOP and Torque off. The dog is driven from the page. The screen may sleep. */
class MainActivity : ComponentActivity() {
    private val askNotifications = registerForActivityResult(ActivityResultContracts.RequestPermission()) {}

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) askNotifications.launch(Manifest.permission.POST_NOTIFICATIONS)
        ContextCompat.startForegroundService(this, Intent(this, RobotService::class.java))
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                Surface(Modifier.fillMaxSize()) {
                    RobotScreen(
                        onStop = { RobotService.instance?.supervisor?.post(UiCommand.Stop("STOP was pressed on the phone")) },
                        onTorqueOff = { RobotService.instance?.supervisor?.post(UiCommand.TorqueOff("Torque off was pressed on the phone")) },
                        onQuit = {
                            stopService(Intent(this, RobotService::class.java))
                            finishAndRemoveTask()
                        },
                    )
                }
            }
        }
    }

    // A board was plugged in while the app was open.
    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        RobotService.instance?.scanUsb()
    }
}

@Composable
fun RobotScreen(onStop: () -> Unit, onTorqueOff: () -> Unit, onQuit: () -> Unit) {
    var status by remember { mutableStateOf<Status?>(null) }
    var startError by remember { mutableStateOf<String?>(null) }
    var usb by remember { mutableStateOf("") }
    var addresses by remember { mutableStateOf(emptyList<String>()) }
    LaunchedEffect(Unit) {
        while (true) {
            val service = RobotService.instance
            status = service?.supervisor?.status
            startError = service?.startError
            usb = service?.usbStatus.orEmpty()
            delay(250)
        }
    }
    LaunchedEffect(Unit) {
        while (true) {
            addresses = withContext(Dispatchers.IO) { wifiAddresses() }
            delay(5000)
        }
    }
    Column(
        Modifier.fillMaxSize().padding(16.dp).verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Text("RL dog", style = MaterialTheme.typography.headlineSmall)
        startError?.let { Text("Couldn't start: $it", color = MaterialTheme.colorScheme.error) }
        Text("Open the page from your computer", fontWeight = FontWeight.Bold)
        addresses.forEach { Text("http://$it:${RobotService.PORT}", fontSize = 22.sp, fontWeight = FontWeight.Bold) }
        Text("or: adb forward tcp:${RobotService.PORT} tcp:${RobotService.PORT}, then http://localhost:${RobotService.PORT}")
        val s = status
        Text(s?.doing ?: "Starting…", fontSize = 20.sp, fontWeight = FontWeight.Bold)
        if (!s?.stopReason.isNullOrEmpty()) Text("Why it stopped: ${s.stopReason}")
        if (s != null) {
            Text("Policy: ${s.selected} · golden test ${s.policies.firstOrNull { it.selected }?.golden ?: "–"}")
            Text("Loop: %.1f ticks/s, %d late".format(s.loopHz, s.late))
            Text("Servos found: ${12 - s.missing.size} of 12 · $usb")
        }
        Button(
            onClick = onStop,
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828), contentColor = Color.White),
            modifier = Modifier.fillMaxWidth().height(88.dp),
        ) { Text("STOP", fontSize = 30.sp, fontWeight = FontWeight.Bold) }
        Button(onClick = onTorqueOff, modifier = Modifier.fillMaxWidth().height(56.dp)) { Text("Torque off", fontSize = 18.sp) }
        OutlinedButton(onClick = onQuit, modifier = Modifier.fillMaxWidth()) { Text("Quit") }
    }
}

private fun wifiAddresses(): List<String> = try {
    NetworkInterface.getNetworkInterfaces().toList()
        .filter { it.isUp && !it.isLoopback }
        .flatMap { it.inetAddresses.toList() }
        .filterIsInstance<Inet4Address>()
        .mapNotNull { it.hostAddress }
} catch (_: Exception) {
    emptyList()
}
