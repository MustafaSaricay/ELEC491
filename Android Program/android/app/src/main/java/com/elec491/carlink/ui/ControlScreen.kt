package com.elec491.carlink.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.waitForUpOrCancellation
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.FilledTonalButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Slider
import androidx.compose.material3.SnackbarDuration
import androidx.compose.material3.SnackbarHost
import androidx.compose.material3.SnackbarHostState
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LifecycleEventEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.elec491.carlink.LinkState
import com.elec491.carlink.MainViewModel
import com.elec491.carlink.Phase
import com.elec491.carlink.VehicleStatus
import kotlin.math.roundToInt

@Composable
fun ControlScreen(vm: MainViewModel) {
    val link by vm.client.link.collectAsStateWithLifecycle()
    val status by vm.client.status.collectAsStateWithLifecycle()
    val settings by vm.settings.collectAsStateWithLifecycle()
    val drive by vm.drive.collectAsStateWithLifecycle()
    val scan by vm.client.scan.collectAsStateWithLifecycle()
    val snackbar = remember { SnackbarHostState() }

    // Leaving the app must never leave a drive button "held".
    LifecycleEventEffect(Lifecycle.Event.ON_STOP) { vm.releaseControls() }

    LaunchedEffect(Unit) {
        vm.client.events.collect { snackbar.showSnackbar(it.msg, duration = SnackbarDuration.Short) }
    }

    val online = link.phase == Phase.Connected && !link.stale
    val st = status
    val estopped = st?.state == "ESTOP"
    val showManual = settings.manualControls && (st?.manualAllowed ?: false)

    Scaffold(snackbarHost = { SnackbarHost(snackbar) }) { pad ->
        Column(Modifier.padding(pad).padding(horizontal = 16.dp, vertical = 8.dp).fillMaxSize()) {
            StatusBar(link, st, onDisconnect = vm::disconnect)
            st?.fault?.let { Banner(it) }
            if (!online) Banner(if (link.phase == Phase.Connected) "No data from the car" else "Connecting...")
            Spacer(Modifier.height(8.dp))
            Row(Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                if (showManual) {
                    SteeringPanel(drive.steer, online && !estopped, vm::setSteer, Modifier.weight(1f))
                }
                if (link.lidar) {
                    LidarPanel(scan, st?.lidar, Modifier.weight(1.4f))
                }
                TaskPanel(
                    status = st,
                    enabled = online,
                    estopped = estopped,
                    onCommand = vm::command,
                    modifier = Modifier.weight(if (showManual) 1.1f else 1f),
                )
                if (showManual) {
                    PedalPanel(
                        forward = drive.forward,
                        reverse = drive.reverse,
                        speed = settings.speed,
                        enabled = online && !estopped,
                        onForward = vm::setForward,
                        onReverse = vm::setReverse,
                        onSpeed = { vm.updateSettings(settings.copy(speed = it)) },
                        modifier = Modifier.weight(1f),
                    )
                }
            }
        }
    }
}

@Composable
private fun StatusBar(link: LinkState, st: VehicleStatus?, onDisconnect: () -> Unit) {
    Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
        val (dot, text) = when {
            link.phase == Phase.Connected && !link.stale ->
                SafetyColors.ok to "Connected ${link.endpoint}" + (link.rttMs?.let { "  ·  $it ms" } ?: "")
            link.phase == Phase.Connected -> SafetyColors.warn to "Link stale ${link.endpoint}"
            link.phase == Phase.Reconnecting -> SafetyColors.warn to "Reconnecting to ${link.endpoint}..."
            else -> SafetyColors.warn to "Connecting to ${link.endpoint}..."
        }
        Box(Modifier.size(12.dp).clip(CircleShape).background(dot))
        Text(text, Modifier.padding(start = 8.dp), style = MaterialTheme.typography.bodyMedium)
        Spacer(Modifier.weight(1f))
        if (st != null) {
            Text(
                "thr %+.2f  steer %+.2f".format(st.throttle, st.steer),
                style = MaterialTheme.typography.bodySmall,
                modifier = Modifier.padding(end = 12.dp),
            )
            StateChip(st.state)
        }
        TextButton(onDisconnect) { Text("Disconnect") }
    }
}

@Composable
private fun StateChip(state: String) {
    val bg = when (state) {
        "ESTOP" -> SafetyColors.estop
        "IDLE" -> MaterialTheme.colorScheme.surfaceVariant
        else -> MaterialTheme.colorScheme.primary
    }
    val fg = when (state) {
        "ESTOP" -> SafetyColors.onEstop
        "IDLE" -> MaterialTheme.colorScheme.onSurfaceVariant
        else -> MaterialTheme.colorScheme.onPrimary
    }
    Text(
        state,
        Modifier.clip(RoundedCornerShape(8.dp)).background(bg).padding(horizontal = 10.dp, vertical = 4.dp),
        color = fg,
        fontWeight = FontWeight.Bold,
        style = MaterialTheme.typography.labelLarge,
    )
}

@Composable
private fun Banner(text: String) {
    Surface(
        color = MaterialTheme.colorScheme.errorContainer,
        shape = RoundedCornerShape(8.dp),
        modifier = Modifier.fillMaxWidth().padding(top = 6.dp),
    ) {
        Text(
            text,
            Modifier.padding(horizontal = 12.dp, vertical = 6.dp),
            color = MaterialTheme.colorScheme.onErrorContainer,
            style = MaterialTheme.typography.bodyMedium,
        )
    }
}

@Composable
private fun TaskPanel(
    status: VehicleStatus?,
    enabled: Boolean,
    estopped: Boolean,
    onCommand: (String) -> Unit,
    modifier: Modifier,
) {
    Column(modifier.fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(10.dp, Alignment.CenterVertically)) {
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            val tall = Modifier.weight(1f).height(64.dp)
            FilledTonalButton({ onCommand("park") }, tall, enabled = enabled && !estopped) {
                Text("PARK", fontSize = 18.sp, fontWeight = FontWeight.Bold)
            }
            FilledTonalButton({ onCommand("summon") }, tall, enabled = enabled && !estopped) {
                Text("SUMMON", fontSize = 18.sp, fontWeight = FontWeight.Bold)
            }
        }
        if (status != null && !status.autonomyAvailable) {
            Text(
                "Park / summon are not running on the Pi yet",
                style = MaterialTheme.typography.bodySmall,
                textAlign = TextAlign.Center,
                modifier = Modifier.fillMaxWidth(),
            )
        }
        Button({ onCommand("stop") }, Modifier.fillMaxWidth().height(64.dp), enabled = enabled) {
            Text("STOP", fontSize = 20.sp, fontWeight = FontWeight.Bold)
        }
        Button(
            { onCommand("estop") },
            Modifier.fillMaxWidth().height(72.dp),
            enabled = enabled,
            colors = ButtonDefaults.buttonColors(containerColor = SafetyColors.estop, contentColor = SafetyColors.onEstop),
        ) { Text("E-STOP", fontSize = 22.sp, fontWeight = FontWeight.Black) }
        if (estopped) {
            OutlinedButton({ onCommand("reset") }, Modifier.fillMaxWidth(), enabled = enabled) {
                Text("Release e-stop")
            }
        }
    }
}

@Composable
private fun SteeringPanel(steer: Float, enabled: Boolean, onSteer: (Float) -> Unit, modifier: Modifier) {
    Column(modifier.fillMaxHeight(), verticalArrangement = Arrangement.Center, horizontalAlignment = Alignment.CenterHorizontally) {
        Text("STEERING", style = MaterialTheme.typography.titleMedium)
        val pct = (steer * 100).roundToInt()
        Text(
            when {
                pct > 0 -> "Left $pct%"
                pct < 0 -> "Right ${-pct}%"
                else -> "Straight"
            },
            style = MaterialTheme.typography.bodyMedium,
        )
        Spacer(Modifier.height(16.dp))
        // Slider runs left-to-right = -1..+1; the protocol uses + = left, hence the sign flip.
        // Releasing the slider recentres the wheels.
        Slider(
            value = -steer,
            onValueChange = { onSteer(-it) },
            onValueChangeFinished = { onSteer(0f) },
            valueRange = -1f..1f,
            enabled = enabled,
            modifier = Modifier.fillMaxWidth().height(72.dp),
        )
        Row(Modifier.fillMaxWidth()) {
            Text("LEFT", style = MaterialTheme.typography.labelMedium)
            Spacer(Modifier.weight(1f))
            Text("RIGHT", style = MaterialTheme.typography.labelMedium)
        }
    }
}

@Composable
private fun PedalPanel(
    forward: Boolean,
    reverse: Boolean,
    speed: Float,
    enabled: Boolean,
    onForward: (Boolean) -> Unit,
    onReverse: (Boolean) -> Unit,
    onSpeed: (Float) -> Unit,
    modifier: Modifier,
) {
    Column(modifier.fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        HoldButton("FORWARD", forward, enabled, onForward, Modifier.weight(1f).fillMaxWidth())
        HoldButton("REVERSE", reverse, enabled, onReverse, Modifier.weight(1f).fillMaxWidth())
        var local by remember { mutableFloatStateOf(speed) }
        Text("Speed ${(local * 100).roundToInt()}% of the car's manual limit", style = MaterialTheme.typography.bodySmall)
        Slider(
            value = local,
            onValueChange = { local = it },
            onValueChangeFinished = { onSpeed(local) },
            valueRange = 0.1f..1f,
        )
    }
}

/** Active only while a finger is on it. Lifting, sliding off or the app pausing releases it. */
@Composable
private fun HoldButton(
    label: String,
    pressed: Boolean,
    enabled: Boolean,
    onPressedChange: (Boolean) -> Unit,
    modifier: Modifier,
) {
    val onChange by rememberUpdatedState(onPressedChange)
    val scheme = MaterialTheme.colorScheme
    val bg = when {
        !enabled -> scheme.surfaceVariant.copy(alpha = 0.5f)
        pressed -> scheme.primary
        else -> scheme.secondaryContainer
    }
    val fg = when {
        !enabled -> scheme.onSurfaceVariant.copy(alpha = 0.5f)
        pressed -> scheme.onPrimary
        else -> scheme.onSecondaryContainer
    }
    Box(
        modifier
            .clip(RoundedCornerShape(16.dp))
            .background(bg)
            .pointerInput(enabled) {
                if (!enabled) return@pointerInput
                awaitEachGesture {
                    awaitFirstDown()
                    onChange(true)
                    try {
                        waitForUpOrCancellation()
                    } finally {
                        onChange(false)
                    }
                }
            },
        contentAlignment = Alignment.Center,
    ) {
        Text(label, color = fg, fontSize = 22.sp, fontWeight = FontWeight.Bold)
    }
    if (!enabled && pressed) LaunchedEffect(Unit) { onChange(false) }
}
