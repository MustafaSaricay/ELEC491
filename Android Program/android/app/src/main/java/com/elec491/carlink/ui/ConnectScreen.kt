package com.elec491.carlink.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.elec491.carlink.MainViewModel

@Composable
fun ConnectScreen(vm: MainViewModel) {
    val saved by vm.settings.collectAsStateWithLifecycle()
    val link by vm.client.link.collectAsStateWithLifecycle()
    var host by remember { mutableStateOf(saved.host) }
    var port by remember { mutableStateOf(saved.port.toString()) }
    var token by remember { mutableStateOf(saved.token) }
    var manual by remember { mutableStateOf(saved.manualControls) }
    var showToken by remember { mutableStateOf(false) }
    val portNum = port.toIntOrNull()?.takeIf { it in 1..65535 }
    val canConnect = host.isNotBlank() && portNum != null && token.isNotBlank()

    Surface(Modifier.fillMaxSize()) {
        Box(Modifier.safeDrawingPadding().imePadding(), contentAlignment = Alignment.TopCenter) {
            Column(
                Modifier.widthIn(max = 520.dp).fillMaxWidth().verticalScroll(rememberScrollState()).padding(24.dp),
                verticalArrangement = Arrangement.spacedBy(12.dp),
            ) {
                Text("CarLink", style = MaterialTheme.typography.headlineMedium)
                Text(
                    "Connect to the car's Raspberry Pi. The phone must be on the same Wi-Fi " +
                        "(or on the Pi's hotspot). The token is printed when the Pi server starts.",
                    style = MaterialTheme.typography.bodyMedium,
                )
                Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                    OutlinedTextField(
                        host, { host = it }, Modifier.weight(3f), singleLine = true,
                        label = { Text("Pi address") },
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri),
                    )
                    OutlinedTextField(
                        port, { port = it.filter(Char::isDigit).take(5) }, Modifier.weight(1f), singleLine = true,
                        label = { Text("Port") }, isError = portNum == null,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    )
                }
                OutlinedTextField(
                    token, { token = it.trim() }, Modifier.fillMaxWidth(), singleLine = true,
                    label = { Text("Token") },
                    visualTransformation = if (showToken) VisualTransformation.None else PasswordVisualTransformation(),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Password),
                    trailingIcon = { TextButton({ showToken = !showToken }) { Text(if (showToken) "Hide" else "Show") } },
                )
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Column(Modifier.weight(1f)) {
                        Text("Manual driving controls", style = MaterialTheme.typography.titleSmall)
                        Text(
                            "Steering and forward/reverse for testing. Turn off for park & summon only.",
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                    Switch(manual, { manual = it })
                }
                link.error?.let {
                    Text(it, color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodyMedium)
                }
                Button(
                    onClick = {
                        vm.updateSettings(
                            saved.copy(host = host.trim(), port = portNum!!, token = token, manualControls = manual)
                        )
                        vm.connect()
                    },
                    enabled = canConnect,
                    modifier = Modifier.fillMaxWidth(),
                ) { Text("Connect") }
            }
        }
    }
}
