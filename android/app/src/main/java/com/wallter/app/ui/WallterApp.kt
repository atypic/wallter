@file:OptIn(ExperimentalMaterial3Api::class)
package com.wallter.app.ui

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.interaction.MutableInteractionSource
import androidx.compose.foundation.interaction.collectIsPressedAsState
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.selection.toggleable
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.SnackbarHost
import androidx.compose.material3.SnackbarHostState
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.pulltorefresh.PullToRefreshBox
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.core.content.ContextCompat
import androidx.lifecycle.viewmodel.compose.viewModel
import com.wallter.app.BuildConfig
import com.wallter.app.MainViewModel
import com.wallter.app.FirmwareAsset
import com.wallter.app.ble.WallterBleClient.DeviceSettings

@Composable
fun WallterRoot(viewModel: MainViewModel = viewModel()) {
    val context = LocalContext.current

    // Ensure the BLE client is created and its flows are collected before scanning.
    LaunchedEffect(Unit) {
        viewModel.ensureClientWithContext(context)
    }

    val permissionsLauncher = rememberLauncherForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) { grants ->
        viewModel.onPermissionsResult(grants)
    }

    LaunchedEffect(Unit) {
        val perms = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(
                Manifest.permission.BLUETOOTH_SCAN,
                Manifest.permission.BLUETOOTH_CONNECT,
            )
        } else {
            arrayOf(
                Manifest.permission.ACCESS_FINE_LOCATION,
            )
        }
        permissionsLauncher.launch(perms)
    }

    WallterApp(viewModel = viewModel)
}

private enum class Mode { Control, Maintenance }

@Composable
fun WallterApp(viewModel: MainViewModel) {
    val context = LocalContext.current

    val ui by viewModel.uiState.collectAsState()
    var mode by remember { mutableStateOf(Mode.Control) }
    var showLogs by remember { mutableStateOf(false) }
    val snackbarHostState = remember { SnackbarHostState() }

    // Show snackbar when settings save result changes.
    LaunchedEffect(ui.settingsSaveResult) {
        val msg = ui.settingsSaveResult ?: return@LaunchedEffect
        snackbarHostState.showSnackbar(msg)
        viewModel.clearSettingsSaveResult()
    }

    var pendingLogText by remember { mutableStateOf<String?>(null) }
    val saveLogLauncher = rememberLauncherForActivityResult(
        ActivityResultContracts.CreateDocument("text/plain")
    ) { uri ->
        val text = pendingLogText
        pendingLogText = null
        if (uri != null && text != null) {
            try {
                context.contentResolver.openOutputStream(uri)?.use {
                    it.write(text.toByteArray(Charsets.UTF_8))
                }
            } catch (_: Exception) {
            }
        }
    }

    LaunchedEffect(mode) {
        if (mode == Mode.Maintenance && ui.availableFirmwares.isEmpty() && !ui.isLoadingFirmwares) {
            viewModel.refreshAvailableFirmwares()
        }
    }

    // Local file picking is intentionally removed in favor of listing public GitHub releases.

    if (showLogs) {
        LogScreen(
            logText = ui.logText,
            isStreaming = ui.isStreamingLog,
            onBack = {
                viewModel.stopLiveLog()
                showLogs = false
            },
        )
        return
    }

    Scaffold(
        snackbarHost = { SnackbarHost(snackbarHostState) },
    ) { padding ->
        PullToRefreshBox(
            isRefreshing = ui.isLoadingFirmwares,
            onRefresh = { viewModel.refreshAvailableFirmwares() },
            modifier = Modifier
                .fillMaxSize()
                .padding(padding),
        ) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(16.dp)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(12.dp)
            ) {
            Text("Wallter", style = MaterialTheme.typography.headlineSmall)

            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                if (mode == Mode.Control) {
                    Button(onClick = { mode = Mode.Control }) { Text("Control") }
                    OutlinedButton(onClick = { mode = Mode.Maintenance }) { Text("Maintenance") }
                } else {
                    OutlinedButton(onClick = { mode = Mode.Control }) { Text("Control") }
                    Button(onClick = { mode = Mode.Maintenance }) { Text("Maintenance") }
                }
            }

            ConnectionSection(
                isScanning = ui.isScanning,
                isConnected = ui.isConnected,
                connectedName = ui.connectedDeviceName,
                scanCount = ui.scanResults.size,
                onScanToggle = { viewModel.toggleScan() },
                onDisconnect = { viewModel.disconnect() },
                onConnectFirst = { viewModel.connectFirstResult() },
            )

            if (mode == Mode.Control) {
                ControlSection(
                    enabled = true,
                    angleDeg = ui.currentAngleDeg,
                    targetDeg = ui.targetAngleDeg,
                    onUp = { viewModel.sendAngleUp() },
                    onDown = { viewModel.sendAngleDown() },
                )
            } else {
                MaintenanceSection(
                    enabled = ui.isConnected,
                    selectedUrl = ui.firmwareUrl,
                    availableFirmwares = ui.availableFirmwares,
                    isLoadingFirmwares = ui.isLoadingFirmwares,
                    progress = ui.otaProgress,
                    statusText = ui.otaStatusText,
                    otaError = ui.lastError,
                    deviceFirmwareVersion = ui.deviceFirmwareVersion,
                    onSelectFirmware = { asset -> viewModel.setFirmwareFromUrl(asset.name, asset.downloadUrl) },
                    onStartOta = { viewModel.startOta(context) },
                    onReboot = { viewModel.reboot() },
                )

                if (ui.isConnected) {
                    Spacer(modifier = Modifier.height(8.dp))

                    LevelActuatorsSection(
                        onStop = { viewModel.sendStop() },
                        onLevel = { viewModel.sendLevelActuators() },
                        onJog = { out -> viewModel.sendJog(out) },
                    )

                    Spacer(modifier = Modifier.height(8.dp))

                    DeviceSettingsSection(
                        settings = ui.deviceSettings,
                        deviceName = ui.deviceName,
                        onRefresh = { viewModel.refreshDeviceSettings() },
                        onSave = viewModel::saveDeviceSettings,
                        onSaveName = { viewModel.saveDeviceName(it) },
                    )

                    Spacer(modifier = Modifier.height(8.dp))

                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        OutlinedButton(onClick = {
                            viewModel.startLiveLog()
                            showLogs = true
                        }) {
                            Text("Live logs")
                        }

                        OutlinedButton(onClick = {
                            viewModel.downloadLog { text ->
                                if (text != null) {
                                    pendingLogText = text
                                    saveLogLauncher.launch("wallter-log.txt")
                                }
                            }
                        }) {
                            Text("Download log")
                        }
                    }
                }
            }

            if (!ui.permissionsGranted) {
                Text(
                    "Bluetooth permissions not granted. The app can’t scan/connect.",
                    color = MaterialTheme.colorScheme.error,
                )
            }

            if (ui.lastError != null) {
                Text(ui.lastError!!, color = MaterialTheme.colorScheme.error)
            }
        }
        }
    }
}

@Composable
private fun LogScreen(
    logText: String,
    isStreaming: Boolean,
    onBack: () -> Unit,
) {
    val scrollState = rememberScrollState()
    LaunchedEffect(logText) {
        scrollState.animateScrollTo(scrollState.maxValue)
    }
    Scaffold { padding ->
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(padding)
                .padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                OutlinedButton(onClick = onBack) { Text("Back") }
                Text(
                    if (isStreaming) "Live logs (streaming)" else "Live logs",
                    style = MaterialTheme.typography.titleMedium,
                )
            }

            Text(
                text = if (logText.isEmpty()) "Waiting for log data…" else logText,
                style = MaterialTheme.typography.bodySmall,
                fontFamily = FontFamily.Monospace,
                modifier = Modifier
                    .fillMaxSize()
                    .verticalScroll(scrollState),
            )
        }
    }
}

@Composable
private fun ConnectionSection(
    isScanning: Boolean,
    isConnected: Boolean,
    connectedName: String?,
    scanCount: Int,
    onScanToggle: () -> Unit,
    onDisconnect: () -> Unit,
    onConnectFirst: () -> Unit,
) {
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text("Connection", style = MaterialTheme.typography.titleMedium)
        Text(
            when {
                isConnected -> "Connected: ${connectedName ?: "(unknown)"}"
                isScanning -> "Scanning… (${scanCount} found)"
                else -> "Disconnected"
            }
        )

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedButton(onClick = onScanToggle) {
                Text(if (isScanning) "Stop scan" else "Scan")
            }
            Button(onClick = onConnectFirst, enabled = !isConnected && scanCount > 0) {
                Text("Connect")
            }
            OutlinedButton(onClick = onDisconnect, enabled = isConnected) {
                Text("Disconnect")
            }
        }
    }
}

@Composable
private fun ControlSection(
    enabled: Boolean,
    angleDeg: Float?,
    targetDeg: Float?,
    onUp: () -> Unit,
    onDown: () -> Unit,
) {
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Column(
            modifier = Modifier.fillMaxWidth(),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            Text("Current angle", style = MaterialTheme.typography.titleMedium)
            Text(
                text = angleDeg?.let { "${it.toInt()}°" } ?: "—",
                style = MaterialTheme.typography.displayLarge,
                fontWeight = FontWeight.Bold,
            )
            Text("Target: ${targetDeg?.let { "${it.toInt()}°" } ?: "—"}")
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = onUp, enabled = enabled, modifier = Modifier.weight(1f)) {
                Text("▲")
            }
            Button(onClick = onDown, enabled = enabled, modifier = Modifier.weight(1f)) {
                Text("▼")
            }
        }

        Spacer(modifier = Modifier.height(24.dp))
        Column(
            modifier = Modifier.fillMaxWidth(),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            Text("brush", style = MaterialTheme.typography.displayMedium, fontWeight = FontWeight.Bold)
            Text("the", style = MaterialTheme.typography.displayMedium, fontWeight = FontWeight.Bold)
            Text("board", style = MaterialTheme.typography.displayMedium, fontWeight = FontWeight.Bold)
        }
    }
}

@Composable
private fun MaintenanceSection(
    enabled: Boolean,
    selectedUrl: String?,
    availableFirmwares: List<FirmwareAsset>,
    isLoadingFirmwares: Boolean,
    progress: Float,
    statusText: String,
    otaError: String?,
    deviceFirmwareVersion: String?,
    onSelectFirmware: (FirmwareAsset) -> Unit,
    onStartOta: () -> Unit,
    onReboot: () -> Unit,
) {
    val isOtaRunning = statusText in listOf("Preparing…", "Downloading…", "Sending to device…", "Verifying…")
    var showConfirmDialog by remember { mutableStateOf(false) }

    if (showConfirmDialog) {
        AlertDialog(
            onDismissRequest = { showConfirmDialog = false },
            title = { Text("Start firmware update?") },
            text = {
                Text("The device will be unavailable during the update. " +
                     "Do not disconnect or power off until it completes.")
            },
            confirmButton = {
                Button(onClick = {
                    showConfirmDialog = false
                    onStartOta()
                }) { Text("Update") }
            },
            dismissButton = {
                OutlinedButton(onClick = { showConfirmDialog = false }) {
                    Text("Cancel")
                }
            },
        )
    }

    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text("Firmware Update", style = MaterialTheme.typography.titleMedium)

        if (deviceFirmwareVersion != null) {
            Text(
                "Device: $deviceFirmwareVersion",
                style = MaterialTheme.typography.bodyMedium,
                fontWeight = FontWeight.SemiBold,
            )
        }

        // --- Firmware list ---
        Text(
            if (availableFirmwares.isEmpty()) {
                if (isLoadingFirmwares) "Loading firmwares…" else "No firmwares loaded"
            } else {
                "Select firmware:"
            },
            style = MaterialTheme.typography.bodyMedium,
        )

        for (asset in availableFirmwares) {
            val isSelected = asset.downloadUrl == selectedUrl
            OutlinedButton(
                onClick = { onSelectFirmware(asset) },
                enabled = !isOtaRunning,
                modifier = Modifier.fillMaxWidth(),
                border = BorderStroke(
                    width = if (isSelected) 2.dp else 1.dp,
                    color = if (isSelected) MaterialTheme.colorScheme.primary
                            else MaterialTheme.colorScheme.outline,
                ),
                colors = if (isSelected) ButtonDefaults.outlinedButtonColors(
                    containerColor = MaterialTheme.colorScheme.primaryContainer,
                ) else ButtonDefaults.outlinedButtonColors(),
            ) {
                val sizeKb = (asset.sizeBytes / 1024L).toInt()
                val label = buildString {
                    if (asset.releaseName != null) append("${asset.releaseName} — ")
                    append("${asset.name} (${sizeKb} KB)")
                }
                Text(label)
            }
        }

        // --- OTA controls ---
        Button(
            onClick = { showConfirmDialog = true },
            enabled = enabled && selectedUrl != null && !isOtaRunning,
            modifier = Modifier.fillMaxWidth(),
        ) { Text(if (isOtaRunning) statusText else "Start OTA") }

        if (isOtaRunning || progress > 0f) {
            LinearProgressIndicator(
                progress = { progress },
                modifier = Modifier.fillMaxWidth().height(6.dp),
            )
            Text(
                "${statusText} — ${(progress * 100).toInt()}%",
                style = MaterialTheme.typography.bodySmall,
            )
        } else if (statusText != "Idle") {
            Text(
                statusText,
                style = MaterialTheme.typography.bodySmall,
                color = if (statusText == "Error") MaterialTheme.colorScheme.error
                        else MaterialTheme.colorScheme.onSurface,
            )
        }

        if (otaError != null) {
            Text(
                otaError,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.error,
            )
        }

        if (statusText == "Done! Reboot to activate.") {
            Button(
                onClick = onReboot,
                enabled = enabled,
                modifier = Modifier.fillMaxWidth(),
            ) { Text("Reboot device") }
        }

        Spacer(modifier = Modifier.height(8.dp))
        Text("About", style = MaterialTheme.typography.titleMedium)
        Text("Wallter ${BuildConfig.VERSION_NAME} (${BuildConfig.VERSION_CODE})")

        OutlinedButton(onClick = onReboot, enabled = enabled) { Text("Reboot") }
    }
}

@Composable
private fun HoldToDriveButton(
    label: String,
    onTick: () -> Unit,
    onRelease: () -> Unit,
) {
    val source = remember { MutableInteractionSource() }
    val pressed by source.collectIsPressedAsState()
    var wasPressed by remember { mutableStateOf(false) }

    // Repeat the command while held (the device stops by itself if these stop
    // arriving), and send an explicit stop on release.
    LaunchedEffect(pressed) {
        if (pressed) {
            wasPressed = true
            while (true) {
                onTick()
                kotlinx.coroutines.delay(150)
            }
        } else if (wasPressed) {
            wasPressed = false
            onRelease()
        }
    }

    OutlinedButton(onClick = {}, interactionSource = source) { Text(label) }
}

@Composable
private fun LevelActuatorsSection(
    onStop: () -> Unit,
    onLevel: () -> Unit,
    onJog: (Boolean) -> Unit,
) {
    var confirmLevel by remember { mutableStateOf(false) }

    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text("Actuators", style = MaterialTheme.typography.titleMedium)
        Text(
            "Levelling drives every actuator to the end stop chosen under Levelling direction, then moves the wall to the minimum angle.",
            style = MaterialTheme.typography.bodySmall,
        )
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(
                onClick = onStop,
                colors = ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.error),
            ) { Text("Stop") }
            OutlinedButton(onClick = { confirmLevel = true }) { Text("Level actuators") }
        }
        Text("Manual drive", style = MaterialTheme.typography.titleSmall)
        Text(
            "Hold to drive all actuators together. Encoder feedback and the angle limits are ignored, so nothing keeps the actuators level or stops them before their end stops. Release to stop.",
            style = MaterialTheme.typography.bodySmall,
        )
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            HoldToDriveButton(label = "Hold: drive out", onTick = { onJog(true) }, onRelease = onStop)
            HoldToDriveButton(label = "Hold: drive in", onTick = { onJog(false) }, onRelease = onStop)
        }
    }

    if (confirmLevel) {
        AlertDialog(
            onDismissRequest = { confirmLevel = false },
            title = { Text("Level actuators?") },
            text = { Text("The wall will travel all the way to its end stop and then to the minimum angle. Make sure nothing is in the way.") },
            confirmButton = {
                Button(onClick = { confirmLevel = false; onLevel() }) { Text("Level") }
            },
            dismissButton = {
                OutlinedButton(onClick = { confirmLevel = false }) { Text("Cancel") }
            },
        )
    }
}

@Composable
private fun DeviceSettingsSection(
    settings: DeviceSettings?,
    deviceName: String?,
    onRefresh: () -> Unit,
    onSave: (DeviceSettings) -> Unit,
    onSaveName: (String) -> Unit,
) {
    var minAngle by remember(settings) { mutableStateOf(settings?.minAngleDeg?.toString() ?: "") }
    var maxAngle by remember(settings) { mutableStateOf(settings?.maxAngleDeg?.toString() ?: "") }
    var offsetDeg by remember(settings) {
        mutableStateOf(settings?.angleOffsetTenths?.let { String.format(java.util.Locale.US, "%.1f", it / 10f) } ?: "")
    }
    var extendSpeed by remember(settings) { mutableStateOf(settings?.maxExtendSpeed?.toString() ?: "0") }
    var retractSpeed by remember(settings) { mutableStateOf(settings?.maxRetractSpeed?.toString() ?: "0") }
    var minSpeed by remember(settings) { mutableStateOf(settings?.minSpeed?.toString() ?: "0") }
    var runBootSelfTest by remember(settings) { mutableStateOf(settings?.runBootSelfTest ?: false) }
    var homeRetracted by remember(settings) { mutableStateOf(settings?.homeRetracted ?: false) }
    var homeOnStartup by remember(settings) { mutableStateOf(settings?.homeOnStartup ?: false) }
    var ignoreMotorFeedback by remember(settings) { mutableStateOf(settings?.ignoreMotorFeedback ?: false) }
    var confirmIgnoreFeedback by remember { mutableStateOf(false) }
    var nameField by remember(deviceName) { mutableStateOf(deviceName ?: "") }

    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text("Device Settings", style = MaterialTheme.typography.titleMedium)

        if (settings == null) {
            Text("Loading…", style = MaterialTheme.typography.bodySmall)
            OutlinedButton(onClick = onRefresh) {
                Text("Read from device")
            }
        } else {
            OutlinedTextField(
                value = nameField,
                onValueChange = { if (it.length <= 20) nameField = it },
                label = { Text("Device name") },
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = minAngle,
                onValueChange = { minAngle = it },
                label = { Text("Min angle (°)") },
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = maxAngle,
                onValueChange = { maxAngle = it },
                label = { Text("Max angle (°)") },
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = offsetDeg,
                onValueChange = { offsetDeg = it },
                label = { Text("Angle offset (°)") },
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = extendSpeed,
                onValueChange = { extendSpeed = it },
                label = { Text("Max extend speed") },
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = retractSpeed,
                onValueChange = { retractSpeed = it },
                label = { Text("Max retract speed") },
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = minSpeed,
                onValueChange = { minSpeed = it },
                label = { Text("Min speed") },
                modifier = Modifier.fillMaxWidth(),
            )
            if (settings.runBootSelfTest != null) {
                Row(
                    modifier = Modifier.fillMaxWidth().toggleable(
                        value = runBootSelfTest,
                        role = Role.Switch,
                        onValueChange = { runBootSelfTest = it },
                    ),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column {
                        Text("Run self-test on boot")
                        Text("Applies on next boot after saving", style = MaterialTheme.typography.bodySmall)
                    }
                    Switch(checked = runBootSelfTest, onCheckedChange = null)
                }
            }
            if (settings.homeOnStartup != null) {
                Row(
                    modifier = Modifier.fillMaxWidth().toggleable(
                        value = homeOnStartup,
                        role = Role.Switch,
                        onValueChange = { homeOnStartup = it },
                    ),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text("Level actuators on startup")
                        Text("Off: the wall starts where it is, without moving, and levels its actuators only when asked. Applies on next boot after saving.", style = MaterialTheme.typography.bodySmall)
                    }
                    Switch(checked = homeOnStartup, onCheckedChange = null)
                }
            }
            if (settings.homeRetracted != null) {
                Column {
                    Text("Levelling direction")
                    Text("The end of travel the actuators are driven to when levelling. Applies from the next levelling.", style = MaterialTheme.typography.bodySmall)
                    listOf(false to "Fully extended (default)", true to "Fully retracted").forEach { (value, label) ->
                        Row(
                            modifier = Modifier.fillMaxWidth().selectable(
                                selected = homeRetracted == value,
                                role = Role.RadioButton,
                                onClick = { homeRetracted = value },
                            ),
                            verticalAlignment = Alignment.CenterVertically,
                        ) {
                            RadioButton(selected = homeRetracted == value, onClick = null)
                            Text(label, modifier = Modifier.padding(start = 8.dp))
                        }
                    }
                }
            }
            if (settings.ignoreMotorFeedback != null) {
                Row(
                    modifier = Modifier.fillMaxWidth().toggleable(
                        value = ignoreMotorFeedback,
                        role = Role.Switch,
                        // Turning it on needs confirmation; turning it off does not.
                        onValueChange = { if (it) confirmIgnoreFeedback = true else ignoreMotorFeedback = false },
                    ),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text("DANGER: Ignore motor feedback", color = MaterialTheme.colorScheme.error)
                        Text(
                            "Motors run without encoder synchronisation. Only the angle measurement is used, so the motors can drift apart and twist the wall.",
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                    Switch(checked = ignoreMotorFeedback, onCheckedChange = null)
                }
            }
            if (confirmIgnoreFeedback) {
                AlertDialog(
                    onDismissRequest = { confirmIgnoreFeedback = false },
                    title = { Text("DANGER: Ignore motor feedback?") },
                    text = {
                        Text("The motors will no longer be kept level with each other. If one runs faster, the wall can twist and be damaged. Only use this when the encoders are faulty and you can watch the wall move.")
                    },
                    confirmButton = {
                        Button(
                            onClick = { ignoreMotorFeedback = true; confirmIgnoreFeedback = false },
                            colors = ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.error),
                        ) { Text("Ignore feedback") }
                    },
                    dismissButton = {
                        OutlinedButton(onClick = { confirmIgnoreFeedback = false }) { Text("Cancel") }
                    },
                )
            }

            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(
                    onClick = {
                        val min = minAngle.toIntOrNull() ?: return@Button
                        val max = maxAngle.toIntOrNull() ?: return@Button
                        val ofs = offsetDeg.replace(',', '.').toFloatOrNull() ?: return@Button
                        val ext = extendSpeed.toIntOrNull() ?: return@Button
                        val ret = retractSpeed.toIntOrNull() ?: return@Button
                        val msp = minSpeed.toIntOrNull() ?: return@Button
                        onSave(settings.copy(
                            minAngleDeg = min,
                            maxAngleDeg = max,
                            angleOffsetTenths = (ofs * 10f).toInt(),
                            maxExtendSpeed = ext,
                            maxRetractSpeed = ret,
                            minSpeed = msp,
                            runBootSelfTest = settings.runBootSelfTest?.let { runBootSelfTest },
                            homeRetracted = settings.homeRetracted?.let { homeRetracted },
                            ignoreMotorFeedback = settings.ignoreMotorFeedback?.let { ignoreMotorFeedback },
                            homeOnStartup = settings.homeOnStartup?.let { homeOnStartup },
                        ))
                        if (nameField.isNotBlank() && nameField != deviceName) {
                            onSaveName(nameField)
                        }
                    },
                ) {
                    Text("Save to device")
                }
                OutlinedButton(onClick = onRefresh) {
                    Text("Refresh")
                }
            }
        }
    }
}
