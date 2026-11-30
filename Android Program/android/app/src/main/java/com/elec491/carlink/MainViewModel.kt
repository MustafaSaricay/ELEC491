package com.elec491.carlink

import android.app.Application
import android.content.Context
import androidx.core.content.edit
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch

data class Settings(
    val host: String = "10.42.0.1",
    val port: Int = 8770,
    val token: String = "",
    /** Manual steering / forward / reverse. Off in the final build: park and summon only. */
    val manualControls: Boolean = true,
    /** Fraction of the vehicle's manual throttle cap used by FORWARD / REVERSE. */
    val speed: Float = 0.5f,
)

/** Manual driving input, as held on screen right now. */
data class DriveInput(val forward: Boolean = false, val reverse: Boolean = false, val steer: Float = 0f) {
    val idle get() = !forward && !reverse && steer == 0f
}

class MainViewModel(app: Application) : AndroidViewModel(app) {

    private val prefs = app.getSharedPreferences("carlink", Context.MODE_PRIVATE)

    private val _settings = MutableStateFlow(
        Settings(
            host = prefs.getString("host", null) ?: Settings().host,
            port = prefs.getInt("port", Settings().port),
            token = prefs.getString("token", null) ?: "",
            manualControls = prefs.getBoolean("manual", true),
            speed = prefs.getFloat("speed", Settings().speed),
        )
    )
    val settings: StateFlow<Settings> = _settings.asStateFlow()

    private val _drive = MutableStateFlow(DriveInput())
    val drive: StateFlow<DriveInput> = _drive.asStateFlow()

    val client = CarLinkClient(app, viewModelScope)

    init {
        viewModelScope.launch { driveLoop() }
    }

    fun updateSettings(s: Settings) {
        _settings.value = s
        prefs.edit {
            putString("host", s.host.trim())
            putInt("port", s.port)
            putString("token", s.token)
            putBoolean("manual", s.manualControls)
            putFloat("speed", s.speed)
        }
    }

    fun connect() {
        val s = _settings.value
        client.connect(s.host, s.port, s.token)
    }

    fun disconnect() {
        releaseControls()
        client.disconnect()
    }

    fun setForward(on: Boolean) { _drive.value = _drive.value.copy(forward = on) }
    fun setReverse(on: Boolean) { _drive.value = _drive.value.copy(reverse = on) }

    /** steer in [-1, 1], + = left. */
    fun setSteer(v: Float) { _drive.value = _drive.value.copy(steer = v.coerceIn(-1f, 1f)) }

    fun releaseControls() { _drive.value = DriveInput() }

    fun command(cmd: String) {
        if (cmd == "stop" || cmd == "estop") releaseControls()
        client.send(Protocol.command(cmd))
    }

    /**
     * Streams manual input at 20 Hz while something is held, then sends one final
     * zero. The Pi zeroes the throttle by itself if these messages stop (drive_timeout_s).
     */
    private suspend fun driveLoop() {
        var wasActive = false
        while (true) {
            val d = _drive.value
            val s = _settings.value
            val active = s.manualControls && !d.idle && client.link.value.phase == Phase.Connected
            if (active) {
                val dir = (if (d.forward) 1f else 0f) - (if (d.reverse) 1f else 0f)
                client.send(Protocol.drive(dir * s.speed, d.steer))
            } else if (wasActive) {
                client.send(Protocol.drive(0f, 0f))
            }
            wasActive = active
            delay(DRIVE_PERIOD_MS)
        }
    }

    override fun onCleared() {
        client.disconnect()
    }

    companion object {
        const val DRIVE_PERIOD_MS = 50L
    }
}
