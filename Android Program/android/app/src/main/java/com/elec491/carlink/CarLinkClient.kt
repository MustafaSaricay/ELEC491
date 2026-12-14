package com.elec491.carlink

import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.os.Build
import android.os.SystemClock
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import okhttp3.Dns
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

enum class Phase { Disconnected, Connecting, Connected, Reconnecting }

data class LinkState(
    val phase: Phase = Phase.Disconnected,
    val endpoint: String = "",
    val rttMs: Long? = null,
    /** No message from the Pi for a while although the socket is still open. */
    val stale: Boolean = false,
    /** Why the last connection ended (shown on the connect screen). */
    val error: String? = null,
    /** The Pi streams LiDAR scans. */
    val lidar: Boolean = false,
)

/**
 * WebSocket link to the Pi.
 *
 * - Sends `hello` with the token, waits for `welcome`.
 * - Sends a heartbeat every [HEARTBEAT_MS]; the Pi stops the car if they stop arriving.
 * - Measures round-trip time from the heartbeat acknowledgements.
 * - Reconnects automatically after a drop, but only once a connection has succeeded
 *   (a wrong address or token is reported instead of retried forever).
 */
class CarLinkClient(private val context: Context, private val scope: CoroutineScope) {

    private val _link = MutableStateFlow(LinkState())
    val link: StateFlow<LinkState> = _link.asStateFlow()

    private val _status = MutableStateFlow<VehicleStatus?>(null)
    val status: StateFlow<VehicleStatus?> = _status.asStateFlow()

    private val _scan = MutableStateFlow<LidarScan?>(null)
    val scan: StateFlow<LidarScan?> = _scan.asStateFlow()

    val events = MutableSharedFlow<Incoming.Event>(extraBufferCapacity = 32)

    private data class Target(val host: String, val port: Int, val token: String)

    private val generation = AtomicInteger(0)
    @Volatile private var ws: WebSocket? = null
    @Volatile private var target: Target? = null
    @Volatile private var everConnected = false
    @Volatile private var lastRxMs = 0L
    private var heartbeatJob: Job? = null

    fun connect(host: String, port: Int, token: String) {
        disconnect()
        target = Target(host.trim(), port, token)
        everConnected = false
        _link.value = LinkState(Phase.Connecting, "${host.trim()}:$port")
        open()
    }

    fun disconnect() {
        generation.incrementAndGet() // ignore callbacks from the old socket
        target = null
        heartbeatJob?.cancel()
        ws?.close(1000, "user disconnect")
        ws = null
        _status.value = null
        _scan.value = null
        _link.update { LinkState(Phase.Disconnected, it.endpoint) }
    }

    /** Sends only on an authenticated link. Returns false if the message was not queued. */
    fun send(text: String): Boolean =
        if (_link.value.phase == Phase.Connected) ws?.send(text) ?: false else false

    private fun open() {
        val t = target ?: return
        val gen = generation.incrementAndGet()
        val request = Request.Builder().url("ws://${t.host}:${t.port}/").build()
        ws = httpClient().newWebSocket(request, Listener(gen, t))
    }

    private inner class Listener(val gen: Int, val t: Target) : WebSocketListener() {
        private fun current() = gen == generation.get()

        override fun onOpen(webSocket: WebSocket, response: Response) {
            if (!current()) return
            webSocket.send(Protocol.hello(t.token, "${Build.MANUFACTURER} ${Build.MODEL}"))
        }

        override fun onMessage(webSocket: WebSocket, text: String) {
            if (!current()) return
            lastRxMs = SystemClock.elapsedRealtime()
            when (val m = Protocol.parse(text)) {
                is Incoming.Welcome -> {
                    everConnected = true
                    _link.update { it.copy(phase = Phase.Connected, error = null, stale = false, lidar = m.lidar) }
                    startHeartbeat(gen)
                }
                is Incoming.Status -> _status.value = m.status
                is Incoming.Scan -> _scan.value = m.scan.received(SystemClock.elapsedRealtime())
                is Incoming.Event -> events.tryEmit(m)
                is Incoming.HeartbeatAck -> {
                    val rtt = SystemClock.elapsedRealtime() - m.timeMs
                    _link.update { s ->
                        val smoothed = s.rttMs?.let { (it * 7 + rtt) / 8 } ?: rtt
                        s.copy(rttMs = smoothed, stale = false)
                    }
                }
                null -> Unit
            }
        }

        override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
            webSocket.close(1000, null)
            if (current()) ended(code, reason.ifBlank { "closed by the vehicle ($code)" })
        }

        override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
            if (current()) ended(null, t.message ?: t.javaClass.simpleName)
        }

        private fun ended(code: Int?, reason: String) {
            generation.incrementAndGet()
            heartbeatJob?.cancel()
            ws = null
            _status.value = null
            _scan.value = null
            val fatal = code in setOf(
                Protocol.CLOSE_BAD_HELLO, Protocol.CLOSE_WRONG_TOKEN,
                Protocol.CLOSE_BUSY, Protocol.CLOSE_TAKEN_OVER,
            )
            if (target == null || fatal || !everConnected) {
                val msg = when (code) {
                    Protocol.CLOSE_WRONG_TOKEN -> "Wrong token"
                    Protocol.CLOSE_BUSY -> "Another phone is controlling the car"
                    Protocol.CLOSE_TAKEN_OVER -> "Another phone took control"
                    else -> if (everConnected) reason else "Could not connect to ${t.host}:${t.port}: $reason"
                }
                target = null
                _link.update { LinkState(Phase.Disconnected, it.endpoint, error = msg) }
            } else {
                _link.update { it.copy(phase = Phase.Reconnecting, rttMs = null, error = reason) }
                scope.launch {
                    delay(RECONNECT_DELAY_MS)
                    if (target != null && _link.value.phase == Phase.Reconnecting) open()
                }
            }
        }
    }

    private fun startHeartbeat(gen: Int) {
        heartbeatJob?.cancel()
        heartbeatJob = scope.launch {
            var seq = 0L
            while (isActive && gen == generation.get()) {
                val now = SystemClock.elapsedRealtime()
                ws?.send(Protocol.heartbeat(seq++, now))
                if (now - lastRxMs > STALE_AFTER_MS) _link.update { it.copy(stale = true, rttMs = null) }
                delay(HEARTBEAT_MS)
            }
        }
    }

    /**
     * A Pi hotspot (or a router without internet) makes Android route traffic over
     * mobile data instead. Binding the sockets to the Wi-Fi network avoids that.
     */
    private fun httpClient(): OkHttpClient {
        val b = OkHttpClient.Builder()
            .connectTimeout(4, TimeUnit.SECONDS)
            .readTimeout(0, TimeUnit.MILLISECONDS)
            .pingInterval(2, TimeUnit.SECONDS)
        wifiNetwork()?.let { net ->
            b.socketFactory(net.socketFactory)
            b.dns(object : Dns {
                override fun lookup(hostname: String) = net.getAllByName(hostname).toList()
            })
        }
        return b.build()
    }

    private fun wifiNetwork(): Network? {
        val cm = context.getSystemService(ConnectivityManager::class.java) ?: return null
        @Suppress("DEPRECATION")
        return cm.allNetworks.firstOrNull {
            cm.getNetworkCapabilities(it)?.hasTransport(NetworkCapabilities.TRANSPORT_WIFI) == true
        }
    }

    companion object {
        const val HEARTBEAT_MS = 100L
        const val STALE_AFTER_MS = 1000L
        const val RECONNECT_DELAY_MS = 1000L
    }
}
