package com.elec491.carlink

import org.json.JSONArray
import org.json.JSONObject

/** JSON messages exchanged with the Pi. The full description is in PROTOCOL.md. */
object Protocol {
    const val VERSION = 1

    // Close codes the Pi uses when it refuses a connection: reconnecting will not help.
    const val CLOSE_BAD_HELLO = 4001
    const val CLOSE_WRONG_TOKEN = 4003
    const val CLOSE_BUSY = 4009
    const val CLOSE_TAKEN_OVER = 4010

    fun hello(token: String, device: String): String = JSONObject()
        .put("type", "hello").put("v", VERSION).put("token", token).put("device", device).toString()

    fun heartbeat(seq: Long, timeMs: Long): String = JSONObject()
        .put("type", "hb").put("seq", seq).put("t", timeMs).toString()

    /** throttle in [-1, 1] (+ = forward), steer in [-1, 1] (+ = left). */
    fun drive(throttle: Float, steer: Float): String = JSONObject()
        .put("type", "drive")
        .put("throttle", throttle.coerceIn(-1f, 1f).toDouble())
        .put("steer", steer.coerceIn(-1f, 1f).toDouble())
        .toString()

    /** cmd: park | summon | stop | estop | reset. target: [x_m, y_m, yaw_deg] for summon. */
    fun command(cmd: String, target: DoubleArray? = null): String {
        val o = JSONObject().put("type", "cmd").put("cmd", cmd)
        if (target != null) o.put("target", JSONArray(target.toList()))
        return o.toString()
    }

    fun parse(text: String): Incoming? = try {
        val o = JSONObject(text)
        when (o.optString("type")) {
            "welcome" -> Incoming.Welcome(o.optBoolean("manual_allowed", false))
            "status" -> Incoming.Status(
                VehicleStatus(
                    state = o.optString("state", "?"),
                    fault = o.optNullableString("fault"),
                    throttle = o.optDouble("throttle", 0.0),
                    steer = o.optDouble("steer", 0.0),
                    manualAllowed = o.optBoolean("manual_allowed", false),
                    autonomyAvailable = o.optBoolean("autonomy_available", false),
                    controlOk = o.optBoolean("control_ok", true),
                    pose = o.optJSONArray("pose")?.let { a -> List(a.length()) { a.getDouble(it) } },
                    batteryV = if (o.isNull("battery_v")) null else o.optDouble("battery_v"),
                )
            )
            "event" -> Incoming.Event(o.optString("level", "info"), o.optString("msg"))
            "hb_ack" -> Incoming.HeartbeatAck(o.optLong("seq"), o.optLong("t"))
            else -> null
        }
    } catch (e: org.json.JSONException) {
        null
    }

    private fun JSONObject.optNullableString(key: String): String? =
        if (isNull(key)) null else optString(key)
}

data class VehicleStatus(
    val state: String,
    val fault: String?,
    val throttle: Double,
    val steer: Double,
    val manualAllowed: Boolean,
    val autonomyAvailable: Boolean,
    val controlOk: Boolean,
    val pose: List<Double>?,
    val batteryV: Double?,
)

sealed interface Incoming {
    data class Welcome(val manualAllowed: Boolean) : Incoming
    data class Status(val status: VehicleStatus) : Incoming
    data class Event(val level: String, val msg: String) : Incoming
    data class HeartbeatAck(val seq: Long, val timeMs: Long) : Incoming
}
