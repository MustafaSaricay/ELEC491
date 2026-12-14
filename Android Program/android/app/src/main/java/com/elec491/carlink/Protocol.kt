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
            "welcome" -> Incoming.Welcome(o.optBoolean("manual_allowed", false), o.optBoolean("lidar", false))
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
                    lidar = o.optJSONObject("lidar")?.let {
                        LidarHealth(it.optBoolean("ok", false), it.optNullableString("error"), it.optDouble("hz", 0.0))
                    },
                )
            )
            "scan" -> Incoming.Scan(parseScan(o))
            "event" -> Incoming.Event(o.optString("level", "info"), o.optString("msg"))
            "hb_ack" -> Incoming.HeartbeatAck(o.optLong("seq"), o.optLong("t"))
            else -> null
        }
    } catch (e: org.json.JSONException) {
        null
    }

    private fun JSONObject.optNullableString(key: String): String? =
        if (isNull(key)) null else optString(key)

    private fun JSONObject.optNullableFloat(key: String): Float? =
        if (isNull(key)) null else optDouble(key).toFloat()

    /** Points arrive as car-frame centimetres [x0, y0, x1, y1, ...]; stored in metres. */
    private fun parseScan(o: JSONObject): LidarScan {
        val a = o.optJSONArray("pts")
        val n = (a?.length() ?: 0) and 1.inv() // even
        val xy = FloatArray(n) { a!!.getInt(it) / 100f }
        val car = o.optJSONArray("car")
        return LidarScan(
            seq = o.optLong("seq"),
            receivedAtMs = 0L,
            rangeM = o.optDouble("range_m", 4.0).toFloat(),
            carFrontM = car?.optDouble(0, 0.22)?.toFloat() ?: 0.22f,
            carRearM = car?.optDouble(1, 0.05)?.toFloat() ?: 0.05f,
            carWidthM = car?.optDouble(2, 0.134)?.toFloat() ?: 0.134f,
            frontM = o.optNullableFloat("front_m"),
            rearM = o.optNullableFloat("rear_m"),
            xy = xy,
        )
    }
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
    /** null when the Pi has no LiDAR configured. */
    val lidar: LidarHealth? = null,
)

data class LidarHealth(val ok: Boolean, val error: String?, val hz: Double)

/**
 * One LiDAR scan in the car frame: x forward, y left, metres, origin at the rear-axle centre.
 * [xy] holds x0, y0, x1, y1, ... . [frontM] / [rearM]: distance from the bumper to the nearest
 * obstacle in the straight lane ahead / behind, null when the lane is clear.
 */
class LidarScan(
    val seq: Long,
    /** SystemClock.elapsedRealtime() when the phone received it. */
    val receivedAtMs: Long,
    val rangeM: Float,
    val carFrontM: Float,
    val carRearM: Float,
    val carWidthM: Float,
    val frontM: Float?,
    val rearM: Float?,
    val xy: FloatArray,
) {
    fun received(atMs: Long) = LidarScan(seq, atMs, rangeM, carFrontM, carRearM, carWidthM, frontM, rearM, xy)
}

sealed interface Incoming {
    data class Welcome(val manualAllowed: Boolean, val lidar: Boolean) : Incoming
    data class Status(val status: VehicleStatus) : Incoming
    data class Event(val level: String, val msg: String) : Incoming
    data class HeartbeatAck(val seq: Long, val timeMs: Long) : Incoming
    class Scan(val scan: LidarScan) : Incoming
}
