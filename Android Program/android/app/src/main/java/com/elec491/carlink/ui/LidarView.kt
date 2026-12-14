package com.elec491.carlink.ui

import android.os.SystemClock
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.PointMode
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.elec491.carlink.LidarHealth
import com.elec491.carlink.LidarScan
import kotlinx.coroutines.delay
import kotlin.math.min

/** Half-widths of the view (metres from the car) cycled by tapping the view. */
private val ZOOM_M = floatArrayOf(0.75f, 1.5f, 3f)

/** A scan older than this is drawn grey: the feed stopped. */
private const val STALE_MS = 1000L

/** Lane distance below which the lane is drawn red. */
private const val CLOSE_M = 0.25f

private val Backdrop = Color(0xFF101418)
private val Ring = Color(0x33FFFFFF)
private val CarOutline = Color(0xFF7FB2FF)
private val Hit = Color(0xFFFF5A4F)
private val HitStale = Color(0xFF6B6F75)
private val LaneClose = Color(0x55FF5A4F)

/**
 * Live top-down LiDAR view. The car is fixed in the middle, pointing up (x forward = up,
 * y left = left), with range rings every 0.5 m. Tap to zoom.
 */
@Composable
fun LidarPanel(scan: LidarScan?, health: LidarHealth?, modifier: Modifier) {
    var zoom by remember { mutableIntStateOf(1) }
    var now by remember { mutableLongStateOf(SystemClock.elapsedRealtime()) }
    LaunchedEffect(Unit) {
        while (true) {
            delay(250)
            now = SystemClock.elapsedRealtime()
        }
    }
    val stale = scan == null || now - scan.receivedAtMs > STALE_MS
    val half = ZOOM_M[zoom]

    Column(modifier.fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Text("LIDAR", style = MaterialTheme.typography.titleMedium)
            Spacer(Modifier.weight(1f))
            val rate = health?.takeIf { it.ok && it.hz > 0 }?.let { "%.0f Hz  ·  ".format(it.hz) } ?: ""
            Text("$rate±%.2g m".format(half), style = MaterialTheme.typography.bodySmall)
        }
        Box(
            Modifier
                .weight(1f)
                .fillMaxWidth()
                .clip(RoundedCornerShape(12.dp))
                .background(Backdrop)
                .clickable { zoom = (zoom + 1) % ZOOM_M.size },
            contentAlignment = Alignment.Center,
        ) {
            Canvas(Modifier.fillMaxSize()) {
                val front = scan?.carFrontM ?: 0.22f
                val rear = scan?.carRearM ?: 0.05f
                val width = scan?.carWidthM ?: 0.134f
                val scale = min(size.width, size.height) / (2f * half)
                val mid = (front - rear) / 2f // car centre, in metres ahead of the rear axle
                val cx = size.width / 2f
                val cy = size.height / 2f
                fun at(x: Float, y: Float) = Offset(cx - y * scale, cy - (x - mid) * scale)

                var r = 0.5f
                while (r <= half * 1.5f) {
                    drawCircle(Ring, radius = r * scale, center = Offset(cx, cy), style = Stroke(1.dp.toPx()))
                    r += 0.5f
                }

                // Lane ahead / behind, red when something is close.
                val lane = width / 2f + 0.03f
                scan?.frontM?.takeIf { it < CLOSE_M }?.let { d ->
                    drawRect(LaneClose, at(front + d, lane), Size(2f * lane * scale, d * scale))
                }
                scan?.rearM?.takeIf { it < CLOSE_M }?.let { d ->
                    drawRect(LaneClose, at(-rear, lane), Size(2f * lane * scale, d * scale))
                }

                drawRect(
                    CarOutline,
                    topLeft = at(front, width / 2f),
                    size = Size(width * scale, (front + rear) * scale),
                    style = Stroke(2.dp.toPx()),
                )
                // Nose marker so forward is obvious.
                drawLine(CarOutline, at(front, 0f), at(front + 0.06f, 0f), strokeWidth = 3.dp.toPx(), cap = StrokeCap.Round)

                if (scan != null && scan.xy.isNotEmpty()) {
                    val pts = ArrayList<Offset>(scan.xy.size / 2)
                    var i = 0
                    while (i + 1 < scan.xy.size) {
                        pts.add(at(scan.xy[i], scan.xy[i + 1]))
                        i += 2
                    }
                    drawPoints(
                        pts,
                        PointMode.Points,
                        color = if (stale) HitStale else Hit,
                        strokeWidth = 3.dp.toPx(),
                        cap = StrokeCap.Round,
                    )
                }
            }
            if (stale) {
                Text(
                    health?.error?.let { "LiDAR: $it" } ?: "No LiDAR data",
                    color = Color.White,
                    textAlign = TextAlign.Center,
                    style = MaterialTheme.typography.bodySmall,
                    modifier = Modifier
                        .clip(RoundedCornerShape(8.dp))
                        .background(Color(0xAA000000))
                        .padding(horizontal = 10.dp, vertical = 6.dp),
                )
            }
        }
        Text(
            "Ahead ${lane(scan?.frontM, stale)}  ·  Behind ${lane(scan?.rearM, stale)}",
            style = MaterialTheme.typography.bodySmall,
            modifier = Modifier.fillMaxWidth(),
            textAlign = TextAlign.Center,
        )
    }
}

private fun lane(d: Float?, stale: Boolean): String = when {
    stale -> "–"
    d == null -> "clear"
    else -> "%.2f m".format(d)
}
