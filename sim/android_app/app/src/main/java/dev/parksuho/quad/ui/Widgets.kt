package dev.parksuho.quad.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.text.TextMeasurer
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import dev.parksuho.quad.RobotLink
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

@Composable
fun SectionCard(title: String, modifier: Modifier = Modifier, content: @Composable () -> Unit) {
    Card(
        modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = Color.White),
        shape = RoundedCornerShape(14.dp),
    ) {
        Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(title, color = Navy, fontWeight = FontWeight.Bold, fontSize = 16.sp)
            content()
        }
    }
}

@Composable
fun KeyValue(key: String, value: String, modifier: Modifier = Modifier, valueColor: Color = Ink) {
    Column(modifier) {
        Text(key, color = Gray, fontSize = 12.sp)
        Text(value, color = valueColor, fontSize = 17.sp, fontWeight = FontWeight.SemiBold)
    }
}

@Composable
fun StatusDot(label: String, st: RobotLink.Conn, onDark: Boolean = true) {
    val c = when (st) {
        RobotLink.Conn.ON -> if (onDark) Color.White else Navy
        RobotLink.Conn.CONNECTING -> Orange
        RobotLink.Conn.OFF -> Gray
    }
    val word = when (st) {
        RobotLink.Conn.ON -> "연결"
        RobotLink.Conn.CONNECTING -> "연결 중"
        RobotLink.Conn.OFF -> "끊김"
    }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(9.dp).clip(CircleShape).background(c))
        Spacer(Modifier.width(5.dp))
        Text("$label $word", fontSize = 12.sp, color = if (onDark) Color.White else Ink)
    }
}

/** 둘 중 하나 고르기 (걷기 / 바퀴 등). */
@Composable
fun ChoiceRow(options: List<String>, selected: Int, enabled: Boolean = true, onSelect: (Int) -> Unit) {
    Row(
        Modifier.fillMaxWidth().clip(RoundedCornerShape(12.dp)).border(1.dp, Navy, RoundedCornerShape(12.dp)),
    ) {
        options.forEachIndexed { i, s ->
            val on = i == selected
            Box(
                Modifier.weight(1f).height(48.dp).background(if (on) Navy else Color.White)
                    .clickable(enabled = enabled) { onSelect(i) },
                contentAlignment = Alignment.Center,
            ) {
                Text(s, color = if (on) Color.White else if (enabled) Navy else Gray, fontWeight = FontWeight.SemiBold)
            }
        }
    }
}

@Composable
fun RowScope.MiniStat(key: String, value: String, color: Color = Ink) = KeyValue(key, value, Modifier.weight(1f), color)

fun cmText(v: Int) = if (v < 0) "-" else "$v cm"

private fun DrawScope.label(tm: TextMeasurer, s: String, at: Offset, color: Color, size: Int = 12, bold: Boolean = false) {
    val r = tm.measure(s, TextStyle(fontSize = size.sp, color = color, fontWeight = if (bold) FontWeight.Bold else FontWeight.Normal))
    drawText(r, topLeft = Offset(at.x - r.size.width / 2f, at.y - r.size.height / 2f))
}

/** 위에서 본 로봇과 초음파 5 개 (앞이 위). 100 cm 를 넘으면 끝까지 그림. */
@Composable
fun SonarView(f: Int, fl: Int, fr: Int, l: Int, r: Int, modifier: Modifier = Modifier) {
    val tm = rememberTextMeasurer()
    Canvas(modifier.fillMaxWidth().height(250.dp)) {
        val bw = 34.dp.toPx()
        val bh = 58.dp.toPx()
        val c = Offset(size.width / 2, size.height * 0.64f)
        val maxLen = min(size.width / 2 - bw / 2 - 34.dp.toPx(), c.y - bh / 2 - 22.dp.toPx())
        drawRoundRect(Navy, topLeft = Offset(c.x - bw / 2, c.y - bh / 2), size = Size(bw, bh), cornerRadius = CornerRadius(8f, 8f))
        drawCircle(Color.White, 4.dp.toPx(), Offset(c.x, c.y - bh / 2 + 8.dp.toPx()))
        data class Ray(val v: Int, val deg: Float, val o: Offset, val name: String)
        val rays = listOf(
            Ray(f, 0f, Offset(c.x, c.y - bh / 2), "F"),
            Ray(fl, -45f, Offset(c.x - bw / 2, c.y - bh / 2), "FL"),
            Ray(fr, 45f, Offset(c.x + bw / 2, c.y - bh / 2), "FR"),
            Ray(l, -90f, Offset(c.x - bw / 2, c.y), "L"),
            Ray(r, 90f, Offset(c.x + bw / 2, c.y), "R"),
        )
        for (ray in rays) {
            val a = Math.toRadians(ray.deg.toDouble())
            val dir = Offset(sin(a).toFloat(), -cos(a).toFloat())
            val none = ray.v < 0
            val len = if (none) maxLen else maxLen * min(ray.v, 100) / 100f
            val col = when { none -> Gray; ray.v < 15 -> Orange; else -> Navy }
            val end = ray.o + dir * len
            drawLine(col, ray.o, end, strokeWidth = 3.dp.toPx(),
                pathEffect = if (none) PathEffect.dashPathEffect(floatArrayOf(10f, 8f)) else null)
            if (!none) drawCircle(col, 4.dp.toPx(), end)
            val lab = ray.o + dir * (len + 16.dp.toPx())
            label(tm, "${ray.name} ${if (none) "-" else ray.v.toString()}", lab, col, 12, bold = true)
        }
    }
}

/** 방향 (시작 때를 0°), 피치·롤 수평계. */
@Composable
fun AttitudeView(yaw: Int, pitch: Float, roll: Float, modifier: Modifier = Modifier) {
    val tm = rememberTextMeasurer()
    Row(modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceEvenly) {
        Canvas(Modifier.size(130.dp)) {
            val rad = size.minDimension / 2 - 8.dp.toPx()
            val c = center
            drawCircle(Pale, rad, c)
            drawCircle(Navy, rad, c, style = Stroke(2.dp.toPx()))
            for (k in 0 until 12) {
                val a = Math.toRadians(k * 30.0)
                val d = Offset(sin(a).toFloat(), -cos(a).toFloat())
                drawLine(Gray, c + d * (rad - 7.dp.toPx()), c + d * rad, strokeWidth = 2f)
            }
            rotate(yaw.toFloat(), c) {
                val p = Path().apply {
                    moveTo(c.x, c.y - rad + 10.dp.toPx())
                    lineTo(c.x - 7.dp.toPx(), c.y + 6.dp.toPx())
                    lineTo(c.x + 7.dp.toPx(), c.y + 6.dp.toPx())
                    close()
                }
                drawPath(p, Orange)
            }
            label(tm, "방향 $yaw°", Offset(c.x, c.y + rad * 0.55f), Ink, 12, bold = true)
        }
        Canvas(Modifier.size(130.dp)) {
            val rad = size.minDimension / 2 - 8.dp.toPx()
            val c = center
            drawCircle(Pale, rad, c)
            drawCircle(Navy, rad, c, style = Stroke(2.dp.toPx()))
            drawCircle(Navy, rad / 2, c, style = Stroke(1.dp.toPx()))
            drawLine(Gray, Offset(c.x - rad, c.y), Offset(c.x + rad, c.y), 1.5f)
            drawLine(Gray, Offset(c.x, c.y - rad), Offset(c.x, c.y + rad), 1.5f)
            val s = rad / 20f                                   // 20° 면 테두리
            val p = Offset((roll * s).coerceIn(-rad, rad), (-pitch * s).coerceIn(-rad, rad))
            drawCircle(Orange, 9.dp.toPx(), c + p)
            label(tm, "앞", Offset(c.x, c.y - rad - 0.dp.toPx() + 8.dp.toPx()), Gray, 10)
        }
    }
}

/** 가스 그래프 (최근 60 s) 와 문턱. */
@Composable
fun GasChart(hist: List<Float>, threshold: Int, modifier: Modifier = Modifier) {
    val tm = rememberTextMeasurer()
    Canvas(modifier.fillMaxWidth().height(140.dp)) {
        val top = max(threshold * 1.4f, (hist.maxOrNull() ?: 0f) * 1.1f).coerceAtLeast(10f)
        drawRect(Back)
        val ty = size.height * (1 - threshold / top)
        drawLine(Orange, Offset(0f, ty), Offset(size.width, ty), 2.dp.toPx(), pathEffect = PathEffect.dashPathEffect(floatArrayOf(14f, 10f)))
        label(tm, "문턱 $threshold ppm", Offset(size.width - 56.dp.toPx(), ty - 10.dp.toPx()), Orange, 11)
        if (hist.size >= 2) {
            val n = 300
            val dx = size.width / (n - 1)
            val x0 = size.width - (hist.size - 1) * dx
            val p = Path()
            hist.forEachIndexed { i, v ->
                val x = x0 + i * dx
                val y = size.height * (1 - (v / top).coerceIn(0f, 1f))
                if (i == 0) p.moveTo(x, y) else p.lineTo(x, y)
            }
            drawPath(p, Navy, style = Stroke(2.5.dp.toPx()))
        }
        label(tm, "60 s", Offset(18.dp.toPx(), size.height - 9.dp.toPx()), Gray, 10)
    }
}

/** 0…max 세로 막대 (IR 등). */
@Composable
fun VBar(name: String, v: Int, max: Int, modifier: Modifier = Modifier, warnAt: Int = Int.MAX_VALUE) {
    Column(modifier, horizontalAlignment = Alignment.CenterHorizontally) {
        Canvas(Modifier.width(36.dp).height(110.dp)) {
            drawRoundRect(Pale, cornerRadius = CornerRadius(8f, 8f))
            val h = size.height * (v.coerceIn(0, max) / max.toFloat())
            drawRoundRect(if (v >= warnAt) Orange else Navy, topLeft = Offset(0f, size.height - h), size = Size(size.width, h), cornerRadius = CornerRadius(8f, 8f))
        }
        Text(name, fontSize = 12.sp, color = Gray)
        Text("$v", fontSize = 15.sp, fontWeight = FontWeight.SemiBold)
    }
}

/** −100…100 가로 막대 (바퀴 명령). */
@Composable
fun CenterBar(name: String, v: Int, modifier: Modifier = Modifier) {
    Column(modifier) {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(name, fontSize = 12.sp, color = Gray)
            Text("$v %", fontSize = 13.sp, fontWeight = FontWeight.SemiBold)
        }
        Canvas(Modifier.fillMaxWidth().height(14.dp)) {
            drawRoundRect(Pale, cornerRadius = CornerRadius(6f, 6f))
            val mid = size.width / 2
            val w = mid * (v.coerceIn(-100, 100) / 100f)
            drawRect(Navy, topLeft = Offset(min(mid, mid + w), 0f), size = Size(kotlin.math.abs(w), size.height))
            drawLine(Gray, Offset(mid, 0f), Offset(mid, size.height), 2f)
        }
    }
}
