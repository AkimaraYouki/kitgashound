package dev.parksuho.quad.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import dev.parksuho.quad.Prefs
import dev.parksuho.quad.Proto
import dev.parksuho.quad.RobotLink
import dev.parksuho.quad.Telem
import kotlinx.coroutines.delay
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.abs
import kotlin.math.min
import kotlin.math.roundToInt

// 관제 화면 (12-19): 조립 GUI 처럼 모든 값을 한 화면에. 접은 화면은 세로 한 줄, 펼친 화면은 세 칸.

private val WHEEL_H = listOf(92, 110, 130, 150, 170)
private val WALK_H = listOf(130, 140, 150, 160)

@Composable
fun ControlScreen() {
    val tm by RobotLink.telem.collectAsState()
    val bt by RobotLink.bt.collectAsState()
    val on = bt == RobotLink.Conn.ON
    val t = tm.takeIf { on }
    BoxWithConstraints(Modifier.fillMaxSize().padding(8.dp)) {
        val gap = 6.dp
        if (maxWidth >= 700.dp) {
            Row(Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(gap)) {
                Column(Modifier.weight(1.15f).fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(gap)) {
                    StatusStrip(t, on)
                    PoseView(Modifier.weight(1f).fillMaxWidth())
                    ControlsBox(t, on)
                }
                Column(Modifier.weight(1f).fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(gap)) {
                    SonarBox(t, Modifier.weight(1.2f).fillMaxWidth())
                    ImuBox(t, Modifier.weight(1f).fillMaxWidth())
                }
                Column(Modifier.weight(1f).fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(gap)) {
                    GasBox(t, Modifier.fillMaxWidth().height(170.dp))
                    BarsBox(t, Modifier.fillMaxWidth())
                    LogBox(Modifier.weight(1f).fillMaxWidth())
                }
            }
        } else {
            val h = maxHeight
            Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(gap)) {
                StatusStrip(t, on)
                Row(Modifier.fillMaxWidth().height((h * 0.27f).coerceIn(180.dp, 260.dp)), horizontalArrangement = Arrangement.spacedBy(gap)) {
                    PoseView(Modifier.weight(1f).fillMaxHeight())
                    SonarBox(t, Modifier.weight(1f).fillMaxHeight())
                }
                Row(Modifier.fillMaxWidth().height(132.dp), horizontalArrangement = Arrangement.spacedBy(gap)) {
                    ImuBox(t, Modifier.weight(1f).fillMaxHeight())
                    GasBox(t, Modifier.weight(1f).fillMaxHeight())
                }
                BarsBox(t, Modifier.fillMaxWidth())
                ControlsBox(t, on)
                LogBox(Modifier.fillMaxWidth().height((h * 0.16f).coerceAtLeast(110.dp)))
            }
        }
    }
}

/** 작은 칸: 이름 (위, 흐림) + 값 (아래, 굵게). */
@Composable
private fun RowScope.Cell(k: String, v: String, color: Color = Foreground) {
    Column(Modifier.weight(1f)) {
        Text(k, fontSize = 9.sp, color = Muted, maxLines = 1)
        Text(v, fontSize = 12.sp, fontWeight = FontWeight.Bold, color = color, maxLines = 1, overflow = TextOverflow.Ellipsis)
    }
}

@Composable
private fun Box(title: String, modifier: Modifier, right: String? = null, rightColor: Color = Muted, content: @Composable ColumnScope.() -> Unit) {
    Panel(modifier) {
        Column(Modifier.padding(horizontal = 8.dp, vertical = 5.dp), verticalArrangement = Arrangement.spacedBy(3.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(title, fontSize = 10.sp, fontWeight = FontWeight.Bold, color = Accent, modifier = Modifier.weight(1f))
                if (right != null) Text(right, fontSize = 10.sp, color = rightColor, maxLines = 1)
            }
            content()
        }
    }
}

@Composable
private fun StatusStrip(t: Telem?, on: Boolean) {
    val legs by RobotLink.legs.collectAsState()
    val lastRx by RobotLink.lastRx.collectAsState()
    var now by remember { mutableLongStateOf(android.os.SystemClock.elapsedRealtime()) }
    LaunchedEffect(Unit) { while (true) { now = android.os.SystemClock.elapsedRealtime(); delay(500) } }
    val age = if (lastRx == 0L || !on) -1L else maxOf(0L, now - lastRx)
    Panel(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(horizontal = 8.dp, vertical = 5.dp), verticalArrangement = Arrangement.spacedBy(3.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(
                    when { t != null -> Proto.modeKo(t.mode); on -> "상태 수신 대기"; else -> "연결 안 됨" },
                    fontSize = 15.sp, fontWeight = FontWeight.Bold, color = if (on) Accent else Caution,
                )
                Text(
                    "  " + (t?.state?.takeIf { it != "-" }?.let(Proto::stateKo) ?: ""),
                    fontSize = 11.sp, color = Muted, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1f),
                )
                Text(if (age < 0) "수신 —" else "수신 ${age} ms 전", fontSize = 10.sp, color = if (age > 1000) Caution else Muted)
            }
            Row {
                Cell("다리", if (on && legs != null) Proto.legsKo(legs) else "—", if (on && legs == 0) Caution else Foreground)
                Cell("이동", t?.let { if (it.walk) "4족 보행" else "바퀴" } ?: "—")
                Cell("몸 높이", t?.let { "${it.hMm} mm" } ?: "—")
                Cell("지나온 문", t?.let { "${it.door}" } ?: "—")
                Cell("로봇 시간", t?.let { "%.0f s".format(it.t) } ?: "—")
            }
        }
    }
}

@Composable
private fun SonarBox(t: Telem?, modifier: Modifier) {
    val miss = listOf(t?.f, t?.fl, t?.fr, t?.l, t?.r).count { it == null || it < 0 }
    Box("초음파 cm (위에서)", modifier, right = if (t != null && miss > 0) "없음 $miss" else null, rightColor = Caution) {
        BoxWithConstraints(Modifier.fillMaxWidth().weight(1f)) {
            SonarView(t?.f ?: -1, t?.fl ?: -1, t?.fr ?: -1, t?.l ?: -1, t?.r ?: -1, Modifier.fillMaxSize())
        }
        Row {
            Cell("왼 L", cmShort(t?.l)); Cell("앞왼", cmShort(t?.fl)); Cell("앞 F", cmShort(t?.f))
            Cell("앞오", cmShort(t?.fr)); Cell("오 R", cmShort(t?.r))
        }
    }
}

private fun cmShort(v: Int?) = if (v == null || v < 0) "—" else "$v"

@Composable
private fun ImuBox(t: Telem?, modifier: Modifier) {
    val tilt = t?.tilt ?: 0f
    Box("자세 IMU", modifier, right = t?.let { "기울기 %.1f°".format(tilt) }, rightColor = if (tilt > 8f) Caution else Muted) {
        Row(Modifier.fillMaxWidth().weight(1f), verticalAlignment = Alignment.CenterVertically) {
            Canvas(Modifier.size(72.dp)) {                          // 수평계: 점이 가운데면 수평, 테두리 = 20°
                val rad = size.minDimension / 2 - 2.dp.toPx()
                drawCircle(Raised, rad, center)
                drawCircle(Accent, rad, center, style = Stroke(1.5.dp.toPx()))
                drawCircle(Border, rad / 2, center, style = Stroke(1.dp.toPx()))
                drawLine(Border, Offset(center.x - rad, center.y), Offset(center.x + rad, center.y), 1.5f)
                drawLine(Border, Offset(center.x, center.y - rad), Offset(center.x, center.y + rad), 1.5f)
                val s = rad / 20f
                val p = Offset(((t?.roll ?: 0f) * s).coerceIn(-rad, rad), (-(t?.pitch ?: 0f) * s).coerceIn(-rad, rad))
                drawCircle(if (tilt > 8f) Danger else Caution, 6.dp.toPx(), center + p)
            }
            Column(Modifier.weight(1f).padding(start = 8.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                Row { Cell("방향", t?.let { "${it.yaw}°" } ?: "—") }
                Row {
                    Cell("피치", t?.let { "%.1f°".format(it.pitch) } ?: "—")
                    Cell("롤", t?.let { "%.1f°".format(it.roll) } ?: "—")
                }
            }
        }
    }
}

@Composable
private fun GasBox(t: Telem?, modifier: Modifier) {
    val hist by RobotLink.gasHist.collectAsState()
    val rcfg by RobotLink.cfg.collectAsState()
    val ctx = LocalContext.current
    val thr = rcfg?.gas ?: Prefs.cfg(ctx).gas
    val hot = t != null && t.gas >= thr
    Box("가스 ADC (문턱 $thr)", modifier) {
        Text(t?.let { "${it.gas.roundToInt()}" } ?: "—", fontSize = 20.sp, fontWeight = FontWeight.Bold, color = if (hot) Danger else Accent)
        androidx.compose.foundation.layout.Box(Modifier.fillMaxWidth().weight(1f)) { GasChart(hist, thr, Modifier.fillMaxSize()) }
    }
}

@Composable
private fun BarsBox(t: Telem?, modifier: Modifier) {
    Box("바퀴 출력 · 정강이 IR", modifier) {
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp), verticalAlignment = Alignment.CenterVertically) {
            MiniBar("바퀴 왼", t?.wheelL ?: 0, centered = true, Modifier.weight(1f))
            MiniBar("바퀴 오", t?.wheelR ?: 0, centered = true, Modifier.weight(1f))
        }
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp), verticalAlignment = Alignment.CenterVertically) {
            MiniBar("IR 왼", t?.irL ?: 0, centered = false, Modifier.weight(1f), warnAt = 10)
            MiniBar("IR 오", t?.irR ?: 0, centered = false, Modifier.weight(1f), warnAt = 10)
        }
    }
}

/** 한 줄 막대: centered = −100…100 (바퀴), 아니면 0…150 (IR). */
@Composable
private fun MiniBar(name: String, v: Int, centered: Boolean, modifier: Modifier, warnAt: Int = Int.MAX_VALUE) {
    Row(modifier, verticalAlignment = Alignment.CenterVertically) {
        Text(name, fontSize = 9.sp, color = Muted, modifier = Modifier.padding(end = 4.dp))
        Canvas(Modifier.weight(1f).height(10.dp)) {
            drawRoundRect(Raised, cornerRadius = CornerRadius(5f, 5f))
            if (centered) {
                val mid = size.width / 2
                val w = mid * (v.coerceIn(-100, 100) / 100f)
                drawRect(Accent, topLeft = Offset(min(mid, mid + w), 0f), size = Size(abs(w), size.height))
                drawLine(Muted, Offset(mid, 0f), Offset(mid, size.height), 2f)
            } else {
                val w = size.width * (v.coerceIn(0, 150) / 150f)
                drawRect(if (v >= warnAt) Caution else Accent, size = Size(w, size.height))
            }
        }
        Text(if (centered) "$v%" else "$v", fontSize = 10.sp, fontWeight = FontWeight.Bold,
            textAlign = TextAlign.End, modifier = Modifier.padding(start = 4.dp).size(width = 34.dp, height = 14.dp))
    }
}

/** 큰 버튼 대신 작은 타일 버튼 (관제 화면 안에 다 들어가게). */
@Composable
private fun RowScope.Act(label: String, enabled: Boolean, strong: Boolean = false, selected: Boolean = false, onClick: () -> Unit) {
    val bg = when { !enabled -> Raised.copy(alpha = 0.5f); strong || selected -> Accent; else -> Raised }
    val fg = when { !enabled -> Muted; strong || selected -> OnAccent; else -> Foreground }
    androidx.compose.foundation.layout.Box(
        Modifier.weight(1f).heightIn(min = 40.dp).clip(RoundedCornerShape(7.dp)).background(bg)
            .clickable(enabled = enabled, onClick = onClick),
        contentAlignment = Alignment.Center,
    ) { Text(label, fontSize = 12.sp, fontWeight = FontWeight.Bold, color = fg, textAlign = TextAlign.Center, maxLines = 1) }
}

@Composable
private fun ControlsBox(t: Telem?, on: Boolean) {
    val ctx = LocalContext.current
    val walk = t?.walk == true
    val mode = t?.mode
    Box("조작", Modifier.fillMaxWidth()) {
        Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
            Act("코스 주행", on, strong = true) { RobotLink.send("M,C") }
            Act("미로", on, selected = mode == "MAZE") { RobotLink.send("M,Z") }
            Act("수동", on, selected = mode == "MANUAL") { RobotLink.send("M,M") }
            Act("대기", on, selected = mode == "IDLE") { RobotLink.send("M,I") }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
            Act("일어나기", on) { RobotLink.send("rise") }
            Act("앉기", on) { RobotLink.send("sit") }
            Act("바퀴", on, selected = t != null && !walk) { RobotLink.send("W,0") }
            Act("4족 보행", on, selected = walk) { RobotLink.send("W,1") }
        }
        val hs = if (walk) WALK_H else WHEEL_H
        val cur = t?.hMm ?: -1
        Text(if (walk) "걷는 높이 mm" else "바퀴 몸 높이 mm (수동 · 대기에서)", fontSize = 9.sp, color = Muted)
        Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
            for (v in hs) {
                Act("$v", on, selected = abs(cur - v) <= 3) {
                    if (walk) { Prefs.setCfg(ctx, Prefs.cfg(ctx).copy(whMm = v)); RobotLink.send("G,$v") }
                    else { Prefs.setCfg(ctx, Prefs.cfg(ctx).copy(hMm = v)); RobotLink.send("H,$v") }
                }
            }
        }
    }
}

@Composable
private fun LogBox(modifier: Modifier) {
    val log by RobotLink.log.collectAsState()
    val fmt = remember { SimpleDateFormat("HH:mm:ss", Locale.KOREA) }
    Box("기록", modifier) {
        Column(Modifier.fillMaxWidth().weight(1f).verticalScroll(rememberScrollState())) {
            if (log.isEmpty()) Text("아직 없음", fontSize = 10.sp, color = Muted)
            log.takeLast(40).asReversed().forEach { l ->
                val c = when (l.kind) {
                    RobotLink.Kind.ALARM, RobotLink.Kind.ERROR -> Danger
                    RobotLink.Kind.EVENT -> Caution
                    RobotLink.Kind.SENT -> Accent
                    RobotLink.Kind.INFO -> Foreground
                }
                Text("${fmt.format(Date(l.time))} ${l.text}", fontSize = 9.sp, color = c, maxLines = 2, overflow = TextOverflow.Ellipsis)
            }
        }
    }
}

@Suppress("unused") private val keepDp: Dp = 0.dp
