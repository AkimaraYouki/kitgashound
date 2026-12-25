package dev.parksuho.quad.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import dev.parksuho.quad.Proto
import dev.parksuho.quad.RobotLink
import kotlinx.coroutines.delay
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.roundToInt

/** URDF 3D 자세 (J 줄 관절각 + IMU 피치·롤). 스크롤 영역 밖에 둘 것 (GL 표면). */
@Composable
fun PoseView(modifier: Modifier = Modifier) {
    val pose by RobotLink.pose.collectAsState()
    val tm by RobotLink.telem.collectAsState()
    val bt by RobotLink.bt.collectAsState()
    val on = bt == RobotLink.Conn.ON
    Box(modifier.clip(RoundedCornerShape(14.dp)).background(Color.White)) {
        AndroidView(
            factory = { RobotGLView(it) },
            update = { v -> v.setPose(if (on) pose?.deg else null, if (on) tm?.pitch ?: 0f else 0f, if (on) tm?.roll ?: 0f else 0f) },
            modifier = Modifier.fillMaxSize(),
        )
        val g = ghostLegs(if (on) pose?.deg else null)
        Column(Modifier.align(Alignment.TopStart).padding(12.dp)) {
            Text("지금 자세", fontSize = 13.sp, color = Gray)
            Text(if (on && pose != null) Proto.legsKo(pose!!.legs) else "자세 정보 없음", fontSize = 16.sp, fontWeight = FontWeight.SemiBold, color = Navy)
            if (g in 1..3) Text("흐린 다리 = 힘 빠짐 (누운 자세로 표시)", fontSize = 12.sp, color = Gray)
        }
        Text("끌기 회전 · 두 손가락 확대 · 두 번 탭 처음 시점", fontSize = 11.sp, color = Gray,
            modifier = Modifier.align(Alignment.BottomEnd).padding(10.dp))
    }
}

/**
 * 조이스틱: 위 = 전진, 옆 = 회전. 누르고 있는 동안 0.12 s 마다 D,A,왼%,오% (로봇은 0.5 s 안에 다음 명령이 없으면 멈춤), 떼면 D,S.
 * speed = 최대 출력 %.
 */
@Composable
fun Joystick(speed: Int, enabled: Boolean, size: Dp = 230.dp) {
    var knob by remember { mutableStateOf(Offset.Zero) }      // −1…1 (y 위 +)
    var active by remember { mutableStateOf(false) }
    LaunchedEffect(active, speed) {
        if (!active) return@LaunchedEffect
        while (true) {
            val v = knob.y; val w = knob.x
            var l = v + w; var r = v - w
            val m = max(1f, max(abs(l), abs(r))); l /= m; r /= m
            val dead = hypot(knob.x, knob.y) < 0.12f
            val li = if (dead) 0 else (l * speed).roundToInt(); val ri = if (dead) 0 else (r * speed).roundToInt()
            RobotLink.send("D,A,$li,$ri", quiet = true)
            delay(120)
        }
    }
    Canvas(
        Modifier.size(size).pointerInput(enabled) {
            if (!enabled) return@pointerInput
            awaitEachGesture {
                val down = awaitFirstDown(); down.consume()
                val rad = this.size.width / 2f
                fun upd(p: Offset) {
                    val d = Offset((p.x - rad) / (rad * 0.78f), -(p.y - rad) / (rad * 0.78f))
                    val n = hypot(d.x, d.y)
                    knob = if (n > 1f) d / n else d
                }
                upd(down.position); active = true
                while (true) {
                    val ev = awaitPointerEvent()
                    val c = ev.changes.firstOrNull { it.id == down.id } ?: break
                    c.consume()
                    if (!c.pressed) break
                    upd(c.position)
                }
                active = false; knob = Offset.Zero
                RobotLink.send("D,S,0", quiet = true)
            }
        },
    ) {
        val rad = this.size.minDimension / 2
        val c = Offset(rad, rad)
        drawCircle(if (enabled) Pale else Color(0xFFEEEEEE), rad, c)
        drawCircle(if (enabled) Navy.copy(alpha = 0.35f) else Gray.copy(alpha = 0.3f), rad - 2.dp.toPx(), c, style = Stroke(2.dp.toPx()))
        drawCircle(Gray.copy(alpha = 0.25f), rad * 0.12f, c)
        val rr = rad * 0.78f
        drawLine(Gray.copy(alpha = 0.3f), Offset(c.x, c.y - rr), Offset(c.x, c.y + rr), 1.dp.toPx())
        drawLine(Gray.copy(alpha = 0.3f), Offset(c.x - rr, c.y), Offset(c.x + rr, c.y), 1.dp.toPx())
        val k = Offset(c.x + knob.x * rr, c.y - knob.y * rr)
        drawCircle(if (!enabled) Gray else if (active) Orange else Navy, rad * 0.26f, k)
        drawCircle(Color.White.copy(alpha = 0.35f), rad * 0.12f, k - Offset(rad * 0.06f, rad * 0.06f))
    }
}

/** 로봇 상태 한눈에: 모드·상태, 다리, 이동 방식, 높이, 기울기, 가스, 초음파. */
@Composable
fun StatusPanel(modifier: Modifier = Modifier, sonar: Boolean = true, sonarHeight: Dp = 170.dp) {
    val tm by RobotLink.telem.collectAsState()
    val bt by RobotLink.bt.collectAsState()
    val legs by RobotLink.legs.collectAsState()
    val rcfg by RobotLink.cfg.collectAsState()
    val on = bt == RobotLink.Conn.ON
    val t = if (on) tm else null
    Column(modifier, verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Text(if (t != null) Proto.modeKo(t.mode) else if (on) "상태 줄 기다리는 중" else "연결 안 됨", fontSize = 24.sp, fontWeight = FontWeight.Bold, color = Navy)
        Text(if (t != null) (if (t.state == "-") "명령 기다리는 중" else Proto.stateKo(t.state)) else "-", fontSize = 15.sp, color = Ink)
        Row {
            MiniStat("다리", Proto.legsKo(if (on) legs else null), if (on && legs == 0) Orange else Ink)
            MiniStat("이동 방식", if (t != null) (if (t.walk) "4족 보행" else "바퀴") else "-")
        }
        Row {
            MiniStat("높이", if (t != null) "${t.hMm} mm" else "-")
            MiniStat("피치 · 롤", if (t != null) "%.1f° · %.1f°".format(t.pitch, t.roll) else "-", if (t != null && t.tilt > 8f) Orange else Ink)
        }
        Row {
            val thr = rcfg?.gas ?: 150
            MiniStat("가스", if (t != null) "${t.gas.roundToInt()} / $thr ppm" else "-", if (t != null && t.gas >= thr) Red else Ink)
            MiniStat("앞 F", cmText(t?.f ?: -1))
        }
        if (sonar) SonarView(t?.f ?: -1, t?.fl ?: -1, t?.fr ?: -1, t?.l ?: -1, t?.r ?: -1, Modifier.fillMaxWidth().size(width = 10.dp, height = sonarHeight))
    }
}
