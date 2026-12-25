package dev.parksuho.quad.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.KeyboardArrowDown
import androidx.compose.material.icons.filled.KeyboardArrowLeft
import androidx.compose.material.icons.filled.KeyboardArrowRight
import androidx.compose.material.icons.filled.KeyboardArrowUp
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import dev.parksuho.quad.Prefs
import dev.parksuho.quad.Proto
import dev.parksuho.quad.RobotLink
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.roundToInt

@Composable
private fun NotConnected() {
    SectionCard("로봇에 연결되지 않았습니다") {
        Text("휴대폰 Wi-Fi 를 QUAD-ESP32 (비밀번호 quad1234) 에 연결한 뒤 설정 탭에서 연결을 누르세요.", color = Ink)
    }
}

// ============================================================ 주행
@Composable
fun RunScreen() {
    val tm by RobotLink.telem.collectAsState()
    val wifi by RobotLink.wifi.collectAsState()
    val rcfg by RobotLink.cfg.collectAsState()
    val ctx = LocalContext.current
    val on = wifi == RobotLink.Conn.ON
    val t = tm
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        if (!on) NotConnected()
        SectionCard("현재 상태") {
            Text(if (t != null && on) Proto.modeKo(t.mode) else "-", fontSize = 28.sp, fontWeight = FontWeight.Bold, color = Navy)
            Text(if (t != null && on) Proto.stateKo(t.state) else "상태 줄 없음", fontSize = 16.sp)
            val thr = rcfg?.gas ?: Prefs.cfg(ctx).gas
            Row {
                MiniStat("지나온 문", if (t != null) "${t.door}" else "-")
                MiniStat("가스", if (t != null) "${t.gas.roundToInt()} / $thr ppm" else "-", if (t != null && t.gas >= thr) Red else Ink)
                MiniStat("이동 방식", if (t != null) (if (t.walk) "4족 보행" else "바퀴") else "-")
            }
            Row {
                MiniStat("앞 F", cmText(t?.f ?: -1))
                MiniStat("오른 R", cmText(t?.r ?: -1))
                MiniStat("기울기", if (t != null) "%.1f°".format(t.tilt) else "-")
            }
        }
        Button(
            onClick = { RobotLink.send("M,C") },
            enabled = on,
            modifier = Modifier.fillMaxWidth().height(68.dp),
            shape = RoundedCornerShape(14.dp),
        ) { Text("대회 코스 주행", fontSize = 21.sp, fontWeight = FontWeight.Bold) }
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            OutlinedButton(onClick = { RobotLink.send("M,Z") }, enabled = on, modifier = Modifier.weight(1f).height(54.dp)) {
                Text("미로 모드", fontSize = 16.sp)
            }
            OutlinedButton(onClick = { RobotLink.send("M,I") }, enabled = on, modifier = Modifier.weight(1f).height(54.dp)) {
                Text("대기 (멈춤)", fontSize = 16.sp)
            }
        }
        SectionCard("이동 방식") {
            ChoiceRow(listOf("4족 보행", "바퀴"), if (t?.walk == true) 0 else 1, enabled = on) {
                RobotLink.send(if (it == 0) "W,1" else "W,0")
            }
            Text("코스 주행에서도 이 방식으로 갑니다. 턱은 어느 쪽이든 다리와 바퀴를 섞어 넘습니다.", fontSize = 13.sp, color = Gray)
        }
    }
}

// ============================================================ 수동
@Composable
fun ManualScreen() {
    val tm by RobotLink.telem.collectAsState()
    val wifi by RobotLink.wifi.collectAsState()
    val ctx = LocalContext.current
    val on = wifi == RobotLink.Conn.ON
    val manual = on && tm?.mode == "MANUAL"
    var speed by remember { mutableFloatStateOf(Prefs.speed(ctx).toFloat()) }
    var height by remember { mutableFloatStateOf(Prefs.cfg(ctx).hMm.toFloat()) }
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        if (!on) NotConnected()
        if (!manual) {
            Button(onClick = { RobotLink.send("M,M") }, enabled = on, modifier = Modifier.fillMaxWidth().height(56.dp)) {
                Text("수동 모드 시작", fontSize = 18.sp, fontWeight = FontWeight.Bold)
            }
        }
        SectionCard("이동 방식") {
            ChoiceRow(listOf("4족 보행", "바퀴"), if (tm?.walk == true) 0 else 1, enabled = on) {
                RobotLink.send(if (it == 0) "W,1" else "W,0")
            }
        }
        SectionCard(if (manual) "조종 (누르고 있는 동안 움직임)" else "조종 (수동 모드에서 켜짐)") {
            val sp = speed.roundToInt()
            Column(Modifier.fillMaxWidth(), horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.spacedBy(8.dp)) {
                HoldButton(Icons.Filled.KeyboardArrowUp, "전진", 'F', sp, manual)
                Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    HoldButton(Icons.Filled.KeyboardArrowLeft, "좌회전", 'L', sp, manual)
                    Box(Modifier.size(92.dp), contentAlignment = Alignment.Center) {
                        Text("$sp %", fontSize = 18.sp, fontWeight = FontWeight.Bold, color = if (manual) Navy else Gray)
                    }
                    HoldButton(Icons.Filled.KeyboardArrowRight, "우회전", 'R', sp, manual)
                }
                HoldButton(Icons.Filled.KeyboardArrowDown, "후진", 'B', sp, manual)
            }
            Text("속도 $sp %", fontSize = 14.sp)
            Slider(value = speed, onValueChange = { speed = it }, valueRange = 20f..100f, steps = 15,
                onValueChangeFinished = { Prefs.setSpeed(ctx, speed.roundToInt()) })
        }
        SectionCard("몸 높이") {
            val h = height.roundToInt()
            Row {
                MiniStat("설정", "$h mm")
                MiniStat("지금", if (tm != null) "${tm!!.hMm} mm" else "-")
            }
            Slider(value = height, onValueChange = { height = it }, valueRange = Proto.H_MIN.toFloat()..Proto.H_MAX.toFloat(),
                onValueChangeFinished = {
                    val v = height.roundToInt()
                    Prefs.setCfg(ctx, Prefs.cfg(ctx).copy(hMm = v))
                    RobotLink.send("H,$v")
                })
            Text("바퀴 주행 자세에서 적용됩니다 (${Proto.H_MIN}–${Proto.H_MAX} mm).", fontSize = 13.sp, color = Gray)
        }
        SectionCard("센서") {
            val t = tm
            Row {
                MiniStat("앞 F", cmText(t?.f ?: -1))
                MiniStat("왼 L", cmText(t?.l ?: -1))
                MiniStat("오른 R", cmText(t?.r ?: -1))
            }
            Row {
                MiniStat("가스", if (t != null) "${t.gas.roundToInt()} ppm" else "-")
                MiniStat("피치", if (t != null) "%.1f°".format(t.pitch) else "-")
                MiniStat("롤", if (t != null) "%.1f°".format(t.roll) else "-")
            }
        }
    }
}

/** 누르고 있는 동안 0.15 s 마다 D 명령 (로봇은 0.5 s 안에 다음 명령이 없으면 멈춤), 떼면 D,S. */
@Composable
private fun HoldButton(icon: ImageVector, desc: String, dir: Char, speed: Int, enabled: Boolean) {
    val scope = rememberCoroutineScope()
    var pressed by remember { mutableStateOf(false) }
    Box(
        Modifier.size(92.dp).clip(RoundedCornerShape(18.dp))
            .background(if (!enabled) Pale else if (pressed) Orange else Navy)
            .pointerInput(enabled, speed, dir) {
                detectTapGestures(onPress = {
                    if (!enabled) return@detectTapGestures
                    pressed = true
                    val job = scope.launch {
                        while (isActive) {
                            RobotLink.send("D,$dir,$speed", quiet = true)
                            delay(150)
                        }
                    }
                    tryAwaitRelease()
                    job.cancel()
                    pressed = false
                    RobotLink.send("D,S,0", quiet = true)
                })
            },
        contentAlignment = Alignment.Center,
    ) {
        Icon(icon, contentDescription = desc, tint = if (enabled) Color.White else Gray, modifier = Modifier.size(56.dp))
    }
}

// ============================================================ 모니터
@Composable
fun MonitorScreen() {
    val tm by RobotLink.telem.collectAsState()
    val wifi by RobotLink.wifi.collectAsState()
    val hist by RobotLink.gasHist.collectAsState()
    val rcfg by RobotLink.cfg.collectAsState()
    val lastRx by RobotLink.lastRx.collectAsState()
    val log by RobotLink.log.collectAsState()
    val ctx = LocalContext.current
    var now by remember { mutableLongStateOf(android.os.SystemClock.elapsedRealtime()) }
    LaunchedEffect(Unit) {
        while (true) { now = android.os.SystemClock.elapsedRealtime(); delay(500) }
    }
    val t = tm
    val on = wifi == RobotLink.Conn.ON
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        if (!on) NotConnected()
        SectionCard("상태") {
            Row {
                MiniStat("모드", if (t != null) Proto.modeKo(t.mode) else "-")
                MiniStat("로봇 시간", if (t != null) "%.1f s".format(t.t) else "-")
                val age = if (lastRx == 0L) -1L else now - lastRx
                MiniStat("마지막 수신", if (age < 0) "-" else "${age} ms 전", if (age > 1000) Orange else Ink)
            }
            Text(if (t != null) Proto.stateKo(t.state) else "-", fontSize = 15.sp)
            Row {
                MiniStat("지나온 문", if (t != null) "${t.door}" else "-")
                MiniStat("이동 방식", if (t != null) (if (t.walk) "4족 보행" else "바퀴") else "-")
                MiniStat("몸 높이", if (t != null) "${t.hMm} mm" else "-")
            }
        }
        SectionCard("초음파 (위에서 본 모습, cm)") {
            SonarView(t?.f ?: -1, t?.fl ?: -1, t?.fr ?: -1, t?.l ?: -1, t?.r ?: -1)
            if (t != null && !t.full) Text("펌웨어가 예전 상태 줄이라 F·R 만 옵니다.", fontSize = 12.sp, color = Orange)
        }
        SectionCard("자세 (IMU)") {
            AttitudeView(t?.yaw ?: 0, t?.pitch ?: 0f, t?.roll ?: 0f)
            Row {
                MiniStat("방향", if (t != null) "${t.yaw}°" else "-")
                MiniStat("피치 (코 들림 +)", if (t != null) "%.1f°".format(t.pitch) else "-")
                MiniStat("롤 (오른쪽 내려감 +)", if (t != null) "%.1f°".format(t.roll) else "-")
            }
            MiniStatRow("기울기", if (t != null) "%.1f° (3° 넘으면 험지 감속)".format(t.tilt) else "-")
        }
        SectionCard("정강이 IR (100 = 면에 닿음)") {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceEvenly) {
                VBar("왼", t?.irL ?: 0, 150, warnAt = 10)
                VBar("오른", t?.irR ?: 0, 150, warnAt = 10)
            }
        }
        SectionCard("가스 (MQ2 두 개 중 큰 값)") {
            val thr = rcfg?.gas ?: Prefs.cfg(ctx).gas
            Text(if (t != null) "${t.gas.roundToInt()} ppm" else "-", fontSize = 26.sp, fontWeight = FontWeight.Bold,
                color = if (t != null && t.gas >= thr) Red else Navy)
            GasChart(hist, thr)
        }
        SectionCard("바퀴 출력") {
            CenterBar("왼쪽", t?.wheelL ?: 0)
            CenterBar("오른쪽", t?.wheelR ?: 0)
        }
        SectionCard("기록 (최근 60 줄)") {
            val fmt = remember { SimpleDateFormat("HH:mm:ss", Locale.KOREA) }
            if (log.isEmpty()) Text("아직 없음", color = Gray)
            log.takeLast(60).asReversed().forEach { l ->
                val c = when (l.kind) {
                    RobotLink.Kind.ALARM, RobotLink.Kind.ERROR -> Red
                    RobotLink.Kind.EVENT -> Orange
                    RobotLink.Kind.SENT -> Navy
                    RobotLink.Kind.INFO -> Ink
                }
                Text("${fmt.format(Date(l.time))}  ${l.text}", fontSize = 12.sp, color = c)
            }
        }
        Spacer(Modifier.height(8.dp))
    }
}

@Composable
private fun MiniStatRow(k: String, v: String) {
    Row { MiniStat(k, v) }
}
