package dev.parksuho.quad.ui

import android.Manifest
import android.os.Build
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import dev.parksuho.quad.Prefs
import dev.parksuho.quad.Proto
import dev.parksuho.quad.RobotCfg
import dev.parksuho.quad.RobotLink
import kotlin.math.roundToInt

@Composable
fun SettingsScreen() {
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        WifiCard()
        BtCard()
        RobotCfgCard()
        UtilCard()
        Spacer(Modifier.height(8.dp))
    }
}

@Composable
private fun WifiCard() {
    val ctx = LocalContext.current
    val wifi by RobotLink.wifi.collectAsState()
    var host by remember { mutableStateOf(Prefs.host(ctx)) }
    var port by remember { mutableStateOf(Prefs.port(ctx).toString()) }
    SectionCard("Wi-Fi 연결 (제어 · 모니터링)") {
        Text("휴대폰 Wi-Fi 를 로봇 AP QUAD-ESP32 (비밀번호 quad1234) 에 연결하세요. 공유기 모드면 USB 시리얼 NET 줄의 IP 를 넣습니다.",
            fontSize = 13.sp, color = Gray)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedTextField(host, { host = it }, label = { Text("로봇 IP") }, singleLine = true, modifier = Modifier.weight(2f),
                enabled = wifi == RobotLink.Conn.OFF)
            OutlinedTextField(port, { port = it.filter(Char::isDigit) }, label = { Text("포트") }, singleLine = true, modifier = Modifier.weight(1f),
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number), enabled = wifi == RobotLink.Conn.OFF)
        }
        Row(verticalAlignment = Alignment.CenterVertically) {
            StatusDot("Wi-Fi", wifi, onDark = false)
            Spacer(Modifier.weight(1f))
            if (wifi == RobotLink.Conn.OFF) {
                Button(onClick = {
                    Prefs.setConn(ctx, host, port.toIntOrNull() ?: 3333)
                    RobotLink.connectWifi()
                }) { Text("연결") }
            } else {
                OutlinedButton(onClick = { RobotLink.disconnectWifi() }) { Text("끊기") }
            }
        }
    }
}

@Composable
private fun BtCard() {
    val ctx = LocalContext.current
    val bt by RobotLink.bt.collectAsState()
    var refresh by remember { mutableIntStateOf(0) }
    var selected by remember { mutableStateOf(Prefs.btMac(ctx)) }
    val permLauncher = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { refresh++ }
    SectionCard("가스 경보 (블루투스)") {
        Text("로봇은 블루투스로 가스 경보만 보냅니다. 휴대폰 블루투스 설정에서 QUAD-ESP32-ALARM 을 먼저 페어링하세요. 연결해 두면 앱이 뒤에 있어도 알림이 울립니다.",
            fontSize = 13.sp, color = Gray)
        if (!RobotLink.hasBtPerm() && Build.VERSION.SDK_INT >= 31) {
            Button(onClick = { permLauncher.launch(Manifest.permission.BLUETOOTH_CONNECT) }) { Text("블루투스 권한 허용") }
        } else {
            val devices = remember(refresh) { RobotLink.pairedDevices() }
            if (devices.isEmpty()) Text("페어링된 기기가 없습니다.", color = Orange)
            devices.forEach { (name, mac) ->
                Row(
                    Modifier.fillMaxWidth().clickable(enabled = bt == RobotLink.Conn.OFF) { selected = mac; Prefs.setBt(ctx, mac, name) },
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    RadioButton(selected = selected == mac, onClick = { selected = mac; Prefs.setBt(ctx, mac, name) }, enabled = bt == RobotLink.Conn.OFF)
                    Column {
                        Text(name, fontWeight = FontWeight.SemiBold)
                        Text(mac, fontSize = 12.sp, color = Gray)
                    }
                }
            }
            TextButton(onClick = { refresh++ }) { Text("목록 새로고침") }
        }
        Row(verticalAlignment = Alignment.CenterVertically) {
            StatusDot("경보 BT", bt, onDark = false)
            Spacer(Modifier.weight(1f))
            OutlinedButton(onClick = { RobotLink.testAlarm() }) { Text("알림 시험") }
            Spacer(Modifier.padding(4.dp))
            if (bt == RobotLink.Conn.OFF) {
                Button(onClick = { RobotLink.connectBt() }, enabled = selected != null) { Text("연결") }
            } else {
                OutlinedButton(onClick = { RobotLink.disconnectBt() }) { Text("끊기") }
            }
        }
    }
}

@Composable
private fun RobotCfgCard() {
    val ctx = LocalContext.current
    val wifi by RobotLink.wifi.collectAsState()
    val rcfg by RobotLink.cfg.collectAsState()
    val on = wifi == RobotLink.Conn.ON
    val start = remember { Prefs.cfg(ctx) }
    var gas by remember { mutableFloatStateOf(start.gas.toFloat()) }
    var dref by remember { mutableFloatStateOf(start.drefMm.toFloat()) }
    var v by remember { mutableFloatStateOf(start.vPct.toFloat()) }
    var walk by remember { mutableStateOf(start.walk) }
    var h by remember { mutableFloatStateOf(start.hMm.toFloat()) }
    fun save() = Prefs.setCfg(ctx, RobotCfg(gas.roundToInt(), dref.roundToInt(), v.roundToInt(), walk, h.roundToInt()))
    SectionCard("로봇 설정 (앱에 저장, 연결하면 자동으로 보냄)") {
        SliderRow("가스 경보 문턱", gas, 50f..1000f, 94, "${gas.roundToInt()} ppm", { gas = it }) { save() }
        SliderRow("벽과의 거리", dref, 120f..300f, 35, "${dref.roundToInt()} mm", { dref = it }) { save() }
        SliderRow("직진 속도", v, 30f..100f, 13, "${v.roundToInt()} %", { v = it }) { save() }
        SliderRow("몸 높이 (바퀴)", h, Proto.H_MIN.toFloat()..Proto.H_MAX.toFloat(), 0, "${h.roundToInt()} mm", { h = it }) { save() }
        Text("시작 이동 방식", fontSize = 14.sp)
        ChoiceRow(listOf("4족 보행", "바퀴"), if (walk) 0 else 1) { walk = it == 0; save() }
        HorizontalDivider()
        val r = rcfg
        Text(
            if (r == null) "로봇 값: 아직 모름" else
                "로봇 값: 가스 ${r.gas} ppm · 벽 ${r.drefMm} mm · 속도 ${r.vPct} % · ${if (r.walk) "4족 보행" else "바퀴"} · ${r.hMm} mm",
            fontSize = 13.sp, color = Gray,
        )
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = { save(); RobotLink.syncSettings() }, enabled = on, modifier = Modifier.weight(1f)) { Text("지금 로봇에 보내기") }
            OutlinedButton(onClick = { RobotLink.send("C,S") }, enabled = on, modifier = Modifier.weight(1f)) { Text("로봇 플래시에 저장") }
        }
    }
}

@Composable
private fun SliderRow(
    name: String, value: Float, range: ClosedFloatingPointRange<Float>, steps: Int, text: String,
    onChange: (Float) -> Unit, onDone: () -> Unit,
) {
    Column {
        Row {
            Text(name, fontSize = 14.sp, modifier = Modifier.weight(1f))
            Text(text, fontSize = 14.sp, fontWeight = FontWeight.SemiBold, color = Navy)
        }
        Slider(value = value, onValueChange = onChange, valueRange = range, steps = steps, onValueChangeFinished = onDone)
    }
}

@Composable
private fun UtilCard() {
    val wifi by RobotLink.wifi.collectAsState()
    val tm by RobotLink.telem.collectAsState()
    val xt by RobotLink.xt.collectAsState()
    val ping by RobotLink.ping.collectAsState()
    val pinging by RobotLink.pinging.collectAsState()
    val raw by RobotLink.raw.collectAsState()
    val net by RobotLink.net.collectAsState()
    val on = wifi == RobotLink.Conn.ON
    val idle = on && tm?.mode == "IDLE"
    var askImu by remember { mutableStateOf(false) }
    SectionCard("유틸리티") {
        UtilRow("IMU 캘리브레이션", "평평한 곳에서 1 초 동안 가만히 두고 자이로 영점을 다시 잡습니다.", "보정", on) { askImu = true }
        HorizontalDivider()
        UtilRow("센서 간섭 점검", "초음파를 혼자 쏠 때와 옆 센서 바로 뒤에 쏠 때를 비교합니다 (대기 모드, 약 3 초).", "점검", idle) { RobotLink.runInterference() }
        xt.forEach { line -> Text(xtText(line), fontSize = 13.sp, color = if (line.endsWith("INTERFERE")) Red else Ink) }
        HorizontalDivider()
        UtilRow("통신 확인", "핑 20 번을 보내 왕복 시간과 손실을 잽니다.", if (pinging) "재는 중" else "핑", on && !pinging) { RobotLink.runPing() }
        ping?.let {
            Text(
                "받음 ${it.got}/${it.sent} (손실 ${(100 * (it.sent - it.got) / it.sent)} %) · 평균 ${if (it.avgMs < 0) "-" else "${it.avgMs} ms"} · 최대 ${if (it.maxMs < 0) "-" else "${it.maxMs} ms"}",
                fontSize = 13.sp, color = if (it.got < it.sent) Orange else Ink,
            )
        }
        HorizontalDivider()
        UtilRow("센서 원시값", "초음파·IR·가스·가속도·자이로 원시값 한 번 읽기.", "읽기", on) { RobotLink.send("T") }
        raw?.let { Text(rawText(it), fontSize = 13.sp) }
        HorizontalDivider()
        UtilRow("통신 상태", "로봇 IP, Wi-Fi 접속, 블루투스 경보 연결과 보낸 개수.", "읽기", on) { RobotLink.send("B") }
        net?.let { Text(it.removePrefix("NET,").replace(",", " · "), fontSize = 13.sp) }
    }
    if (askImu) {
        AlertDialog(
            onDismissRequest = { askImu = false },
            title = { Text("IMU 캘리브레이션") },
            text = { Text("로봇을 평평한 바닥에 두고 1 초 동안 건드리지 마세요.") },
            confirmButton = { TextButton(onClick = { askImu = false; RobotLink.send("Z") }) { Text("시작") } },
            dismissButton = { TextButton(onClick = { askImu = false }) { Text("취소") } },
        )
    }
}

@Composable
private fun UtilRow(name: String, desc: String, button: String, enabled: Boolean, onClick: () -> Unit) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Column(Modifier.weight(1f)) {
            Text(name, fontWeight = FontWeight.SemiBold)
            Text(desc, fontSize = 12.sp, color = Gray)
        }
        Spacer(Modifier.padding(4.dp))
        OutlinedButton(onClick = onClick, enabled = enabled) { Text(button) }
    }
}

/** XT,k,alone_cm=..,miss=a/7,after_cm=..,miss=b/7,OK */
private fun xtText(line: String): String {
    val p = line.split(',')
    val k = p.getOrNull(1)?.toIntOrNull() ?: return line
    val name = Proto.usNames.getOrElse(k) { "#$k" }
    fun v(i: Int) = p.getOrNull(i)?.substringAfter('=') ?: "?"
    val a = v(2).let { if (it == "-1") "없음" else "$it cm" }
    val b = v(4).let { if (it == "-1") "없음" else "$it cm" }
    val verdict = if (p.lastOrNull() == "INTERFERE") "간섭 있음" else "정상"
    return "$name: 혼자 $a (놓침 ${v(3)}), 옆 센서 뒤 $b (놓침 ${v(5)}) → $verdict"
}

/** RAW,F,FL,FR,L,R,irL,irR,mq0,mq1,ax,ay,az,gx,gy,gz */
private fun rawText(line: String): String {
    val p = line.split(',')
    if (p.size < 16) return line
    val us = (1..5).joinToString("  ") { "${Proto.usNames[it - 1]} ${if (p[it] == "-1") "-" else p[it] + " cm"}" }
    return "초음파: $us\nIR 원시: 왼 ${p[6]}  오른 ${p[7]}\n가스: ${p[8]} / ${p[9]} ppm\n가속도 [g]: ${p[10]}, ${p[11]}, ${p[12]}\n자이로 [°/s]: ${p[13]}, ${p[14]}, ${p[15]}"
}
