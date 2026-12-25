package dev.parksuho.quad.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.KeyboardArrowUp
import androidx.compose.material.icons.filled.List
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.NavigationBar
import androidx.compose.material3.NavigationBarItem
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import dev.parksuho.quad.Proto
import dev.parksuho.quad.RobotLink
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

@Composable
fun App() {
    val tabs = listOf("주행" to Icons.Filled.PlayArrow, "수동" to Icons.Filled.KeyboardArrowUp, "모니터" to Icons.Filled.List, "설정" to Icons.Filled.Settings)
    var tab by rememberSaveable { mutableIntStateOf(0) }
    val alarm by RobotLink.alarm.collectAsState()
    Scaffold(
        topBar = { TopBar() },
        bottomBar = {
            NavigationBar(containerColor = Color.White) {
                tabs.forEachIndexed { i, (label, icon) ->
                    NavigationBarItem(selected = tab == i, onClick = { tab = i }, icon = { Icon(icon, contentDescription = label) }, label = { Text(label) })
                }
            }
        },
        containerColor = Back,
    ) { pad ->
        Box(Modifier.fillMaxSize().padding(pad)) {
            when (tab) {
                0 -> RunScreen()
                1 -> ManualScreen()
                2 -> MonitorScreen()
                else -> SettingsScreen()
            }
            alarm?.let { AlarmBanner(it, Modifier.align(Alignment.TopCenter)) }
        }
    }
}

@Composable
private fun TopBar() {
    val wifi by RobotLink.wifi.collectAsState()
    val bt by RobotLink.bt.collectAsState()
    val tm by RobotLink.telem.collectAsState()
    Surface(color = Navy, contentColor = Color.White) {
        Row(
            Modifier.fillMaxWidth().statusBarsPadding().padding(horizontal = 14.dp, vertical = 10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(3.dp)) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text("QUAD 조종", fontWeight = FontWeight.Bold, fontSize = 18.sp)
                    if (wifi == RobotLink.Conn.ON && tm != null) {
                        Spacer(Modifier.width(10.dp))
                        Text(Proto.modeKo(tm!!.mode), fontSize = 14.sp)
                    }
                }
                Row {
                    StatusDot("Wi-Fi", wifi)
                    Spacer(Modifier.width(12.dp))
                    StatusDot("경보 BT", bt)
                }
            }
            Button(
                onClick = { RobotLink.send("E") },
                enabled = wifi == RobotLink.Conn.ON,
                colors = ButtonDefaults.buttonColors(containerColor = Red, contentColor = Color.White,
                    disabledContainerColor = Color.White.copy(alpha = 0.25f), disabledContentColor = Color.White.copy(alpha = 0.6f)),
            ) { Text("긴급 정지", fontWeight = FontWeight.Bold, fontSize = 16.sp) }
        }
    }
}

@Composable
private fun AlarmBanner(a: RobotLink.Alarm, modifier: Modifier = Modifier) {
    val time = SimpleDateFormat("HH:mm:ss", Locale.KOREA).format(Date(a.time))
    val where = a.door?.takeIf { it > 0 }?.let { "문 $it · " } ?: ""
    Card(
        modifier.fillMaxWidth().padding(12.dp),
        colors = CardDefaults.cardColors(containerColor = Red, contentColor = Color.White),
        elevation = CardDefaults.cardElevation(8.dp),
    ) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("가스 누출 경보", fontWeight = FontWeight.Bold, fontSize = 24.sp)
            Text("${where}가스 ${a.gas ?: "?"} ppm · $time · ${a.via} 수신", fontSize = 16.sp)
            Text(a.line, fontSize = 12.sp, color = Color.White.copy(alpha = 0.8f))
            Button(
                onClick = { RobotLink.ackAlarm() },
                colors = ButtonDefaults.buttonColors(containerColor = Color.White, contentColor = Red),
            ) { Text("확인", fontWeight = FontWeight.Bold) }
        }
    }
}
