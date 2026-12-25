package dev.parksuho.quad

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import android.content.pm.PackageManager
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.os.Build
import android.os.SystemClock
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.BufferedReader
import java.io.IOException
import java.io.InputStreamReader
import java.net.InetSocketAddress
import java.net.Socket
import java.net.SocketTimeoutException
import java.util.UUID
import java.util.concurrent.ConcurrentHashMap

/**
 * 로봇 연결 두 개.
 *  - Wi-Fi TCP (기본 192.168.4.1:3333): 명령·상태 줄·설정·이벤트 전부.
 *  - 블루투스 SPP (QUAD-ESP32-ALARM): 가스 경보만 받음.
 * 화면은 아래 StateFlow 들을 구독한다.
 */
object RobotLink {
    enum class Conn { OFF, CONNECTING, ON }
    enum class Kind { INFO, EVENT, ALARM, ERROR, SENT }
    data class LogLine(val time: Long, val text: String, val kind: Kind)
    data class Alarm(val time: Long, val line: String, val gas: Int?, val door: Int?, val via: String)
    data class PingResult(val sent: Int, val got: Int, val avgMs: Int, val maxMs: Int)

    private val SPP: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
    private const val GAS_HIST = 300                     // 5 Hz × 60 s

    private lateinit var app: Context
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    val wifi = MutableStateFlow(Conn.OFF)
    val bt = MutableStateFlow(Conn.OFF)
    val telem = MutableStateFlow<Telem?>(null)
    val cfg = MutableStateFlow<RobotCfg?>(null)
    val log = MutableStateFlow<List<LogLine>>(emptyList())
    val alarm = MutableStateFlow<Alarm?>(null)
    val gasHist = MutableStateFlow<List<Float>>(emptyList())
    val raw = MutableStateFlow<String?>(null)
    val xt = MutableStateFlow<List<String>>(emptyList())
    val net = MutableStateFlow<String?>(null)
    val ping = MutableStateFlow<PingResult?>(null)
    val pinging = MutableStateFlow(false)
    val lastRx = MutableStateFlow(0L)

    @Volatile var wantWifi = false; private set
    @Volatile var wantBt = false; private set
    private var tcpJob: Job? = null
    private var btJob: Job? = null
    @Volatile private var sock: Socket? = null
    @Volatile private var btSock: BluetoothSocket? = null
    private val outQ = Channel<String>(64)
    @Volatile private var pendingSync = false
    private val pingSent = ConcurrentHashMap<Int, Long>()
    private val pingRtt = java.util.Collections.synchronizedList(ArrayList<Long>())
    private var lastAlarmLine: String? = null

    fun init(ctx: Context) {
        if (::app.isInitialized) return
        app = ctx.applicationContext
        Notify.channels(app)
    }

    // ------------------------------------------------------------------ Wi-Fi
    fun connectWifi() {
        wantWifi = true
        if (tcpJob?.isActive != true) tcpJob = scope.launch { tcpLoop() }
        LinkService.update(app)
    }

    fun disconnectWifi() {
        wantWifi = false
        tcpJob?.cancel()
        tcpJob = null
        closeSock()
        wifi.value = Conn.OFF
        addLog("Wi-Fi 연결 끊음", Kind.INFO)
        LinkService.update(app)
    }

    private fun closeSock() {
        try { sock?.close() } catch (_: Exception) {}
        sock = null
    }

    /** 공유기 없는 로봇 AP 에 붙으면 안드로이드가 모바일 데이터로 보낼 수 있어서 Wi-Fi 네트워크에 묶어서 연다. */
    @Suppress("DEPRECATION")
    private fun openSocket(host: String, port: Int): Socket {
        val cm = app.getSystemService(ConnectivityManager::class.java)
        val wifiNet = cm?.allNetworks?.firstOrNull { cm.getNetworkCapabilities(it)?.hasTransport(NetworkCapabilities.TRANSPORT_WIFI) == true }
        val s = wifiNet?.socketFactory?.createSocket() ?: Socket()
        s.tcpNoDelay = true
        s.soTimeout = 6000                                  // 상태 줄 5 Hz. 간섭 점검(X) 중엔 로봇이 3 s 쯤 멈춤
        s.connect(InetSocketAddress(host, port), 4000)
        return s
    }

    private suspend fun tcpLoop() {
        var failLogged = false
        while (currentCoroutineContext().isActive && wantWifi) {
            wifi.value = Conn.CONNECTING
            val host = Prefs.host(app)
            val port = Prefs.port(app)
            try {
                val s = openSocket(host, port)
                sock = s
                while (outQ.tryReceive().isSuccess) { /* 끊겨 있던 동안 쌓인 명령은 버림 */ }
                wifi.value = Conn.ON
                failLogged = false
                pendingSync = true
                addLog("Wi-Fi 연결: $host:$port", Kind.INFO)
                coroutineScope {
                    val writer = launch {
                        val out = s.getOutputStream()
                        for (line in outQ) {
                            out.write((line + "\n").toByteArray(Charsets.UTF_8))
                            out.flush()
                        }
                    }
                    val rd = BufferedReader(InputStreamReader(s.getInputStream(), Charsets.UTF_8))
                    try {
                        while (isActive) {
                            val line = try {
                                rd.readLine()
                            } catch (e: SocketTimeoutException) {
                                throw IOException("6 초 동안 받은 것이 없음")
                            } ?: throw IOException("로봇이 연결을 닫음")
                            handle(line.trim(), "Wi-Fi")
                        }
                    } finally {
                        writer.cancel()
                    }
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                if (wifi.value == Conn.ON || !failLogged) addLog("Wi-Fi 연결 안 됨: ${e.message ?: e.javaClass.simpleName}", Kind.ERROR)
                failLogged = true
            }
            closeSock()
            if (!wantWifi) break
            wifi.value = Conn.CONNECTING
            delay(2000)
        }
        if (!wantWifi) wifi.value = Conn.OFF
    }

    fun connected() = wifi.value == Conn.ON

    /** 한 줄 명령. 연결이 없으면 false. quiet 면 기록에 안 남김 (수동 조작·핑). */
    fun send(line: String, quiet: Boolean = false): Boolean {
        if (sock == null || wifi.value != Conn.ON) return false
        val ok = outQ.trySend(line).isSuccess
        if (ok && !quiet) addLog("→ $line", Kind.SENT)
        return ok
    }

    /** 앱에 저장한 설정을 로봇에 보냄 (요구사항: 앱이 켜지면 저장값으로 로봇 초기 설정). */
    fun syncSettings() {
        val c = Prefs.cfg(app)
        listOf("C,G,${c.gas}", "C,R,${c.drefMm}", "C,V,${c.vPct}", "H,${c.hMm}", "W,${if (c.walk) 1 else 0}", "C,A")
            .forEach { send(it, quiet = true) }
        addLog("앱 설정을 로봇에 보냄 (가스 ${c.gas} ppm, 벽 ${c.drefMm} mm, 속도 ${c.vPct} %, ${if (c.walk) "걷기" else "바퀴"}, 높이 ${c.hMm} mm)", Kind.INFO)
    }

    // ------------------------------------------------------------------ 받은 줄
    private fun handle(line: String, via: String) {
        if (line.isEmpty()) return
        lastRx.value = SystemClock.elapsedRealtime()
        when {
            line.startsWith("T,") -> Proto.telem(line)?.let { t ->
                telem.value = t
                gasHist.update { (it + t.gas).takeLast(GAS_HIST) }
                if (pendingSync) {
                    pendingSync = false
                    if (t.mode == "IDLE") syncSettings() else addLog("로봇이 ${Proto.modeKo(t.mode)} 중이라 설정 동기화는 건너뜀", Kind.INFO)
                }
            }
            line.startsWith("CFG,") -> { cfg.value = Proto.cfg(line); addLog(line, Kind.INFO) }
            line.startsWith("GAS_ALERT") -> raiseAlarm(line, via)
            line.startsWith("PONG,") -> {
                val k = line.substringAfter(',').trim().toIntOrNull()
                if (k != null) pingSent.remove(k)?.let { pingRtt.add(SystemClock.elapsedRealtime() - it) }
            }
            line.startsWith("RAW,") -> { raw.value = line; addLog(line, Kind.INFO) }
            line.startsWith("XT,") -> { xt.update { it + line }; addLog(line, Kind.INFO) }
            line.startsWith("NET,") -> { net.value = line; addLog(line, Kind.INFO) }
            line.startsWith("ERR") -> addLog(line, Kind.ERROR)
            line.startsWith("EV,") || line.startsWith("DOOR") || line.startsWith("STEP") || line.startsWith("MAZE") -> addLog(line, Kind.EVENT)
            line.startsWith("ACK,H,") -> { addLog(line, Kind.INFO) }
            else -> addLog(line, Kind.INFO)
        }
    }

    private fun raiseAlarm(line: String, via: String) {
        synchronized(this) {
            if (line == lastAlarmLine) return                   // 같은 경보를 Wi-Fi 와 블루투스로 두 번 받음
            lastAlarmLine = line
        }
        val m = Proto.kv(line)
        val a = Alarm(System.currentTimeMillis(), line, m["gas"]?.toFloatOrNull()?.toInt(), m["door"]?.toIntOrNull(), via)
        alarm.value = a
        addLog("가스 경보 ($via): $line", Kind.ALARM)
        val where = a.door?.takeIf { it > 0 }?.let { "문 $it 에서 " } ?: ""
        Notify.alarm(app, "가스 누출 경보", "${where}가스 ${a.gas ?: "?"} ppm 감지 ($via 수신). 로봇은 멈췄습니다.")
    }

    fun ackAlarm() {
        alarm.value = null
        Notify.clearAlarm(app)
    }

    fun testAlarm() = raiseAlarm("GAS_ALERT,t=0.0,door=0,after_door=0,gas=0,test=${System.currentTimeMillis()}", "시험")

    // ------------------------------------------------------------------ 블루투스 (경보만)
    fun hasBtPerm(): Boolean = Build.VERSION.SDK_INT < 31 ||
        app.checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED

    @SuppressLint("MissingPermission")
    fun pairedDevices(): List<Pair<String, String>> {
        if (!hasBtPerm()) return emptyList()
        val ad = app.getSystemService(BluetoothManager::class.java)?.adapter ?: return emptyList()
        return try {
            ad.bondedDevices.map { (it.name ?: it.address) to it.address }.sortedBy { if (it.first.startsWith("QUAD")) 0 else 1 }
        } catch (_: SecurityException) {
            emptyList()
        }
    }

    fun connectBt() {
        val mac = Prefs.btMac(app) ?: run { addLog("경보 받을 블루투스 기기를 먼저 고르세요", Kind.ERROR); return }
        wantBt = true
        if (btJob?.isActive != true) btJob = scope.launch { btLoop(mac) }
        LinkService.update(app)
    }

    fun disconnectBt() {
        wantBt = false
        btJob?.cancel()
        btJob = null
        try { btSock?.close() } catch (_: Exception) {}
        btSock = null
        bt.value = Conn.OFF
        LinkService.update(app)
    }

    @SuppressLint("MissingPermission")
    private suspend fun btLoop(mac: String) {
        val ad = app.getSystemService(BluetoothManager::class.java)?.adapter
        if (ad == null) {
            addLog("이 휴대폰에 블루투스가 없음", Kind.ERROR); bt.value = Conn.OFF; return
        }
        var failLogged = false
        while (currentCoroutineContext().isActive && wantBt) {
            bt.value = Conn.CONNECTING
            var s: BluetoothSocket? = null
            try {
                if (!hasBtPerm()) throw IOException("블루투스 권한 없음")
                if (!ad.isEnabled) throw IOException("블루투스가 꺼져 있음")
                val dev = ad.getRemoteDevice(mac)
                s = dev.createRfcommSocketToServiceRecord(SPP)
                btSock = s
                s.connect()
                bt.value = Conn.ON
                failLogged = false
                addLog("블루투스 경보 채널 연결: ${dev.name ?: mac}", Kind.INFO)
                val rd = BufferedReader(InputStreamReader(s.inputStream, Charsets.UTF_8))
                while (currentCoroutineContext().isActive) {
                    val line = rd.readLine() ?: throw IOException("로봇이 연결을 닫음")
                    if (line.trim().startsWith("GAS_ALERT")) raiseAlarm(line.trim(), "블루투스")
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                if (bt.value == Conn.ON || !failLogged) addLog("블루투스 연결 안 됨: ${e.message ?: e.javaClass.simpleName}", Kind.ERROR)
                failLogged = true
            }
            try { s?.close() } catch (_: Exception) {}
            btSock = null
            if (!wantBt) break
            bt.value = Conn.CONNECTING
            delay(5000)
        }
        if (!wantBt) bt.value = Conn.OFF
    }

    // ------------------------------------------------------------------ 유틸리티
    fun runPing(n: Int = 20) {
        if (!connected() || pinging.value) return
        scope.launch {
            pinging.value = true
            pingSent.clear(); pingRtt.clear(); ping.value = null
            for (k in 1..n) {
                pingSent[k] = SystemClock.elapsedRealtime()
                send("P,$k", quiet = true)
                delay(100)
            }
            delay(1500)
            val r = synchronized(pingRtt) { pingRtt.toList() }
            ping.value = PingResult(n, r.size, if (r.isEmpty()) -1 else r.average().toInt(), r.maxOrNull()?.toInt() ?: -1)
            pinging.value = false
        }
    }

    fun runInterference() {
        xt.value = emptyList()
        send("X")
    }

    fun addLog(text: String, kind: Kind) {
        log.update { (it + LogLine(System.currentTimeMillis(), text, kind)).takeLast(300) }
    }
}
