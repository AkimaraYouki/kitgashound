package dev.parksuho.quad

// 로봇 펌웨어 (arduino/mission_esp32) 한 줄 프로토콜. 형식은 README "ESP32 펌웨어" 절과 qc_robot.h telemetry() 와 같음.

/** 5 Hz 상태 줄 T. 거리는 cm (-1 = 측정 없음), IR 은 ×100 (100 = 면에 닿음). */
data class Telem(
    val t: Float = 0f,
    val mode: String = "-",
    val walk: Boolean = false,
    val state: String = "-",
    val door: Int = 0,
    val yaw: Int = 0,
    val f: Int = -1,
    val r: Int = -1,
    val irMax: Int = 0,
    val gas: Float = 0f,
    val hMm: Int = 0,
    val tilt: Float = 0f,
    val fl: Int = -1,
    val fr: Int = -1,
    val l: Int = -1,
    val irL: Int = 0,
    val irR: Int = 0,
    val pitch: Float = 0f,
    val roll: Float = 0f,
    val wheelL: Int = 0,
    val wheelR: Int = 0,
    val full: Boolean = false,
)

/** 로봇 설정. 앱에 저장해 두고 연결할 때 로봇에 보냄. */
data class RobotCfg(
    val gas: Int = 150,
    val drefMm: Int = 190,
    val vPct: Int = 65,
    val walk: Boolean = false,
    val hMm: Int = 92,
)

object Proto {
    const val H_MIN = 92
    const val H_MAX = 170

    fun telem(line: String): Telem? {
        val p = line.split(',')
        if (p.size < 13 || p[0] != "T") return null
        fun i(k: Int, d: Int = -1) = p.getOrNull(k)?.trim()?.toIntOrNull() ?: d
        fun f(k: Int) = p.getOrNull(k)?.trim()?.toFloatOrNull() ?: 0f
        return Telem(
            t = i(1, 0) / 10f, mode = p[2], walk = p[3] == "1", state = p[4], door = i(5, 0), yaw = i(6, 0),
            f = i(7), r = i(8), irMax = i(9, 0), gas = f(10), hMm = i(11, 0), tilt = i(12, 0) / 10f,
            fl = i(13), fr = i(14), l = i(15), irL = i(16, 0), irR = i(17, 0),
            pitch = i(18, 0) / 10f, roll = i(19, 0) / 10f, wheelL = i(20, 0), wheelR = i(21, 0), full = p.size >= 22,
        )
    }

    /** "CFG,gas=150,dref=190" 같은 줄의 키=값. */
    fun kv(line: String): Map<String, String> = line.split(',').drop(1).mapNotNull {
        val e = it.indexOf('=')
        if (e > 0) it.substring(0, e).trim() to it.substring(e + 1).trim() else null
    }.toMap()

    fun cfg(line: String): RobotCfg? {
        if (!line.startsWith("CFG,")) return null
        val m = kv(line)
        return RobotCfg(
            gas = m["gas"]?.toFloatOrNull()?.toInt() ?: return null,
            drefMm = m["dref"]?.toIntOrNull() ?: 190,
            vPct = m["v"]?.toIntOrNull() ?: 65,
            walk = m["walk"] == "1",
            hMm = m["h"]?.toIntOrNull() ?: H_MIN,
        )
    }

    fun modeKo(m: String) = when (m) {
        "IDLE" -> "대기"
        "MANUAL" -> "수동"
        "COURSE" -> "코스 주행"
        "MAZE" -> "미로"
        else -> m
    }

    private val stateKo = mapOf(
        "FOLLOW" to "벽 따라가기", "SETTLE" to "자세 안정", "DOOR_GO" to "문 앞까지", "DOOR_WAIT" to "문 가스 측정",
        "CORNER_GO" to "모서리 진입", "REACQ" to "벽 다시 찾기", "PRE" to "회전 준비", "TURN0" to "회전", "TURN" to "회전",
        "APPROACH" to "앞 막힘 판단", "AV_BACK" to "상자 회피 (후진)", "AV_SIDE" to "상자 회피 (옆으로)",
        "AV_PASS" to "상자 회피 (지나감)", "AV_RET" to "상자 회피 (복귀)", "AV_DONE" to "상자 회피 끝",
        "DT_SIDE" to "우회 (옆으로)", "DT_PASS" to "우회 (지나감)", "DT_RET" to "우회 (복귀)", "DT_DONE" to "우회 끝",
        "STEP" to "턱 발견", "ALERT" to "가스 경보", "END" to "끝",
        "STOP" to "걷기 → 바퀴 전환", "TO_RIDE" to "걷기 → 바퀴 전환", "RIDE_TOP" to "판 위 바퀴 주행", "TO_WALK" to "바퀴 → 걷기 전환",
        "DECIDE" to "칸 판단", "MOVE_START" to "칸 이동", "MOVE" to "칸 이동", "BACKUP" to "후진",
    )
    private val climbStates = setOf("CREEP", "PUSH", "SHIFT_B", "SWING", "DRIVE", "PUSH2", "SHIFT_F", "STAIR", "UNDO",
        "DRIVE_OFF", "SLOW_STOP", "CENTER", "ABORT", "FAIL")

    fun stateKo(s: String): String = when {
        s == "-" -> "-"
        s in climbStates -> "턱 넘기 ($s)"
        else -> stateKo[s]?.let { "$it ($s)" } ?: s
    }

    val usNames = listOf("앞 F", "앞왼 FL", "앞오른 FR", "왼 L", "오른 R")
}
