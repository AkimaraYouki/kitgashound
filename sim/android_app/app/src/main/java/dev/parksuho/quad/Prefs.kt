package dev.parksuho.quad

import android.content.Context

/** 앱에 저장하는 값: 연결 주소, 경보용 블루투스 기기, 로봇 설정, 수동 속도. */
object Prefs {
    private fun sp(c: Context) = c.getSharedPreferences("quad", Context.MODE_PRIVATE)

    fun host(c: Context): String = sp(c).getString("host", "192.168.4.1") ?: "192.168.4.1"
    fun port(c: Context): Int = sp(c).getInt("port", 3333)
    fun setConn(c: Context, host: String, port: Int) = sp(c).edit().putString("host", host.trim()).putInt("port", port).apply()

    fun btMac(c: Context): String? = sp(c).getString("btMac", null)
    fun btName(c: Context): String? = sp(c).getString("btName", null)
    fun setBt(c: Context, mac: String, name: String) = sp(c).edit().putString("btMac", mac).putString("btName", name).apply()

    fun cfg(c: Context): RobotCfg {
        val s = sp(c)
        return RobotCfg(
            gas = s.getInt("gas", 150), drefMm = s.getInt("dref", 190), vPct = s.getInt("v", 65),
            walk = s.getBoolean("walk", false), hMm = s.getInt("h", Proto.H_MIN),
        )
    }

    fun setCfg(c: Context, r: RobotCfg) = sp(c).edit()
        .putInt("gas", r.gas).putInt("dref", r.drefMm).putInt("v", r.vPct).putBoolean("walk", r.walk).putInt("h", r.hMm).apply()

    fun speed(c: Context): Int = sp(c).getInt("speed", 60)
    fun setSpeed(c: Context, v: Int) = sp(c).edit().putInt("speed", v).apply()
}
