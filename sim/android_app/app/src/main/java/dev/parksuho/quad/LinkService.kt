package dev.parksuho.quad

import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.os.Build
import android.os.IBinder
import androidx.core.app.NotificationCompat
import androidx.core.content.ContextCompat

/** 앱이 뒤로 가도 Wi-Fi 연결과 블루투스 경보 수신을 유지하는 포그라운드 서비스 (연결 자체는 RobotLink). */
class LinkService : Service() {
    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        RobotLink.init(this)
        if (!RobotLink.wantWifi && !RobotLink.wantBt) {
            stopSelf()
            return START_NOT_STICKY
        }
        val parts = listOfNotNull(if (RobotLink.wantWifi) "Wi-Fi 제어" else null, if (RobotLink.wantBt) "블루투스 가스 경보" else null)
        val n = NotificationCompat.Builder(this, Notify.CH_LINK)
            .setSmallIcon(R.drawable.ic_stat)
            .setContentTitle("로봇 연결 유지 중")
            .setContentText(parts.joinToString(" · "))
            .setOngoing(true)
            .setContentIntent(Notify.openApp(this))
            .build()
        if (Build.VERSION.SDK_INT >= 29) startForeground(Notify.ID_LINK, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE)
        else startForeground(Notify.ID_LINK, n)
        return START_NOT_STICKY
    }

    companion object {
        fun update(ctx: Context) {
            val i = Intent(ctx, LinkService::class.java)
            try {
                if (RobotLink.wantWifi || RobotLink.wantBt) ContextCompat.startForegroundService(ctx, i) else ctx.stopService(i)
            } catch (_: Exception) {
                // 백그라운드에서 시작이 막히는 경우: 연결은 앱이 앞에 있는 동안만 유지됨
            }
        }
    }
}
