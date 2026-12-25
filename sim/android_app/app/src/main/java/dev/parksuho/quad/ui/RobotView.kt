package dev.parksuho.quad.ui

import android.annotation.SuppressLint
import android.content.Context
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import org.json.JSONObject
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGL10
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.egl.EGLDisplay
import javax.microedition.khronos.opengles.GL10
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/** URDF 메시 (assets/robot.bin · robot.json, tools/export_model.py 가 만듦). 한 번만 읽어 둠. */
object RobotModel {
    class Joint(val parent: String, val name: String, val moves: Boolean, val xyz: FloatArray, val r0: FloatArray, val axis: FloatArray)

    lateinit var links: List<String>; private set
    lateinit var joints: Map<String, Joint>; private set
    lateinit var appJoints: List<String>; private set
    lateinit var restDeg: FloatArray; private set
    lateinit var verts: ByteBuffer; private set
    lateinit var first: IntArray; private set           // 링크마다 첫 정점
    lateinit var count: IntArray; private set           // 링크마다 정점 수
    @Volatile var ready = false; private set

    @Synchronized
    fun load(ctx: Context) {
        if (ready) return
        val js = JSONObject(ctx.assets.open("robot.json").bufferedReader().readText())
        val la = js.getJSONArray("links"); links = (0 until la.length()).map { la.getString(it) }
        val jo = js.getJSONObject("joints")
        fun f3(a: org.json.JSONArray) = floatArrayOf(a.getDouble(0).toFloat(), a.getDouble(1).toFloat(), a.getDouble(2).toFloat())
        joints = jo.keys().asSequence().associateWith { c ->
            val j = jo.getJSONObject(c); val t = j.getString("type")
            val rpy = f3(j.getJSONArray("rpy"))
            Joint(j.getString("parent"), j.getString("name"), t == "revolute" || t == "continuous", f3(j.getJSONArray("xyz")), rpyMat(rpy[0], rpy[1], rpy[2]), f3(j.getJSONArray("axis")))
        }
        val aj = js.getJSONArray("app_joints"); appJoints = (0 until aj.length()).map { aj.getString(it) }
        val rd = js.getJSONArray("rest_deg"); restDeg = FloatArray(rd.length()) { rd.getDouble(it).toFloat() }
        val bin = ctx.assets.open("robot.bin").use { it.readBytes() }
        val bb = ByteBuffer.wrap(bin).order(ByteOrder.LITTLE_ENDIAN)
        val out = ByteBuffer.allocateDirect(bin.size).order(ByteOrder.nativeOrder())
        first = IntArray(links.size); count = IntArray(links.size)
        var off = 0; var v = 0
        for (i in links.indices) {
            val n = bb.getInt(off); off += 4
            first[i] = v; count[i] = n * 3; v += n * 3
            out.put(bin, off, n * 3 * 16); off += n * 3 * 16
        }
        out.position(0); verts = out
        ready = true
    }

    // ---------------- 3×3 행렬 (행 우선) ----------------
    fun rpyMat(r: Float, p: Float, y: Float): FloatArray {   // URDF: Rz(y)·Ry(p)·Rx(r)
        val cr = cos(r); val sr = sin(r); val cp = cos(p); val sp = sin(p); val cy = cos(y); val sy = sin(y)
        return floatArrayOf(
            cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr)
    }
    fun axisMat(a: FloatArray, t: Float): FloatArray {
        val c = cos(t); val s = sin(t); val k = 1 - c; val x = a[0]; val y = a[1]; val z = a[2]
        return floatArrayOf(
            c + x * x * k, x * y * k - z * s, x * z * k + y * s,
            y * x * k + z * s, c + y * y * k, y * z * k - x * s,
            z * x * k - y * s, z * y * k + x * s, c + z * z * k)
    }
    fun mul(a: FloatArray, b: FloatArray) = FloatArray(9) { val i = it / 3; val j = it % 3; a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j] }
    fun mulV(a: FloatArray, v: FloatArray) = floatArrayOf(a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2], a[6] * v[0] + a[7] * v[1] + a[8] * v[2])

    /** 링크 → (R, p) 몸통 좌표. q: 관절 이름 → rad. */
    fun fk(q: Map<String, Float>): Map<String, Pair<FloatArray, FloatArray>> {
        val out = HashMap<String, Pair<FloatArray, FloatArray>>()
        out["base_link"] = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f) to floatArrayOf(0f, 0f, 0f)
        fun get(l: String): Pair<FloatArray, FloatArray> = out[l] ?: run {
            val j = joints.getValue(l); val (rp, pp) = get(j.parent)
            var r = mul(rp, j.r0)
            if (j.moves) r = mul(r, axisMat(j.axis, q[j.name] ?: 0f))
            val pw = mulV(rp, j.xyz); val res = r to floatArrayOf(pp[0] + pw[0], pp[1] + pw[1], pp[2] + pw[2])
            out[l] = res; res
        }
        for (l in links) get(l)
        return out
    }
}

/** 지금 자세를 그리는 GL 화면. 한 손가락 = 돌리기, 두 손가락 = 확대, 두 번 탭 = 처음 시점. */
@SuppressLint("ViewConstructor")
class RobotGLView(ctx: Context) : GLSurfaceView(ctx) {
    private val r = Renderer()
    private var lastX = 0f; private var lastY = 0f
    private val scale = ScaleGestureDetector(ctx, object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
        override fun onScale(d: ScaleGestureDetector): Boolean { r.dist = (r.dist / d.scaleFactor).coerceIn(0.25f, 1.6f); requestRender(); return true }
    })
    private val taps = GestureDetector(ctx, object : GestureDetector.SimpleOnGestureListener() {
        override fun onDoubleTap(e: MotionEvent): Boolean { r.resetView(); requestRender(); return true }
    })

    init {
        setEGLContextClientVersion(2)
        setEGLConfigChooser(MsaaChooser())
        setRenderer(r)
        renderMode = RENDERMODE_WHEN_DIRTY
    }

    /** deg: 앱 관절 8 개 URDF 각 (null = 힘 빠짐 → 누운 자세로 흐리게), pitch·roll [deg] (코 들림 +, 오른쪽 내려감 +). */
    fun setPose(deg: List<Float?>?, pitch: Float, roll: Float) {
        r.target = deg; r.pitch = pitch; r.roll = roll
        requestRender()
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(e: MotionEvent): Boolean {
        parent?.requestDisallowInterceptTouchEvent(true)
        scale.onTouchEvent(e); taps.onTouchEvent(e)
        when (e.actionMasked) {
            MotionEvent.ACTION_DOWN -> { lastX = e.x; lastY = e.y }
            MotionEvent.ACTION_MOVE -> if (e.pointerCount == 1 && !scale.isInProgress) {
                r.az -= (e.x - lastX) * 0.4f
                r.el = (r.el + (e.y - lastY) * 0.3f).coerceIn(-10f, 85f)
                lastX = e.x; lastY = e.y; requestRender()
            } else { lastX = e.x; lastY = e.y }
        }
        return true
    }

    private class MsaaChooser : EGLChooser {
        override fun chooseConfig(egl: EGL10, d: EGLDisplay): EGLConfig {
            fun pick(samples: Int): EGLConfig? {
                val a = mutableListOf(EGL10.EGL_RED_SIZE, 8, EGL10.EGL_GREEN_SIZE, 8, EGL10.EGL_BLUE_SIZE, 8, EGL10.EGL_DEPTH_SIZE, 16, EGL10.EGL_RENDERABLE_TYPE, 4)
                if (samples > 0) a += listOf(EGL10.EGL_SAMPLE_BUFFERS, 1, EGL10.EGL_SAMPLES, samples)
                a += EGL10.EGL_NONE
                val out = arrayOfNulls<EGLConfig>(1); val n = IntArray(1)
                return if (egl.eglChooseConfig(d, a.toIntArray(), out, 1, n) && n[0] > 0) out[0] else null
            }
            return pick(4) ?: pick(0) ?: throw IllegalStateException("EGL 설정 없음")
        }
    }

    private inner class Renderer : GLSurfaceView.Renderer {
        @Volatile var target: List<Float?>? = null
        @Volatile var pitch = 0f
        @Volatile var roll = 0f
        @Volatile var az = 40f
        @Volatile var el = 22f
        @Volatile var dist = 0.62f
        fun resetView() { az = 40f; el = 22f; dist = 0.62f }

        private var prog = 0; private var flat = 0; private var vbo = 0
        private val proj = FloatArray(16); private val view = FloatArray(16); private val vp = FloatArray(16)
        private val model = FloatArray(16); private val mvp = FloatArray(16)
        private lateinit var grid: FloatBuffer; private var gridN = 0
        private var aspect = 1f

        override fun onSurfaceCreated(gl: GL10?, cfg: EGLConfig?) {
            RobotModel.load(context)
            GLES20.glClearColor(0.961f, 0.965f, 0.973f, 1f)
            GLES20.glEnable(GLES20.GL_DEPTH_TEST)
            prog = program(
                """
                uniform mat4 uMVP; uniform mat4 uM;
                attribute vec4 aPos; attribute vec4 aNrm; attribute vec4 aCol;
                varying vec3 vN; varying vec4 vC;
                void main() { gl_Position = uMVP * vec4(aPos.xyz * 0.00001, 1.0); vN = (uM * vec4(aNrm.xyz, 0.0)).xyz; vC = aCol; }
                """,
                """
                precision mediump float;
                varying vec3 vN; varying vec4 vC; uniform float uGhost;
                void main() {
                  vec3 n = normalize(vN + vec3(0.0, 0.0, 0.0001));
                  float l = 0.36 + 0.55 * abs(dot(n, normalize(vec3(0.45, 0.35, 0.82)))) + 0.16 * abs(dot(n, normalize(vec3(-0.6, -0.5, 0.3))));
                  vec3 c = vC.rgb * l;
                  gl_FragColor = vec4(mix(c, vec3(0.80, 0.82, 0.86), uGhost), 1.0);
                }
                """)
            flat = program(
                "uniform mat4 uMVP; attribute vec3 aPos; void main() { gl_Position = uMVP * vec4(aPos, 1.0); }",
                "precision mediump float; uniform vec4 uC; void main() { gl_FragColor = uC; }")
            val ids = IntArray(1); GLES20.glGenBuffers(1, ids, 0); vbo = ids[0]
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vbo)
            val vb = RobotModel.verts.duplicate(); vb.position(0)
            GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, vb.capacity(), vb, GLES20.GL_STATIC_DRAW)
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0)
            // 바닥 격자 0.8 m × 0.8 m, 5 cm 칸
            val pts = ArrayList<Float>(); val h = 0.4f
            var k = -h
            while (k <= h + 1e-4f) { pts += listOf(k, -h, 0f, k, h, 0f, -h, k, 0f, h, k, 0f); k += 0.05f }
            gridN = pts.size / 3
            grid = ByteBuffer.allocateDirect(pts.size * 4).order(ByteOrder.nativeOrder()).asFloatBuffer().apply { put(pts.toFloatArray()); position(0) }
        }

        override fun onSurfaceChanged(gl: GL10?, w: Int, h: Int) {
            GLES20.glViewport(0, 0, w, h); aspect = w.toFloat() / h.coerceAtLeast(1)
        }

        override fun onDrawFrame(gl: GL10?) {
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
            val m = RobotModel
            val deg = target
            val q = HashMap<String, Float>()
            val ghost = BooleanArray(4)
            for (i in 0 until 8) {
                val d = deg?.getOrNull(i)
                if (d == null) ghost[i / 2] = true
                q[m.appJoints[i]] = Math.toRadians((d ?: m.restDeg[i]).toDouble()).toFloat()
            }
            val T = m.fk(q)
            // 몸 자세 (IMU): 피치 = x 축 (코 들림 +), 롤 = y 축 (오른쪽 내려감 +)
            val rb = m.mul(m.axisMat(floatArrayOf(1f, 0f, 0f), Math.toRadians(pitch.toDouble()).toFloat()),
                m.axisMat(floatArrayOf(0f, 1f, 0f), Math.toRadians(roll.toDouble()).toFloat()))
            var floor = 0f
            for (w in listOf("FL_wheel_link", "FR_wheel_link", "BL_wheel_link", "BR_wheel_link")) T[w]?.let { floor = minOf(floor, m.mulV(rb, it.second)[2] - WHEEL_R) }
            val tz = floor + 0.07f
            val ar = Math.toRadians(az.toDouble()); val er = Math.toRadians(el.toDouble())
            val ex = (dist * cos(er) * sin(ar)).toFloat(); val ey = (dist * cos(er) * cos(ar)).toFloat(); val ez = (dist * sin(er)).toFloat()
            Matrix.perspectiveM(proj, 0, 32f, aspect, 0.03f, 5f)
            Matrix.setLookAtM(view, 0, ex, ey, tz + ez, 0f, 0f, tz, 0f, 0f, 1f)
            Matrix.multiplyMM(vp, 0, proj, 0, view, 0)

            // 바닥
            GLES20.glUseProgram(flat)
            Matrix.setIdentityM(model, 0); Matrix.translateM(model, 0, 0f, 0f, floor)
            Matrix.multiplyMM(mvp, 0, vp, 0, model, 0)
            GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(flat, "uMVP"), 1, false, mvp, 0)
            GLES20.glUniform4f(GLES20.glGetUniformLocation(flat, "uC"), 0.80f, 0.82f, 0.86f, 1f)
            val ap = GLES20.glGetAttribLocation(flat, "aPos")
            GLES20.glEnableVertexAttribArray(ap)
            GLES20.glVertexAttribPointer(ap, 3, GLES20.GL_FLOAT, false, 12, grid)
            GLES20.glDrawArrays(GLES20.GL_LINES, 0, gridN)
            GLES20.glDisableVertexAttribArray(ap)

            // 로봇
            GLES20.glUseProgram(prog)
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vbo)
            val aPos = GLES20.glGetAttribLocation(prog, "aPos"); val aNrm = GLES20.glGetAttribLocation(prog, "aNrm"); val aCol = GLES20.glGetAttribLocation(prog, "aCol")
            GLES20.glEnableVertexAttribArray(aPos); GLES20.glEnableVertexAttribArray(aNrm); GLES20.glEnableVertexAttribArray(aCol)
            GLES20.glVertexAttribPointer(aPos, 4, GLES20.GL_SHORT, false, 16, 0)
            GLES20.glVertexAttribPointer(aNrm, 4, GLES20.GL_BYTE, true, 16, 8)
            GLES20.glVertexAttribPointer(aCol, 4, GLES20.GL_UNSIGNED_BYTE, true, 16, 12)
            val uMVP = GLES20.glGetUniformLocation(prog, "uMVP"); val uM = GLES20.glGetUniformLocation(prog, "uM"); val uGhost = GLES20.glGetUniformLocation(prog, "uGhost")
            for ((i, name) in m.links.withIndex()) {
                val (rl, pl) = T[name] ?: continue
                val rw = m.mul(rb, rl); val pw = m.mulV(rb, pl)
                // 열 우선 4×4
                for (c in 0 until 3) for (rr in 0 until 3) model[c * 4 + rr] = rw[rr * 3 + c]
                model[3] = 0f; model[7] = 0f; model[11] = 0f
                model[12] = pw[0]; model[13] = pw[1]; model[14] = pw[2]; model[15] = 1f
                Matrix.multiplyMM(mvp, 0, vp, 0, model, 0)
                GLES20.glUniformMatrix4fv(uMVP, 1, false, mvp, 0)
                GLES20.glUniformMatrix4fv(uM, 1, false, model, 0)
                val leg = LEG_PREFIX.indexOfFirst { name.startsWith(it) }
                GLES20.glUniform1f(uGhost, if (leg >= 0 && ghost[leg]) 0.55f else 0f)
                GLES20.glDrawArrays(GLES20.GL_TRIANGLES, m.first[i], m.count[i])
            }
            GLES20.glDisableVertexAttribArray(aPos); GLES20.glDisableVertexAttribArray(aNrm); GLES20.glDisableVertexAttribArray(aCol)
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0)
        }

        private fun shader(type: Int, src: String): Int {
            val s = GLES20.glCreateShader(type); GLES20.glShaderSource(s, src); GLES20.glCompileShader(s)
            val ok = IntArray(1); GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, ok, 0)
            if (ok[0] == 0) throw IllegalStateException("셰이더: " + GLES20.glGetShaderInfoLog(s))
            return s
        }
        private fun program(vs: String, fs: String): Int {
            val p = GLES20.glCreateProgram()
            GLES20.glAttachShader(p, shader(GLES20.GL_VERTEX_SHADER, vs)); GLES20.glAttachShader(p, shader(GLES20.GL_FRAGMENT_SHADER, fs))
            GLES20.glLinkProgram(p); return p
        }
    }

    companion object {
        const val WHEEL_R = 0.030f
        val LEG_PREFIX = listOf("FL_", "FR_", "BL_", "BR_")
    }
}

/** 관절이 꺼진 다리 수 (자세 표시 문구용). */
fun ghostLegs(deg: List<Float?>?): Int = if (deg == null) 4 else (0 until 4).count { deg.getOrNull(2 * it) == null || deg.getOrNull(2 * it + 1) == null }

@Suppress("unused") private fun nearZero(v: Float) = abs(v) < 1e-6f
