"""시뮬 영상 밝게: 하늘 = 흰색 → 옅은 하늘색 그라데이션, 바닥 바둑판 밝게, 헤드라이트·조명 올림.
사용: import bright; bright.patch(sim)  (sim.build_model 을 감쌈)"""
import mujoco


def _edit(s):
    t = s.add_texture()
    t.name = "sky_bright"
    t.type = mujoco.mjtTexture.mjTEXTURE_SKYBOX
    t.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
    t.rgb1, t.rgb2 = [1.0, 1.0, 1.0], [0.80, 0.86, 0.93]
    t.width, t.height = 512, 3072
    for tx in s.textures:
        if tx.name == "grid":
            tx.rgb1, tx.rgb2 = [0.96, 0.96, 0.97], [0.80, 0.83, 0.87]
            tx.markrgb = [0.62, 0.65, 0.70]


def brighten(m):
    m.vis.headlight.ambient[:] = [0.55, 0.55, 0.55]
    m.vis.headlight.diffuse[:] = [0.50, 0.50, 0.50]
    m.vis.headlight.specular[:] = [0.10, 0.10, 0.10]
    m.light_diffuse[:] = 0.65
    m.light_ambient[:] = 0.15


def patch(sim_mod):
    if getattr(sim_mod, "_bright", False):
        return
    orig = sim_mod.build_model

    def build_model(cond=None, edit=None):
        def e(s):
            if edit:
                edit(s)
            _edit(s)
        m, c = orig(cond, edit=e)
        brighten(m)
        return m, c
    sim_mod.build_model = build_model
    sim_mod._bright = True
