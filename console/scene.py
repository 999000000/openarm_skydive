"""直接加载官方 v1 场景；不更改立柱、质量或关节坐标。"""

import mujoco


def load_scene(xml, width=960, height=720):
    spec = mujoco.MjSpec.from_file(str(xml))
    spec.add_texture(
        name="teleop_sky",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
        rgb1=[246 / 255, 247 / 255, 249 / 255],
        rgb2=[246 / 255, 247 / 255, 249 / 255],
        width=256,
        height=256,
    )
    model = spec.compile()
    model.vis.global_.offwidth = max(width, model.vis.global_.offwidth)
    model.vis.global_.offheight = max(height, model.vis.global_.offheight)
    model.vis.headlight.ambient[:] = [0.45] * 3
    model.vis.headlight.diffuse[:] = [0.7] * 3
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    return model, data
