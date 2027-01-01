"""작업 장면의 물체: Franka, 테이블, 큐브, 목표 상자. 카메라 자리 비교도 같은 장면을 쓰도록 따로 두었다.

SimulationApp을 만든 다음에 불러와야 한다.
"""

import numpy as np
import omni.kit.app
from isaacsim.core.api.materials import PhysicsMaterial
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

from camera import camera_geometry

FRANKA = "/World/Franka"
CUBE = "/World/Cube"
CUBE_MATERIAL = "/World/Materials/cube"

CUBE_SIZE = 0.05  # pick_fsm의 가정과 같다.
CUBE_MASS = 0.10  # [kg] [추측]
FRICTION = 0.8  # 7일차 예비 실험 전의 기본값 [추측]

BOX_CENTER = (0.50, -0.35)
# 안쪽 한 변 15 cm이면 5 cm 큐브의 중심이 상자 중심에서 축마다 최대 5 cm 벗어난다.
BOX_INNER, BOX_WALL, BOX_HEIGHT = 0.15, 0.01, 0.04


def add_franka(stage, drives):
    """drives는 (강성, 감쇠, armature). None이면 에셋 값을 그대로 쓴다."""
    prim = stage.DefinePrim(FRANKA, "Xform")
    prim.GetReferences().AddReference(
        get_assets_root_path() + "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
    )
    prim.GetVariantSet("Gripper").SetVariantSelection("AlternateFinger")
    prim.GetVariantSet("Mesh").SetVariantSelection("Quality")
    omni.kit.app.get_app().update()

    if drives is None:
        return
    stiffness, damping, armature = drives
    # 에셋은 armature가 0이다. 1번과 3번 관절 축이 나란해지면 물리 계산이 수렴하지 못해 1번 관절이 튄다.
    # 강성만 올려서는 없어지지 않았다. 비교 결과는 README.md에 있다.
    for joint in range(1, 8):
        prim = stage.GetPrimAtPath(f"{FRANKA}/panda_link{joint - 1}/panda_joint{joint}")
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        drive.GetStiffnessAttr().Set(stiffness)
        drive.GetDampingAttr().Set(damping)
        PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(armature)


def add_objects(world, cube_pose):
    material = PhysicsMaterial(
        "/World/Materials/scene", static_friction=FRICTION, dynamic_friction=FRICTION, restitution=0.0
    )
    # 큐브만 따로 둔다. 실험에서 큐브 마찰을 바꿀 때 테이블과 상자까지 바뀌면 안 된다.
    cube_material = PhysicsMaterial(
        CUBE_MATERIAL, static_friction=FRICTION, dynamic_friction=FRICTION, restitution=0.0
    )
    # 기본 방식은 두 물체의 평균이다. 손가락이 0.5(기본값)라 큐브를 0으로 낮춰도 0.25가 남아
    # 미끄러지지 않는다. 작은 쪽을 쓰게 해야 큐브 마찰 계수가 그대로 실험 조건이 된다.
    PhysxSchema.PhysxMaterialAPI.Apply(cube_material.prim).CreateFrictionCombineModeAttr().Set("min")

    def fixed(name, center, size, color):
        world.scene.add(
            FixedCuboid(
                f"/World/{name}", name=name.replace("/", "_"), position=np.array(center),
                scale=np.array(size), color=np.array(color), physics_material=material,
            )
        )

    # 윗면이 z=0. 로봇 받침도 같은 면에 놓인다.
    fixed("Table", (0.35, 0.0, -0.025), (1.1, 1.3, 0.05), (0.55, 0.42, 0.30))

    cx, cy = BOX_CENTER
    offset, outer = (BOX_INNER + BOX_WALL) / 2, BOX_INNER + 2 * BOX_WALL
    blue, z = (0.15, 0.35, 0.75), BOX_HEIGHT / 2
    # 바닥판은 없다. 큐브가 테이블에 놓여야 놓는 높이가 테이블 위와 같다.
    fixed("GoalBox/left", (cx, cy + offset, z), (outer, BOX_WALL, BOX_HEIGHT), blue)
    fixed("GoalBox/right", (cx, cy - offset, z), (outer, BOX_WALL, BOX_HEIGHT), blue)
    fixed("GoalBox/front", (cx + offset, cy, z), (BOX_WALL, BOX_INNER, BOX_HEIGHT), blue)
    fixed("GoalBox/back", (cx - offset, cy, z), (BOX_WALL, BOX_INNER, BOX_HEIGHT), blue)

    x, y, yaw = cube_pose
    return world.scene.add(
        DynamicCuboid(
            CUBE, name="cube", position=np.array([x, y, CUBE_SIZE / 2]),
            orientation=np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]),  # w, x, y, z
            size=CUBE_SIZE, mass=CUBE_MASS, color=np.array([0.85, 0.15, 0.10]), physics_material=cube_material,
        )
    )


def add_camera(stage, path, base_from_camera):
    """고정 카메라. 렌즈는 픽셀이 정사각형이고 왜곡이 없는 핀홀이다."""
    g = camera_geometry
    camera = UsdGeom.Camera.Define(stage, path)
    aperture = 20.0  # 시야각은 초점 거리와의 비율로만 정해지므로 아무 값이나 된다.
    camera.CreateHorizontalApertureAttr(aperture)
    camera.CreateVerticalApertureAttr(aperture * g.HEIGHT / g.WIDTH)
    camera.CreateFocalLengthAttr(aperture * g.FOCAL / g.WIDTH)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 10.0))
    # USD는 행렬을 행 벡터에 곱하므로 뒤집어 넣는다.
    camera.AddTransformOp().Set(Gf.Matrix4d(g.to_usd(base_from_camera).T.tolist()))
    return camera
