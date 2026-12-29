"""기록한 관절 명령을 구동 설정이 다른 로봇들에 똑같이 넣고, 도착과 흔들림을 비교한다.

commands.csv는 에셋 기본 설정의 motion_check에서 기록한 위치 4~8 구간이다. MoveIt 없이 돌아간다.
"""

import argparse
import csv
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--iterations", type=int, default=32, help="물리 계산 반복 횟수. 에셋 값은 32")
parser.add_argument("--physics-hz", type=int, default=60, help="60의 배수")
parser.add_argument("--out", required=True)
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import Articulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationActions  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics  # noqa: E402

COMMAND_HZ = 60
ARRIVED = 0.01  # [rad] MoveItArm이 도착으로 보는 기준과 같다.
FAILING = 2  # 다섯 번의 이동 중 3일차에 실패한 위치(pose,6)의 순서

# 강성 [N·m/deg], 감쇠 [N·m·s/deg], armature [kg·m²]
# 반복 횟수는 여기 넣지 않는다. 한 장면에 섞으면 모든 로봇의 결과가 가장 큰 값을 쓴 것처럼 같아졌다.
DRIVES = [
    (400, 80, 0.0),  # 에셋 값
    (1600, 80, 0.0),
    (1600, 320, 0.0),
    (10000, 80, 0.0),
    (100, 20, 0.0),
    (400, 80, 0.1),
    (1600, 80, 0.1),  # pick_scene.py가 쓰는 값
]


def load_commands():
    with open(Path(__file__).with_name("commands.csv")) as file:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(file))[1:]])
    times = np.arange(rows[0, 0], rows[-1, 0], 1 / COMMAND_HZ)
    return rows[np.searchsorted(rows[:, 0], times, side="right") - 1, 1:]


def add_robot(stage, index, drive):
    stiffness, damping, armature = drive
    # 로봇끼리 닿지 않게 3 m씩 떼어 놓는다.
    parent = UsdGeom.Xform.Define(stage, f"/World/R{index}")
    parent.AddTranslateOp().Set(Gf.Vec3d(0, 3.0 * index, 0))
    path = f"/World/R{index}/Franka"
    prim = stage.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(
        get_assets_root_path() + "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
    )
    prim.GetVariantSet("Gripper").SetVariantSelection("AlternateFinger")
    app.update()
    PhysxSchema.PhysxArticulationAPI.Apply(prim).GetSolverPositionIterationCountAttr().Set(args.iterations)
    for joint in range(1, 8):
        joint_prim = stage.GetPrimAtPath(f"{path}/panda_link{joint - 1}/panda_joint{joint}")
        api = UsdPhysics.DriveAPI.Get(joint_prim, "angular")
        api.GetStiffnessAttr().Set(stiffness)
        api.GetDampingAttr().Set(damping)
        PhysxSchema.PhysxJointAPI.Apply(joint_prim).CreateArmatureAttr().Set(armature)
    return path


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / args.physics_hz, rendering_dt=1 / COMMAND_HZ)
    stage = omni.usd.get_context().get_stage()
    paths = [add_robot(stage, i, drive) for i, drive in enumerate(DRIVES)]
    world.reset()
    robots = [Articulation(path) for path in paths]
    for robot in robots:
        robot.initialize()
    arm = np.array([robots[0].get_dof_index(f"panda_joint{i}") for i in range(1, 8)])

    commands = load_commands()
    for robot in robots:
        start = robot.get_joint_positions()
        start[:, arm] = commands[0]
        robot.set_joint_positions(start)
        robot.set_joint_velocities(np.zeros_like(start))

    error = np.zeros((len(robots), *commands.shape))
    for step, command in enumerate(commands):
        for robot in robots:
            robot.apply_action(ArticulationActions(joint_positions=command[None], joint_indices=arm))
        for _ in range(args.physics_hz // COMMAND_HZ):
            world.step(render=False)
        for i, robot in enumerate(robots):
            error[i, step] = np.abs(robot.get_joint_positions()[0, arm] - command)
    # 로봇이 겹치는 등으로 물리가 터지면 NaN이 되고, NaN은 아래 비교를 모두 통과한 것처럼 보인다.
    assert np.isfinite(error).all(), "관절값에 NaN이 있음"

    moving = np.flatnonzero(np.abs(np.diff(commands, axis=0)).max(axis=1) > 1e-6)
    gaps = np.flatnonzero(np.diff(moving) > 15)  # 0.25초 넘게 멈추면 다른 이동으로 본다.
    starts = [moving[0], *moving[gaps + 1]]
    ends = [*moving[gaps], moving[-1]]
    begin, end, following = starts[FAILING], ends[FAILING] + 1, starts[FAILING + 1]

    with open(args.out, "w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["stiffness", "damping", "armature", "iterations", "physics_hz",
                         "arrived", "settle_s", "joint1_max_error_rad"])
        for drive, robot_error in zip(DRIVES, error):
            late = np.flatnonzero(robot_error[end:following].max(axis=1) > ARRIVED)
            arrived = len(late) == 0 or late[-1] + 1 < following - end
            settle = (late[-1] + 1) / COMMAND_HZ if len(late) else 0.0
            writer.writerow([*drive, args.iterations, args.physics_hz, int(arrived),
                             f"{settle:.2f}" if arrived else "", f"{robot_error[begin:following, 0].max():.3f}"])
    print("replay done", flush=True)
    app.close()


main()
