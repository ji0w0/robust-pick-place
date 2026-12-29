"""큐브 집기 장면: 테이블 위의 Franka, 5 cm 큐브, 목표 상자. Isaac Sim 5.1의 Python으로 실행한다.

ROS 2로 관절 명령을 받고 관절 상태, 시계, 큐브 위치를 내보낸다.
로봇 베이스(panda_link0)를 월드 원점에 두어, 월드 좌표가 곧 상태 머신이 쓰는 베이스 좌표다.
"""

import argparse
import time

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--no-objects", action="store_true", help="로봇만 둔다. 예제 장면과 비교할 때 쓴다")
parser.add_argument("--stiffness", type=float, default=1600.0, help="팔 관절 강성 [N·m/deg]")
parser.add_argument("--damping", type=float, default=80.0, help="팔 관절 감쇠 [N·m·s/deg]")
parser.add_argument("--armature", type=float, default=0.1, help="팔 관절의 모터 관성 [kg·m²]")
parser.add_argument("--asset-drives", action="store_true", help="위 세 값을 무시하고 에셋 값(400, 80, 0)을 쓴다")
parser.add_argument("--physics-hz", type=int, default=60)
parser.add_argument("--cube", type=float, nargs=3, default=(0.45, 0.0, 0.0), metavar=("X", "Y", "YAW"))
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.usd  # noqa: E402
import usdrt.Sdf  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.materials import PhysicsMaterial  # noqa: E402
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import PhysxSchema, UsdLux, UsdPhysics  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rcl_interfaces.msg import SetParametersResult  # noqa: E402

FRANKA = "/World/Franka"
CUBE_MATERIAL = "/World/Materials/cube"
BASE_FRAME = "panda_link0"
RENDER_HZ = 60

CUBE_SIZE = 0.05  # pick_fsm의 가정과 같다.
CUBE_MASS = 0.10  # [kg] [추측]
FRICTION = 0.8  # 7일차 예비 실험 전의 기본값 [추측]

BOX_CENTER = (0.50, -0.35)
# 안쪽 한 변 15 cm이면 5 cm 큐브의 중심이 상자 중심에서 축마다 최대 5 cm 벗어난다.
BOX_INNER, BOX_WALL, BOX_HEIGHT = 0.15, 0.01, 0.04


def add_franka(stage):
    prim = stage.DefinePrim(FRANKA, "Xform")
    prim.GetReferences().AddReference(
        get_assets_root_path() + "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
    )
    prim.GetVariantSet("Gripper").SetVariantSelection("AlternateFinger")
    prim.GetVariantSet("Mesh").SetVariantSelection("Quality")
    app.update()

    if args.asset_drives:
        return
    # 에셋은 armature가 0이다. 1번과 3번 관절 축이 나란해지면 물리 계산이 수렴하지 못해 1번 관절이 튄다.
    # 강성만 올려서는 없어지지 않았다. 비교 결과는 README.md에 있다.
    for joint in range(1, 8):
        prim = stage.GetPrimAtPath(f"{FRANKA}/panda_link{joint - 1}/panda_joint{joint}")
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        drive.GetStiffnessAttr().Set(args.stiffness)
        drive.GetDampingAttr().Set(args.damping)
        PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(args.armature)


def add_objects(world):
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

    x, y, yaw = args.cube
    return world.scene.add(
        DynamicCuboid(
            "/World/Cube", name="cube", position=np.array([x, y, CUBE_SIZE / 2]),
            orientation=np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]),  # w, x, y, z
            size=CUBE_SIZE, mass=CUBE_MASS, color=np.array([0.85, 0.15, 0.10]), physics_material=cube_material,
        )
    )


def add_ros_graph():
    """MoveIt 예제 장면과 같은 연결. 3일차 결과와 비교할 수 있게 토픽 이름도 그대로 둔다."""
    keys = og.Controller.Keys
    tick, context, sim_time = "Tick.outputs:tick", "Context.outputs:context", "Time.outputs:simulationTime"
    og.Controller.edit(
        {"graph_path": "/World/RosGraph", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("Time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("PubJoints", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("SubJoints", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("Controller", "isaacsim.core.nodes.IsaacArticulationController"),
                ("PubClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            keys.CONNECT: [
                (tick, "PubJoints.inputs:execIn"),
                (tick, "SubJoints.inputs:execIn"),
                (tick, "Controller.inputs:execIn"),
                (tick, "PubClock.inputs:execIn"),
                (context, "PubJoints.inputs:context"),
                (context, "SubJoints.inputs:context"),
                (context, "PubClock.inputs:context"),
                (sim_time, "PubJoints.inputs:timeStamp"),
                (sim_time, "PubClock.inputs:timeStamp"),
                ("SubJoints.outputs:jointNames", "Controller.inputs:jointNames"),
                ("SubJoints.outputs:positionCommand", "Controller.inputs:positionCommand"),
                ("SubJoints.outputs:velocityCommand", "Controller.inputs:velocityCommand"),
                ("SubJoints.outputs:effortCommand", "Controller.inputs:effortCommand"),
            ],
            keys.SET_VALUES: [
                ("Time.inputs:resetOnStop", False),
                ("Controller.inputs:robotPath", FRANKA),
                ("PubJoints.inputs:topicName", "isaac_joint_states"),
                ("PubJoints.inputs:targetPrim", [usdrt.Sdf.Path(FRANKA)]),
                ("SubJoints.inputs:topicName", "isaac_joint_commands"),
            ],
        },
    )


class CubeTopics:
    """큐브 중심의 정답 위치를 /cube_pose로 내보낸다. 카메라 인식이 아니라 시뮬레이터 값이다.

    /set_cube_pose를 받으면 큐브를 그 자리에 다시 놓는다. 장면을 껐다 켜지 않고 반복 실험하기 위해서다.
    나머지 방해는 노드 파라미터로 받는다. 토픽과 달리 적용됐는지 답이 오고, 지금 값을 읽을 수 있다.
      cube_friction      큐브 마찰 계수
      publish_cube_pose  false면 /cube_pose를 끊는다. 인식이 끊긴 상황을 만들 때 쓴다.
    """

    def __init__(self, cube, world):
        rclpy.init()
        self.node = rclpy.create_node("pick_scene")
        self.publisher = self.node.create_publisher(PoseStamped, "cube_pose", 10)
        self.node.create_subscription(PoseStamped, "set_cube_pose", self.reset, 1)
        self.cube, self.world = cube, world
        self.publishing = True
        self.node.declare_parameter("cube_friction", FRICTION)
        self.node.declare_parameter("publish_cube_pose", True)
        self.node.add_on_set_parameters_callback(self.on_parameters)

    def on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == "cube_friction":
                if not 0.0 <= parameter.value < float("inf"):
                    return SetParametersResult(successful=False, reason="마찰 계수는 0 이상")
                material = UsdPhysics.MaterialAPI(omni.usd.get_context().get_stage().GetPrimAtPath(CUBE_MATERIAL))
                material.GetStaticFrictionAttr().Set(parameter.value)
                material.GetDynamicFrictionAttr().Set(parameter.value)
            elif parameter.name == "publish_cube_pose":
                self.publishing = parameter.value
        return SetParametersResult(successful=True)

    def reset(self, message):
        p, q = message.pose.position, message.pose.orientation
        self.cube.set_world_pose(np.array([p.x, p.y, p.z]), np.array([q.w, q.x, q.y, q.z]))
        # 속도가 남으면 놓자마자 미끄러진다.
        self.cube.set_linear_velocity(np.zeros(3))
        self.cube.set_angular_velocity(np.zeros(3))

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.publishing:
            self.publish()

    def publish(self):
        position, (w, x, y, z) = self.cube.get_world_pose()
        message = PoseStamped()
        message.header.frame_id = BASE_FRAME
        # 벽시계가 아니라 /clock과 같은 시뮬레이션 시간. 받는 쪽이 오래된 값을 버릴 수 있어야 한다.
        nanoseconds = round(self.world.current_time * 1e9)
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(nanoseconds, 10**9)
        target = message.pose
        target.position.x, target.position.y, target.position.z = map(float, position)
        target.orientation.w, target.orientation.x = float(w), float(x)
        target.orientation.y, target.orientation.z = float(y), float(z)
        self.publisher.publish(message)


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / args.physics_hz, rendering_dt=1 / RENDER_HZ)
    stage = omni.usd.get_context().get_stage()
    UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(1000)
    add_franka(stage)
    cube = None if args.no_objects else add_objects(world)
    add_ros_graph()
    set_camera_view(eye=[1.5, 0.9, 0.8], target=[0.35, -0.1, 0.15], camera_prim_path="/OmniverseKit_Persp")
    world.reset()
    topics = CubeTopics(cube, world) if cube else None
    print("pick_scene ready", flush=True)

    # 실제 시간보다 빨리 돌면 MoveIt의 계산 시간이 시뮬레이션에서 길어 보인다.
    next_tick = time.monotonic()
    while app.is_running():
        world.step(render=True)
        if topics and world.is_playing():
            topics.step()
        next_tick = max(next_tick + 1 / RENDER_HZ, time.monotonic() - 0.1)
        time.sleep(max(0.0, next_tick - time.monotonic()))
    app.close()


main()
