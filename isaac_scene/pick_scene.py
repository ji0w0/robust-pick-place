"""큐브 집기 장면: 테이블 위의 Franka, 5 cm 큐브, 목표 상자. Isaac Sim 5.1의 Python으로 실행한다.

ROS 2로 관절 명령을 받고 관절 상태, 시계, 큐브 위치를 내보낸다.
로봇 베이스(panda_link0)를 월드 원점에 두어, 월드 좌표가 곧 상태 머신이 쓰는 베이스 좌표다.
"""

import argparse
import statistics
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
parser.add_argument("--camera", action="store_true", help="고정 카메라의 색 영상과 거리 영상을 ROS 2로 내보낸다")
parser.add_argument("--stats", action="store_true", help="10초마다 한 프레임을 만드는 데 걸린 시간을 출력한다")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
import usdrt.Sdf  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import UsdLux, UsdPhysics  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from camera import camera_geometry  # noqa: E402
from scene_parts import CUBE_MATERIAL, FRANKA, FRICTION, add_camera, add_franka, add_objects  # noqa: E402

BASE_FRAME = "panda_link0"
RENDER_HZ = 60

CAMERA = "/World/Camera"
CAMERA_FRAME = "camera_optical_frame"
CAMERA_EVERY = 2  # 몇 프레임마다 내보낼지. 60 Hz의 절반인 30 Hz는 실제 RGB-D 카메라에서 흔한 값이다.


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


def add_camera_topics(stage):
    """고정 카메라를 놓고 영상 두 개와 카메라 정보를 내보낸다. 세 토픽의 시각은 /clock과 같은 시뮬레이션 시간이다."""
    add_camera(stage, CAMERA, camera_geometry.BASE_FROM_CAMERA)
    product = rep.create.render_product(CAMERA, (camera_geometry.WIDTH, camera_geometry.HEIGHT))
    keys = og.Controller.Keys
    nodes = {
        "Color": ("ROS2CameraHelper", "camera/color/image_raw", "rgb"),
        "Depth": ("ROS2CameraHelper", "camera/depth/image_raw", "depth"),
        "Info": ("ROS2CameraInfoHelper", "camera/camera_info", None),
    }
    values = []
    for name, (_, topic, kind) in nodes.items():
        values += [
            (f"{name}.inputs:topicName", topic),
            (f"{name}.inputs:frameId", CAMERA_FRAME),
            (f"{name}.inputs:renderProductPath", product.path),
            (f"{name}.inputs:frameSkipCount", CAMERA_EVERY - 1),
        ]
        if kind:
            values.append((f"{name}.inputs:type", kind))
    og.Controller.edit(
        {"graph_path": "/World/CameraGraph", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [("Tick", "omni.graph.action.OnPlaybackTick"),
                                ("Context", "isaacsim.ros2.bridge.ROS2Context")]
            + [(name, f"isaacsim.ros2.bridge.{node}") for name, (node, _, _) in nodes.items()],
            keys.CONNECT: [("Tick.outputs:tick", f"{name}.inputs:execIn") for name in nodes]
            + [("Context.outputs:context", f"{name}.inputs:context") for name in nodes],
            keys.SET_VALUES: values,
        },
    )


def publish_camera_frame(node):
    """카메라가 어디서 어느 쪽을 보는지를 /tf_static에 한 번 알린다. 받는 쪽은 이것으로 베이스 좌표를 구한다.

    고정 카메라라 바뀌지 않는다. 나중에 켠 노드도 받도록 마지막 값을 남겨 두는 방식으로 보낸다.
    """
    pose = camera_geometry.BASE_FROM_CAMERA
    message = TransformStamped()
    message.header.frame_id, message.child_frame_id = BASE_FRAME, CAMERA_FRAME
    t, r = message.transform.translation, message.transform.rotation
    t.x, t.y, t.z = map(float, pose[:3, 3])
    r.x, r.y, r.z, r.w = map(float, camera_geometry.quaternion_xyzw(pose[:3, :3]))
    publisher = node.create_publisher(
        TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher.publish(TFMessage(transforms=[message]))
    return publisher  # 지워지면 나중에 켠 노드가 받지 못한다.


class CubeTopics:
    """큐브 중심의 정답 위치를 /cube_pose로 내보낸다. 카메라 인식이 아니라 시뮬레이터 값이다.

    /set_cube_pose를 받으면 큐브를 그 자리에 다시 놓는다. 장면을 껐다 켜지 않고 반복 실험하기 위해서다.
    나머지 방해는 노드 파라미터로 받는다. 토픽과 달리 적용됐는지 답이 오고, 지금 값을 읽을 수 있다.
      cube_friction      큐브 마찰 계수
      publish_cube_pose  false면 /cube_pose를 끊는다. 인식이 끊긴 상황을 만들 때 쓴다.
    """

    def __init__(self, node, cube, world):
        self.node = node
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
    add_franka(stage, None if args.asset_drives else (args.stiffness, args.damping, args.armature))
    cube = None if args.no_objects else add_objects(world, args.cube)
    add_ros_graph()
    if args.camera:
        add_camera_topics(stage)
    set_camera_view(eye=[1.5, 0.9, 0.8], target=[0.35, -0.1, 0.15], camera_prim_path="/OmniverseKit_Persp")
    world.reset()
    rclpy.init()
    node = rclpy.create_node("pick_scene")
    topics = CubeTopics(node, cube, world) if cube else None
    camera_frame = publish_camera_frame(node) if args.camera else None  # noqa: F841
    print("pick_scene ready", flush=True)

    # 실제 시간보다 빨리 돌면 MoveIt의 계산 시간이 시뮬레이션에서 길어 보인다.
    next_tick = time.monotonic()
    frame_ms = []
    while app.is_running():
        started = time.monotonic()
        world.step(render=True)
        if topics and world.is_playing():
            topics.step()
        if args.stats:
            frame_ms.append((time.monotonic() - started) * 1e3)
            if len(frame_ms) == 10 * RENDER_HZ:
                print(f"frame_ms median {statistics.median(frame_ms):.2f} "
                      f"p95 {statistics.quantiles(frame_ms, n=20)[-1]:.2f} max {max(frame_ms):.1f}", flush=True)
                frame_ms.clear()
        next_tick = max(next_tick + 1 / RENDER_HZ, time.monotonic() - 0.1)
        time.sleep(max(0.0, next_tick - time.monotonic()))
    app.close()


main()
