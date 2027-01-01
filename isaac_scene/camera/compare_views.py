"""카메라 후보 자리에서 큐브가 얼마나 보이는지 비교한다. 기록한 움직임을 다시 세워 놓고 찍는다.

    ~/isaac/env_isaaclab/bin/python isaac_scene/camera/compare_views.py --motion motion.csv --out views.csv

보이는 비율 = 로봇이 있을 때 보이는 큐브 픽셀 / 로봇을 숨겼을 때 보이는 큐브 픽셀.
모든 후보가 똑같은 순간을 찍으므로, 차이는 카메라 자리에서만 생긴다.
"""
import argparse
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

parser = argparse.ArgumentParser()
parser.add_argument("--motion", required=True)
parser.add_argument("--out", required=True)
parser.add_argument("--azimuths", type=float, nargs="+", default=[-90, -45, 0, 45, 90])
parser.add_argument("--elevations", type=float, nargs="+", default=[25, 45, 65])
parser.add_argument("--no-top", action="store_true", help="바로 위의 후보를 뺀다")
parser.add_argument("--every", type=int, default=1, help="기록을 몇 줄마다 하나씩 쓸지. 재확인은 적어서 모두 쓴다")
parser.add_argument("--renders", type=int, default=6,
                    help="세운 뒤 읽기 전에 그리는 횟수. 3이면 이전 순간의 그림이 섞였고, 6과 12는 결과가 같았다")
parser.add_argument("--images", help="후보마다 색 영상을 남길 폴더")
parser.add_argument("--image-row", type=int, default=0, help="색 영상을 남길 기록의 줄 번호")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.semantics import add_labels  # noqa: E402
from pxr import UsdGeom, UsdLux  # noqa: E402

import scene_parts  # noqa: E402
from camera import camera_geometry as cg  # noqa: E402


def cube_pixels(annotator):
    data = annotator.get_data()
    ids = [int(i) for i, label in data["info"]["idToLabels"].items() if label.get("class") == "cube"]
    return int(np.isin(data["data"], ids).sum())


def main():
    with open(args.motion) as f:
        rows = [r for i, r in enumerate(csv.DictReader(f)) if i % args.every == 0 or r["state"] == "recheck"]
    joint_names = list(rows[0])[10:]

    world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
    stage = omni.usd.get_context().get_stage()
    UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(1000)
    scene_parts.add_franka(stage, None)
    cube = scene_parts.add_objects(world, (0.45, 0.0, 0.0))
    add_labels(cube.prim, labels=["cube"], instance_name="class")
    robot = world.scene.add(SingleArticulation(scene_parts.FRANKA, name="franka"))

    views = [(a, e) for e in args.elevations for a in args.azimuths]
    if not args.no_top:
        views.append((0.0, 90.0))
    segmentations, colors = [], []
    for i, (azimuth, elevation) in enumerate(views):
        path = f"/World/Views/v{i}"
        scene_parts.add_camera(stage, path, cg.look_at(cg.eye_position(azimuth, elevation)))
        product = rep.create.render_product(path, (cg.WIDTH, cg.HEIGHT))
        for name, out in (("semantic_segmentation", segmentations), ("rgb", colors)):
            if name == "rgb" and not args.images:
                continue
            annotator = rep.AnnotatorRegistry.get_annotator(name)
            annotator.attach(product)
            out.append(annotator)

    world.reset()
    world.get_physics_context().set_gravity(0.0)  # 손에 쥔 큐브를 적힌 자리에 그대로 두려는 것이다.
    indices = [robot.get_dof_index(n) for n in joint_names]
    visual = UsdGeom.Imageable(stage.GetPrimAtPath(scene_parts.FRANKA))

    def pose(row):
        """적힌 순간을 세운다. 물리 계산이 밀어내기 전에 찍도록, 세울 때마다 한 걸음만 간다."""
        q = np.zeros(robot.num_dof)
        q[indices] = [float(row[n]) for n in joint_names]
        robot.set_joint_positions(q)
        robot.set_joint_velocities(np.zeros_like(q))
        cube.set_world_pose(np.array([float(row[f"cube_{k}"]) for k in "xyz"]),
                            np.array([float(row[f"cube_q{k}"]) for k in "wxyz"]))
        cube.set_linear_velocity(np.zeros(3))
        cube.set_angular_velocity(np.zeros(3))
        world.step(render=False)
        for _ in range(args.renders):
            world.render()

    counts = np.zeros((2, len(rows), len(views)), int)
    for hidden in (1, 0):
        (visual.MakeInvisible if hidden else visual.MakeVisible)()
        for i, row in enumerate(rows):
            pose(row)
            counts[hidden, i] = [cube_pixels(s) for s in segmentations]
            if args.images and not hidden and i == args.image_row:
                for _ in range(20):  # 색 영상은 여러 장을 겹쳐야 깨끗해진다.
                    world.render()
                from PIL import Image
                Path(args.images).mkdir(parents=True, exist_ok=True)
                for (a, e), color in zip(views, colors):
                    Image.fromarray(color.get_data()[..., :3]).save(Path(args.images, f"az{a:.0f}_el{e:.0f}.png"))

    with open(args.out, "w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["trial", "time", "state", "azimuth", "elevation", "pixels", "pixels_without_robot"])
        for i, row in enumerate(rows):
            for j, (a, e) in enumerate(views):
                writer.writerow([row["trial"], row["time"], row["state"], a, e, counts[0, i, j], counts[1, i, j]])
    app.close()


main()
