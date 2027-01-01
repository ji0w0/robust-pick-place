import unittest

import numpy as np

import camera_geometry as cg

K = [cg.FOCAL, 0, cg.WIDTH / 2, 0, cg.FOCAL, cg.HEIGHT / 2, 0, 0, 1]


class CameraGeometry(unittest.TestCase):
    def views(self):
        for azimuth in (-90, -45, 0, 45, 90, 180):
            for elevation in (25, 45, 65, 90):
                yield cg.look_at(cg.eye_position(azimuth, elevation))

    def test_target_is_at_image_center(self):
        for pose in self.views():
            u, v, depth = cg.project(cg.TARGET, K, pose)
            np.testing.assert_allclose([u, v, depth], [cg.WIDTH / 2, cg.HEIGHT / 2, cg.DISTANCE], atol=1e-6)

    def test_rotation_is_proper(self):
        # 축 하나가 뒤집힌 행렬은 그림으로는 그럴듯해 보여서 행렬식으로 잡는다.
        for pose in self.views():
            np.testing.assert_allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-9)
            self.assertAlmostEqual(np.linalg.det(pose[:3, :3]), 1.0)

    def test_directions_from_front(self):
        # 로봇 맞은편에서 보면 로봇의 왼쪽(+y)은 영상의 오른쪽, 위(+z)는 영상의 위쪽이다.
        pose = cg.look_at(cg.eye_position(0, 45))
        x, y, z = cg.TARGET
        self.assertGreater(cg.project((x, y + 0.1, z), K, pose)[0], cg.WIDTH / 2)
        self.assertLess(cg.project((x, y, z + 0.1), K, pose)[1], cg.HEIGHT / 2)

    def test_unproject_undoes_project(self):
        point = np.array([0.38, 0.17, 0.05])
        for pose in self.views():
            np.testing.assert_allclose(cg.unproject(*cg.project(point, K, pose), K, pose), point, atol=1e-9)

    def test_quaternion_round_trip(self):
        for pose in self.views():
            r = pose[:3, :3]
            np.testing.assert_allclose(cg.rotation_from_xyzw(cg.quaternion_xyzw(r)), r, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
