import math
import unittest
from contextlib import contextmanager

import radar_navigation.base_coordinates as bc
from radar_navigation.base_coordinates import native_command,canonical_wheels,canonical_pose,canonical_covariance


@contextmanager
def radar_on_native_rear():
    """The 2026-11-08 to 2026-11-15 mount: radar facing the TurtleBot's native rear."""
    saved=bc.RADAR_FACES_NATIVE_REAR,bc._S
    bc.RADAR_FACES_NATIVE_REAR,bc._S=True,-1
    try:yield
    finally:bc.RADAR_FACES_NATIVE_REAR,bc._S=saved


class CurrentMountTests(unittest.TestCase):
    def test_radar_faces_native_forward_so_everything_is_identity(self):
        # 2026-11-16 floor check: native forward is where the radar looks.
        self.assertFalse(bc.RADAR_FACES_NATIVE_REAR)
        self.assertEqual(native_command(.05,.2),(.05,.2))
        self.assertEqual(canonical_wheels(.1,.3),(.1,.3))
        q=(0,0,math.sin(.3),math.cos(.3))
        self.assertEqual(canonical_pose((1.,2.,0.),q),((1.,2.,0.),q))
        covariance=[float(i) for i in range(36)]
        self.assertEqual(canonical_covariance(covariance),covariance)


class MappingTests(unittest.TestCase):
    def check_commands_and_wheels_agree(self):
        for v,w in [(0.,0.),(.04,0.),(0.,.2),(.02,-.14),(.03,.12)]:
            nv,nw=native_command(v,w)
            native_left,native_right=nv-nw*.287/2,nv+nw*.287/2
            left,right=canonical_wheels(native_left,native_right)
            self.assertAlmostEqual((left+right)/2,v)
            self.assertAlmostEqual((right-left)/.287,w)

    def test_commands_and_wheel_mapping_agree_for_both_mounts(self):
        self.check_commands_and_wheels_agree()
        with radar_on_native_rear():
            self.check_commands_and_wheels_agree()

    def test_rear_mount_half_turn_preserves_a_curved_path(self):
        # Native forward moves radar-facing robot backward; positive yaw stays left.
        with radar_on_native_rear():
            for theta in [0.,.2,-1.3,math.pi]:
                x,y=math.sin(theta),1-math.cos(theta)
                p,q=canonical_pose((x,y,0),(0,0,math.sin(theta/2),math.cos(theta/2)))
                self.assertAlmostEqual(p[0],-math.sin(theta))
                self.assertAlmostEqual(p[1],math.cos(theta)-1)
                yaw=2*math.atan2(q[2],q[3]);self.assertAlmostEqual(yaw,theta)
                # Chain R(pi) * T(native) * R(pi) has same yaw and world origin.
                nx,ny=math.cos(theta)*(-1),math.sin(theta)*(-1)
                self.assertAlmostEqual(-nx,math.cos(yaw))
                self.assertAlmostEqual(-ny,math.sin(yaw))

    def test_rear_mount_covariance_cross_terms_rotate_with_axes(self):
        with radar_on_native_rear():
            vector=[1,2,3,4,5,6];rotated=[-1,-2,3,-4,-5,6]
            covariance=[a*b for a in vector for b in vector]
            self.assertEqual(canonical_covariance(covariance),[a*b for a in rotated for b in rotated])
            self.assertEqual(canonical_covariance(canonical_covariance(covariance)),covariance)
        with self.assertRaises(ValueError):canonical_covariance([0]*35)
