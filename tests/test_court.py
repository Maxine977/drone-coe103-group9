import math
import unittest

import numpy as np
from sim.court import Court, CourtOptics
from sim.rigid_body import RigidBody, from_euler, matrix


class CourtTests(unittest.TestCase):
    def test_level_translation_along_and_across_stripe(self):
        body = RigidBody()
        body.position[:] = [.75, .06, -.49]
        body.velocity[:] = [.31, -.14, 0.]
        for angle in (0., .62, math.pi / 2):
            rot = matrix(from_euler(0., 0., angle))
            optics = CourtOptics(Court(), 9)
            rate, quality = optics.sample(body, rot, 1)
            expected, _ = body.optics(rot)
            self.assertGreaterEqual(quality, 25)
            self.assertEqual(optics.with_line, 1)
            np.testing.assert_allclose(rate, expected, atol=1e-9)

    def test_stripe_on_opposite_sides_reverses_radial_bias(self):
        cam = CourtOptics(Court(), 9)
        left, right = (cam.refresh(np.array([.75, y, -.477]), np.eye(3)) for y in (-.08, .08))
        self.assertGreater(left[1, 2], .2)
        self.assertLess(right[1, 2], -.2)
        # Dots alone should not exhibit the same radial bias.
        dots = CourtOptics(Court(width_m=0), 9)
        self.assertLess(abs(dots.refresh(np.array([.75, .08, -.477]), np.eye(3))[1, 2]), .1)

    def test_sparse_or_invalid_geometry_cannot_supply_a_fix(self):
        cam = CourtOptics(Court(dot_pitch_m=.25), 9)
        # Below minimum depth, looking up, or just one straight edge without dots.
        for pos, rot in [([0., 0., -.07], np.eye(3)),
                         ([0., 0., -.5], matrix(from_euler(math.pi, 0., 0.))),
                         ([.5, 0., -.09], np.eye(3))]:
            self.assertIsNone(cam.refresh(np.array(pos), rot))
            self.assertEqual(cam.quality, 0)

    def test_oblique_projection_matches_stationary_world_points(self):
        # Independent finite difference of projected dot positions under
        # lens translation and yaw. No edge constraints for this test.
        cam = CourtOptics(Court(width_m=0), 17)
        pos = np.array([.12, .06, -.6])
        rot = matrix(from_euler(.22, -.16, .41))
        v = np.array([.24, -.1, .31])
        w = 1.7
        points, _ = cam.features(pos, rot)
        dt = 1e-7
        later = (points - v*dt) @ matrix(from_euler(0., 0., w*dt))
        def uv(p):
            return p[:, :2] / p[:, 2:]
        diff = (uv(later) - uv(points)).mean(axis=0) / dt
        np.testing.assert_allclose(cam.refresh(pos, rot) @ [*v, w], diff, atol=2e-7)
