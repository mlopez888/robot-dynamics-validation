"""Sanity checks for the separately constructed Python mechanical model."""
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "scripts"))
from two_link_reference import Params, derivative, energy, geometry, mass_matrix, rk4_step


class ReferenceChecks(unittest.TestCase):
    def test_com_geometry(self):
        p = Params()
        positions, jac = geometry(p, math.pi / 2, 0)
        self.assertAlmostEqual(positions[0][0], 0.5)
        self.assertAlmostEqual(positions[1][0], 1.5)
        self.assertAlmostEqual(positions[0][1], 0)
        self.assertAlmostEqual(positions[1][1], 0)
        self.assertAlmostEqual(jac[1][0][1], 1.5)
        self.assertAlmostEqual(jac[1][1][1], 0.5)

    def test_mass_and_energy_from_aligned_motion(self):
        p = Params(g=0)
        m = mass_matrix(p, 0, 0)
        self.assertAlmostEqual(m[0][0], 8 / 3)
        self.assertAlmostEqual(m[0][1], 5 / 6)
        self.assertAlmostEqual(m[1][1], 1 / 3)
        self.assertAlmostEqual(energy(p, (0, 0, 1, 0)), 4 / 3)

    def test_static_equilibrium_and_damping(self):
        p = Params()
        self.assertEqual(derivative(p, (0, 0, 0, 0)), (0, 0, 0.0, 0.0))
        self.assertEqual(rk4_step(p, (0, 0, 0, 0), 0.1), (0, 0, 0.0, 0.0))
        # With gravity disabled, damping alone dissipates kinetic energy.
        p = Params(g=0, b1=0.2, b2=0.1)
        start = (0.3, -0.4, 0.5, -0.2)
        self.assertLess(energy(p, rk4_step(p, start, 0.001)), energy(p, start))


if __name__ == "__main__":
    unittest.main()
