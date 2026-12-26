import unittest
from pathlib import Path

import numpy as np

import multirotor as m

DATA = Path(__file__).resolve().parent.parent / "data"


def flight(name):
    return np.loadtxt(DATA / f"{name}.csv", delimiter=",", skiprows=1)


class SimulinkResults(unittest.TestCase):
    def test_first_model_drifts_too_little_and_to_the_wrong_side(self):
        x = flight("quadcopter_flight")
        self.assertAlmostEqual(x[-1, 1], 18.589, places=2)
        self.assertAlmostEqual(x[-1, 2], -18.588, places=2)
        self.assertAlmostEqual(x[-1, 1] / flight("quadcopter_corrected")[-1, 2], m.M, places=3)

    def test_corrected_models_accelerate_with_g_times_the_tilt(self):
        for name in ("quadcopter_corrected", "hexacopter_corrected"):
            x = flight(name)
            late = x[x[:, 0] > 4]
            for column, sign in ((1, -1), (2, 1)):
                acceleration = 2 * np.polyfit(late[:, 0], late[:, column], 2)[0]
                self.assertAlmostEqual(acceleration, sign * m.G * 0.1, places=3)

    def test_both_vehicles_fly_the_same_path(self):
        np.testing.assert_allclose(flight("quadcopter_corrected"), flight("hexacopter_corrected"), atol=1e-4)

    def test_height_overshoots_by_a_quarter(self):
        self.assertAlmostEqual(flight("quadcopter_corrected")[:, 3].max(), 1.245, places=3)


if __name__ == "__main__":
    unittest.main()
