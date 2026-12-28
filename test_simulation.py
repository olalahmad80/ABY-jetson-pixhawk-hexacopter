import unittest
from simulate import Flight, FPS, render


class TestSimulation(unittest.TestCase):
    def test_outcomes(self):
        for pad in [None, 2, 6, 9]:
            with self.subTest(pad=pad):
                f = Flight(pad)
                for _ in range(40 * FPS):
                    f.step()
                    if f.phase == 'Landed':
                        break
                self.assertEqual(f.phase, 'Landed')
                self.assertEqual(f.z, 0)
                self.assertEqual(f.reason, 'Distance reached' if pad is None else 'H confirmed')
                self.assertAlmostEqual(f.x, pad or 10., delta=.45)
                self.assertEqual(render([f], 0).size, (1280, 800))
