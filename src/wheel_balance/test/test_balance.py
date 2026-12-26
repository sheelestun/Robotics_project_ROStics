import unittest
from wheel_balance.core import Balance


class TestBalance(unittest.TestCase):
    def setUp(self):
        self.b = Balance(.20)  # synthetic geometry
        self.b.sample(1., 0., 0., 1.)
        self.b.sample(1.1, 0., 0., 1.1)
        self.b.command(.1, 0., 1.1)

    def test_recorded_straight(self):
        # Cumulative readings at t=7.42 and 7.92 from the suspended test
        self.b.sample(1.2, .0368, .0027, 1.2)
        for t in (1.2, 1.4, 1.6):
            self.b.command(.1, 0., t)
        self.b.sample(1.7, .1647, .0952, 1.7)
        v, w = self.b.command(.1, 0., 1.7)
        self.assertLess(w, 0.)
        self.assertAlmostEqual(v-w*.1, .1)
        self.assertLess(v+w*.1, .1)

    def test_symmetric_limits(self):
        for direction in (1, -1):
            b = Balance(.2)
            for i in range(25):
                t = 1+i*.1
                b.sample(t, i*(.01+.008*direction), i*(.01-.008*direction), t)
                v, w = b.command(1.2, 0., t)
            self.assertLess(w*direction, 0)
            self.assertLessEqual(abs(w), .08)
            self.assertLessEqual(v+abs(w)*.1, .100001)
            self.assertGreaterEqual(v-abs(w)*.1, .08499)

    def test_stop_turn_reverse(self):
        self.b.sample(1.2, .01, .005, 1.2)
        for pair in ((.1, -.2), (-.1, 0.), (0., 0.)):
            self.assertEqual(self.b.command(*pair, 1.2), pair)

    def test_stalled(self):
        for i in range(1, 8):
            t = 1.1+i*.1
            self.b.sample(t, i*.01, 0., t)
            result = self.b.command(.1, 0., t)
        self.assertEqual(result, (0., 0.))

    def test_missing_stale_invalid(self):
        self.assertEqual(Balance(.2).command(.1, 0., 1.), (0., 0.))
        self.assertEqual(self.b.command(.1, 0., 2.), (0., 0.))
        for t, d in ((1.2, 9.), (1.1, 0.), (1.3, float('nan'))):
            self.b.sample(t, d, 0., 1.3)
            self.assertEqual(self.b.command(.1, 0., 1.3), (0., 0.))

    def test_invalid_width(self):
        with self.assertRaises(ValueError):
            Balance(0.)
