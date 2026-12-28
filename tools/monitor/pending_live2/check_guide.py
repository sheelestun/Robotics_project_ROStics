import math
import unittest
import numpy as np
from track_full_core import tape_clearance, edge_trim, release_drag, road_view

class TestGuide(unittest.TestCase):
    def test_sides(self):
        for side in (-1,1):
            frame=np.full((240,320,3),65,np.uint8)
            frame[:,220:231]=(255,255,255) if side==1 else (0,200,255)
            frame[:,245:]=205
            if side<0: frame=frame[:,::-1].copy()
            self.assertGreater(tape_clearance(frame)*side,0.5)
            self.assertFalse(road_view(frame)[0])

    def test_transverse(self):
        frame=np.full((240,320,3),60,np.uint8)
        frame[144:174,:]=220
        self.assertEqual(tape_clearance(frame),0)

    def test_no_trim(self):
        for prior,edge,dt,stage,fwd in [(0,1,.05,'BUMPS_ZIGZAG',True),(-1,1,.04,'BUMPS_ZIGZAG',True),(1,1,.3,'BUMPS_ZIGZAG',True),(1,1,.02,'ROADWORKS',True),(1,1,.02,'BUMPS_ZIGZAG',False)]:
            self.assertEqual(edge_trim(prior,edge,dt,stage,fwd),0)
        self.assertEqual(edge_trim(1,1,.05,'BUMPS_ZIGZAG',True),.12)

    def test_drag(self):
        self.assertEqual(release_drag(-.25,.11,.14,.02),-.25)
        self.assertEqual(release_drag(.1,.11,.01,.02),.1)
        self.assertAlmostEqual(release_drag(-.25,.11,.01,.18),-.25/math.e)
