"""Synthetic faces projected into the scanner frame at recorded zigzag poses."""
from math import cos, sin, pi
import numpy as np
from lane_course.observations import Perception
from lane_course.race import Race
from lane_course import course

def scan(pose, offsets):
    x,y,a = pose
    world = np.column_stack((np.full(len(offsets), -0.035), 1.72+offsets))
    return (world-[x,y]) @ np.array([[cos(a),-sin(a)],[sin(a),cos(a)]])

for side, sign in [('right',1),('left',-1),(None,0)]:
    perception = Perception()
    race = Race()
    race._enter('BUMPS_ZIGZAG', course.approach())
    for i, pose in enumerate([(0.63,1.45,2.44),(.61,1.47,2.43),(.59,1.49,2.42)]):
        perception.scan(scan(pose, np.linspace(-.09,.09,18)+sign*.16),pose)
        v,w = race.step(i*.1,pose,(.14,0),perception.scene)
        if i < 2:
            assert perception.scene.first is None
            assert race.state == 'BUMPS_ZIGZAG'
    assert perception.scene.first == side
    if not side:
        assert race.state == 'BUMPS_ZIGZAG'
        continue
    assert race.state == 'ROADWORKS'
    assert 0 < v <= race.speeds.slalom and abs(w)<=1.061
    print(side, v,w)
    x,y,a = pose
    for _ in range(600):
        v,w = race.step(1,(x,y,a),(v,w),perception.scene)
        x += .02*v*cos(a)
        y += .02*v*sin(a)
        a += .02*w
        if -.20 < x < .04:
            assert sign*(y-1.72) < -.105, (x,y)
        if x < -.20:
            break
    assert x < -.20
print("block checks passed")
