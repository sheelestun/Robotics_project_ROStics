"""Offline sensitivity study. Run alongside the robot's lane_course package."""
from math import sin, cos, copysign
from collections import Counter, deque
import numpy as np
from track_full_core import FullCourseConfig, Race, Speeds, Perception, course

def simulate(bay, lag, offset, gain, cfg, delay=0, trace=None):
    dt = .025
    queue = deque([(0.,0.)]*round(delay/dt))
    p = Perception()
    occupied = course.BAY_X['right' if bay=='left' else 'left']
    for _ in range(3):
        p.scan(np.array([[occupied+1.9+i, .83] for i in (-.03,0,.03)]),(-1.9,.04,0))
    assert p.scene.free == bay
    r = Race(Speeds(parking=cfg.speed_parking))
    r._enter('ROADWORKS', course.roadworks('right'))
    x,y,a = -1.62,.04+offset,0
    v=w=vf=wf=held=best=0.
    entered=False
    for i in range(1600):
        vf=.8*vf+.2*abs(v)
        wf=.85*wf+.15*abs(w)
        vd,wd=r.step(i*dt,(x,y,a),(vf,wf),p.scene)
        turn=r.state in ('TURN_IN','TURN_OUT')
        limit=cfg.w_max_turn if turn else cfg.w_max_reverse if vd<0 else cfg.w_max_drive
        u=max(-limit,min(limit,cfg.w_ff*wd+cfg.w_fb*(wd-w)))
        if turn and abs(wd)>.001 and abs(u)<cfg.w_turn_min_cmd:
            u=copysign(cfg.w_turn_min_cmd,wd)
        if not turn and not vd:
            u=0
        c,s=cos(a),sin(a)
        if trace is not None:
            trace.append((x,y,a,r.state))
        dx=x-course.BAY_X[bay]
        entered |= abs(dx+.066*c)<.26 and .48<=y+.066*s<.60 and s>.8 and v>.01
        if entered and abs(v)<.009 and abs(w)<.03 and not vd and not u and all(
            abs(dx+f*c-b*s)<.2595 and .48<=y+f*s<1.1595
            for f in (-.213,.066) for b in (-.11025,.11025)):
            held+=dt
            best=max(best,held)
        else:
            held=0.
        if r.state=='TO_GATE' and abs(y-.04)<.15 and c>.85 and v>.02:
            return 'ok' if best>=2 else 'miss',round(i*dt,2),round(best,2)
        # Approximate closed-loop speed response, no motor or ROS commands.
        queue.append((vd,u))
        vd,u=queue.popleft()
        v+=dt/(lag+dt)*(vd-v)
        w+=dt/(lag+dt)*(gain*u-w)
        x+=v*c*dt
        y+=v*s*dt
        a+=w*dt
    return r.state,40,round(best,2)

if __name__=='__main__':
    for bay in course.BAY_X:
        cfg=FullCourseConfig()
        print(bay,simulate(bay,.12,0,1,cfg))
        for lag in (.06,.12,.20,.30):
            print(lag,Counter(simulate(bay,lag,d,g,cfg)[0] for d in (-.04,0,.04) for g in (.7,1.,1.3)))
    for delay in (.05,.10,.15):
        outcomes = Counter(simulate(bay,l,d,g,FullCourseConfig(),delay)[0]
                           for bay in course.BAY_X for l in (.12,.25)
                           for d in (-.04,.04) for g in (.7,1.,1.3))
        print("delay",delay,outcomes)
