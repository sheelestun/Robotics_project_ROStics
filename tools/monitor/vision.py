"""Diagnostic overlay. Never used to steer the full-course controller."""
import cv2
import numpy as np
from lane_controller.detector import detect_lane

REASONS = {'ok':'Обе линии', 'boundaries_missing':'Нет обеих границ',
           'white_missing':'Нет белой линии', 'yellow_missing':'Нет жёлтой линии',
           'implausible_width':'Ширина полосы вне допуска'}


def inspect_frame(frame, signal):
    h,w = frame.shape[:2]
    d = detect_lane(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    e = d.estimate
    view = frame.copy()
    roi = view[d.roi_top:d.roi_bottom]
    tint = roi.copy()
    tint[d.yellow_mask != 0] = (0,210,255)
    tint[d.white_mask != 0] = (255,190,20)
    cv2.addWeighted(tint,.55,roi,.45,0,roi)
    for y in (d.roi_top,d.roi_bottom-1):
        cv2.line(view,(0,y),(w-1,y),(168,149,136),1)
    y=e.sample_y
    cv2.line(view,(0,y),(w-1,y),(190,180,180),1)
    for x,c in ((e.yellow_x,(0,210,255)),(e.white_x,(255,190,20))):
        if x is not None:
            cv2.circle(view,(x,y),8,(10,10,10),-1)
            cv2.circle(view,(x,y),6,c,-1)
    cv2.drawMarker(view,(e.target_x,y),(90,90,255),cv2.MARKER_CROSS,24,3)
    if e.valid:
        x=round(e.center_x)
        cv2.arrowedLine(view,(e.target_x,h-10),(x,y),(80,255,140),3)
    if signal:
        name,x,y=signal
        cv2.circle(view,(x,y),18,dict(red=(0,0,255),green=(0,255,0),yellow=(0,255,255))[name],3)
    masks=np.zeros_like(frame)
    masks[d.roi_top:d.roi_bottom][d.yellow_mask!=0]=(0,210,255)
    masks[d.roi_top:d.roi_bottom][d.white_mask!=0]=(255,190,20)
    return dict(reason=REASONS.get(e.reason,e.reason),offset=round(e.center_x-e.target_x,1) if e.valid else None,
                signal=signal[0] if signal else None,left=e.yellow_x,right=e.white_x),view,masks


def jpg(frame):
    if frame.shape[1]>384:
        frame=cv2.resize(frame,(384,round(frame.shape[0]*384/frame.shape[1])),interpolation=cv2.INTER_AREA)
    ok,encoded=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,48])
    if not ok:
        raise ValueError('JPEG')
    return encoded.tobytes()
