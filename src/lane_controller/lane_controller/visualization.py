import cv2
import numpy as np

from .detector import Detection


def render_debug(rgb: np.ndarray, detection: Detection) -> np.ndarray:
    """Render the input, ROI with estimates, and both masks as a 2×2 RGB image."""
    height, width = rgb.shape[:2]
    top, bottom = detection.roi_top, detection.roi_bottom
    estimate = detection.estimate
    annotated = rgb.copy()
    cv2.rectangle(annotated, (0, top), (width - 1, bottom - 1), (220, 80, 230), 2)
    cv2.line(annotated, (0, estimate.sample_y), (width - 1, estimate.sample_y), (0, 180, 220), 1)
    for x, color in ((estimate.yellow_x, (250, 220, 0)), (estimate.white_x, (255, 255, 255))):
        if x is not None:
            cv2.circle(annotated, (x, estimate.sample_y), 8, (0, 0, 0), -1)
            cv2.circle(annotated, (x, estimate.sample_y), 5, color, -1)
    if estimate.valid:
        cv2.circle(annotated, (round(estimate.center_x), estimate.sample_y), 5, (50, 240, 70), -1)
    cv2.drawMarker(
        annotated,
        (estimate.target_x, estimate.sample_y),
        (255, 80, 80),
        cv2.MARKER_CROSS,
        18,
        2,
    )

    panels = [rgb.copy(), annotated]
    for mask in (detection.yellow_mask, detection.white_mask):
        canvas = np.zeros_like(rgb)
        canvas[top:bottom] = cv2.cvtColor(mask, cv2.COLOR_GRAY2RGB)
        panels.append(canvas)
    center = f' x={estimate.center_x:g}' if estimate.valid else ''
    for panel, caption in zip(panels, ('RGB input', f'ROI: {estimate.reason}{center}', 'Yellow mask', 'White mask')):
        cv2.rectangle(panel, (0, 0), (width - 1, min(32, height - 1)), (20, 24, 30), -1)
        cv2.putText(panel, caption, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA)
    return np.vstack((np.hstack(panels[:2]), np.hstack(panels[2:])))
