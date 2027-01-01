"""Coarse torso colour in the existing image owner; never biometric identity.

Uses the installed OpenCV HSV conversion on at most 24x24 sampled pixels.
Mixed/unsupported crops return unknown. No extra model, camera or tracker.
"""
def clothing_color(frame, box):
    import cv2
    import numpy as np
    if frame.pixel_format not in {"RGB888", "BGR888"}:
        return None
    width, height = frame.width, frame.height
    x0 = int((box.xmin+.25*(box.xmax-box.xmin))*width)
    x1 = int((box.xmax-.25*(box.xmax-box.xmin))*width)
    y0 = int((box.ymin+.22*(box.ymax-box.ymin))*height)
    y1 = int((box.ymin+.55*(box.ymax-box.ymin))*height)
    if x1-x0 < 4 or y1-y0 < 4:
        return None
    raw = np.frombuffer(frame.image_bytes, dtype=np.uint8).reshape(height, frame.stride_bytes)
    xs = np.linspace(x0, x1-1, min(24,x1-x0), dtype=int)
    ys = np.linspace(y0, y1-1, min(24,y1-y0), dtype=int)
    crop = raw[:, :width*3].reshape(height, width, 3)[ys[:,None], xs]
    # libcamera names the packed words; RGB888 bytes are B,G,R (as in the
    # existing LiteRT _frame_rgb), BGR888 bytes are R,G,B.
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV if frame.pixel_format == "RGB888" else cv2.COLOR_RGB2HSV).reshape(-1,3)
    counts = {}
    for h,s,v in hsv:
        color = ("black" if v < 55 else "white" if s < 45 and v > 185 else "gray" if s < 55
                 else "red" if h < 10 or h >= 170 else "orange" if h < 23
                 else "yellow" if h < 35 else "green" if h < 88 else "blue" if h < 135 else "purple")
        counts[color] = counts.get(color, 0)+1
    winner = max(counts, key=counts.get)
    return winner if counts[winner] >= .65*len(hsv) else None
