"""Local image tracking and fresh bottle selection after stopping."""
import cv2
import numpy as np


def current_bottle(detections):
    """Choose a current detection, independent of the pre-movement target.

    Prefer the largest visible bottle box; preserve response order for ties.
    Area is a deterministic selection rule, not a distance measurement.
    """
    candidates = [d for d in detections if d['target'] == 'bottle']
    if not candidates:
        raise RuntimeError('停车后未识别到水瓶，未获得新的RGB-D目标；可在网页重新扫描')
    return max(candidates, key=lambda d: (d['x_max']-d['x_min'])*(d['y_max']-d['y_min']))


class SelectionTracker:
    def __init__(self, image, bbox):
        x1, y1, x2, y2 = map(int, bbox)
        h, w = image.shape[:2]
        if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h):
            raise RuntimeError('选择框超出原图')
        self.bbox = (x1, y1, x2, y2)
        self.template = cv2.cvtColor(image[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY)
        if min(self.template.shape) < 10 or self.template.std() < 8:
            raise RuntimeError('所选水瓶缺少可跟踪纹理，请重新识别')

    def update(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        x1, y1, x2, y2 = self.bbox
        bw, bh = x2-x1, y2-y1
        # Small local search prevents jumping to a different bottle elsewhere.
        margin = max(24, round(max(bw, bh)*.4))
        left, top = max(0, x1-margin), max(0, y1-margin)
        roi = gray[top:min(gray.shape[0], y2+margin), left:min(gray.shape[1], x2+margin)]
        matches = []
        for factor in (.88, .94, 1., 1.06, 1.12):
            width, height = round(bw*factor), round(bh*factor)
            if width > roi.shape[1] or height > roi.shape[0] or min(width, height) < 10:
                continue
            template = cv2.resize(self.template, (width, height))
            scores = cv2.matchTemplate(roi, template, cv2.TM_CCOEFF_NORMED)
            _, score, _, (x, y) = cv2.minMaxLoc(scores)
            alternate = scores.copy()
            radius_x, radius_y = max(1, width//2), max(1, height//2)
            alternate[max(0,y-radius_y):y+radius_y+1, max(0,x-radius_x):x+radius_x+1] = -1
            if float(alternate.max()) > max(.80, score-.04):
                raise RuntimeError('水瓶跟踪存在多个相似目标')
            matches.append((score, (left+x, top+y, left+x+width, top+y+height)))
        if not matches or max(matches)[0] < .80:
            raise RuntimeError('所选水瓶跟踪丢失，请重新识别')
        score, box = max(matches)
        for other_score, other in matches:
            if other_score > score-.04 and np.hypot(other[0]-box[0], other[1]-box[1]) > min(bw,bh)*.5:
                raise RuntimeError('水瓶跟踪存在歧义')
        # Keep the original appearance reference to avoid cumulative drift.
        self.bbox = box
        return box
