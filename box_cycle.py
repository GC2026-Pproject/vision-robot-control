"""Detect the marked start and O in the fixed 640x480 yellow-box task view."""
import base64
import time

import cv2
import numpy as np


def frame_from(obs):
    raw = np.frombuffer(base64.b64decode(obs["jpeg"], validate=True), np.uint8)
    image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
    if image is None or image.shape != (480, 640, 3):
        raise ValueError("Missing 640x480 task image")
    return image


def yellow_mask(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (13, 60, 65), (42, 255, 255))


def box_candidates(mask):
    # The marks are on the foreground sheet; discard the yellow tape on the base.
    crop = mask[280:435, 105:435]
    contours, _ = cv2.findContours(crop, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = []
    for c in contours:
        area = cv2.contourArea(c)
        if not 700 <= area <= 6000:
            continue
        (cx, cy), (w, h), _ = cv2.minAreaRect(c)
        if min(w, h) < 15 or max(w, h) / min(w, h) > 4.2 or area < 0.65 * w * h:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        boxes.append(((cx + 105, cy + 280), area, (x + 105, y + 280, bw, bh)))
    return boxes


def find_o(image):
    gray = cv2.cvtColor(image[265:400, 110:290], cv2.COLOR_BGR2GRAY)
    ink = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 21, 9)
    ink = cv2.morphologyEx(ink, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    rings, _ = cv2.findContours(ink, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for c in rings:
        x, y, w, h = cv2.boundingRect(c)
        if 35 <= w <= 85 and 27 <= h <= 70 and 0.65 < cv2.contourArea(c)/(w*h) < 0.88:
            if cv2.countNonZero(ink[y:y+h, x:x+w]) < 0.35 * w * h:
                candidates.append((110+x+w/2, 265+y+h/2, w/2, h/2))
    if len(candidates) != 1:
        raise RuntimeError("Could not identify the empty left O in the training camera layout")
    return candidates[0]


class BoxCycle:
    def __init__(self, obs):
        image = frame_from(obs)
        self.target = find_o(image)
        mask = yellow_mask(image)
        boxes = [b for b in box_candidates(mask) if 265 <= b[0][0] <= 385 and b[0][1] > 300]
        if len(boxes) != 1:
            raise RuntimeError("Expected one yellow box at the center start mark")
        _, self.area, self.start_rect = boxes[0]
        self.start_yellow = self.at_start(mask)
        self.home = list(obs["ticks"])
        self.last_pose = self.home.copy()
        self.started = self.last_progress = time.monotonic()
        self.extended = self.turned = self.released = False
        self.confirmations = self.final_samples = 0

    def at_start(self, mask):
        x, y, w, h = self.start_rect
        return cv2.countNonZero(mask[y:y+h, x:x+w])

    def box_at_o(self, mask):
        cx, cy, rx, ry = self.target
        return any(((x-cx)/rx)**2 + ((y-cy)/ry)**2 <= 1.0 and 0.55*self.area <= area <= 1.7*self.area
                   for (x, y), area, _ in box_candidates(mask))

    def placed_at_home(self, obs):
        if max(abs(a - b) for a, b in zip(self.home, obs["ticks"])) > 85:
            return False
        mask = yellow_mask(frame_from(obs))
        return self.at_start(mask) < self.start_yellow * 0.2 and self.box_at_o(mask)

    def status(self, obs):
        now = time.monotonic()
        ticks = obs["ticks"]
        if now - self.started > 420:
            raise RuntimeError("Time limit reached before placement and return were verified")
        if max(abs(p-q) for p,q in zip(self.last_pose, ticks)) >= 5:
            self.last_progress, self.last_pose = now, list(ticks)
        if now - self.last_progress > 15:
            raise RuntimeError("No measured joint progress for 15 seconds")
        if max(abs(ticks[i]-self.home[i]) for i in (1, 2)) > 160:
            self.extended = True
        if self.extended and abs(ticks[0]-self.home[0]) > 180:
            self.turned = True
            if ticks[5]-self.home[5] > 120:
                self.released = True
        home = max(abs(p-q) for p,q in zip(self.home, ticks)) <= 85
        if not (self.turned and home):
            if self.final_samples:
                raise RuntimeError("Pose drifted during final placement confirmation")
            return "move"
        # Hold position while checking independent camera frames. Do not start a second pick.
        mask = yellow_mask(frame_from(obs))
        placed = self.at_start(mask) < self.start_yellow * 0.2 and self.box_at_o(mask)
        self.confirmations = self.confirmations + 1 if placed and self.released else 0
        self.final_samples += 1
        if self.confirmations >= 3:
            return "complete"
        if self.final_samples >= 6:
            raise RuntimeError("Arm returned but box placement or gripper release could not be verified")
        return "observe"

