"""The last touch on every picture: glow round the lights, darker corners, a little grain."""
import cv2
import numpy as np


def polish(img, seed=0):
    """img: 8 bit BGR"""
    h, w = img.shape[:2]
    a = img.astype(np.float32) / 255
    grey = a @ np.float32([.114, .587, .299])
    a = np.clip(grey[..., None] + (a - grey[..., None]) * 1.22, 0, 1)                    # richer colours
    top = a.max(2, keepdims=True)
    colour = top - a.min(2, keepdims=True)
    bright = a * np.clip((top - .62) / .38, 0, 1) ** 1.6 * (.35 + .9 * colour)          # saturated lights glow most
    small = cv2.resize(bright, (w // 4, h // 4), interpolation=cv2.INTER_AREA)
    glow = sum(k * cv2.GaussianBlur(small, (0, 0), w / 4 * s) for k, s in ((.50, .004), (.42, .012), (.40, .035)))
    glow = cv2.resize(glow, (w, h), interpolation=cv2.INTER_LINEAR)
    a = 1 - (1 - a) * (1 - np.clip(glow, 0, 1))
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    d = ((x / w - .5) ** 2 + (y / h - .5) ** 2)
    a *= (1 - .75 * np.clip(d - .10, 0, 1))[..., None]
    a += np.random.default_rng(seed).normal(0, .008, (h // 2, w // 2, 1)).astype(np.float32).repeat(2, 0).repeat(2, 1)[:h, :w]
    return (np.clip(a, 0, 1) * 255 + .5).astype(np.uint8)
