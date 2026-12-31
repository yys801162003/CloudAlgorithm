import unittest
import cv2 as cv
import numpy as np
from detect import detect


def sample():
    y, x = np.indices((240, 640))
    img = 95 + 85*np.exp(-((y-120)/60)**2) + 5*np.sin(x/6)
    img += np.random.default_rng(42).normal(0, 4, img.shape)
    img = img.astype(np.uint8)
    for center, radius in [((110, 105), 5), ((310, 134), 10), ((510, 110), 16)]:
        cv.circle(img, center, radius, 60, -1)
    cv.line(img, (180, 120), (250, 130), 65, 5)
    return img


class Tests(unittest.TestCase):
    def test_dark(self):
        self.assertEqual([round(h[0]) for h in detect(sample())], [110, 310, 510])

    def test_bright(self):
        self.assertEqual(len(detect(255-sample(), mode="bright")), 3)

    def test_roi(self):
        self.assertAlmostEqual(detect(sample(), roi=(400, 40, 200, 160))[0][0], 510, delta=1)

    def test_blank(self):
        self.assertFalse(detect(np.full((180, 240), 90, np.uint8)))


if __name__ == "__main__":
    cv.imwrite("demo.png", sample())
    unittest.main()
