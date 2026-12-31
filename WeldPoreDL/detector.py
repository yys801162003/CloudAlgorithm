from pathlib import Path
import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parent


def features(patch):
    a = cv.resize(patch, (16, 16), interpolation=cv.INTER_AREA).astype(np.float32)
    return ((a - a.mean()) / max(a.std(), 6)).flatten()


def predict(batch):
    x = np.stack(batch)
    with np.load(ROOT / 'model.npz', allow_pickle=False) as params:
        for i in range(4):
            x = x @ params[f'w{i}'] + params[f'b{i}']
            if i < 3:
                x = np.maximum(x, 0)
    return 1 / (1 + np.exp(-x[:, 0].clip(-60, 60)))


def detect(image, threshold=.75, bright=False):
    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
    if bright:
        gray = 255 - gray
    smooth = cv.GaussianBlur(gray, (5, 5), 1)
    background = cv.blur(smooth, (51, 51))
    mask = cv.subtract(background, smooth) > 15
    contours = cv.findContours(mask.astype('uint8'), cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)[0]
    boxes, patches = [], []
    for c in contours:
        x, y, w, h = cv.boundingRect(c)
        side = max(w, h)
        if not 5 <= side <= 65 or min(w, h) < 3:
            continue
        center = (x + (w-1)/2, y + (h-1)/2)
        patches.append(features(cv.getRectSubPix(gray, (2*side, 2*side), center)))
        boxes.append((x, y, w, h))
    result = image.copy()
    hits = []
    if patches:
        for box, score in zip(boxes, predict(patches)):
            if score < threshold:
                continue
            x, y, w, h = box
            hits.append((len(hits)+1, x, y, w, h, round(float(score), 5)))
            cv.rectangle(result, box, (40, 90, 255), 2)
            cv.putText(result, str(len(hits)), (x, max(15, y-5)), 0, .55, (0, 235, 255), 2)
    return result, hits
