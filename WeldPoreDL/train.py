"""Train a three-hidden-layer neural network on normalized candidate crops."""
import argparse
import cv2 as cv
import numpy as np
from sklearn.neural_network import MLPClassifier
from detector import ROOT, features


def synthetic(rng, label):
    y, x = np.indices((48, 48))
    a = 155 + rng.uniform(-1, 1)*x + rng.uniform(-1, 1)*y
    a += rng.uniform(0, 18)*np.sin(x/rng.uniform(2, 10))
    center = tuple(map(int, rng.integers(22, 27, 2)))
    color = float(a[center[1], center[0]] - rng.uniform(30, 120))
    angle = int(rng.integers(180))
    if label:
        cv.ellipse(a, center, (12, int(rng.integers(9, 13))), angle, 0, 360, color, -1)
    else:
        kind = rng.integers(5)
        if kind == 0:
            cv.rectangle(a, (12, 12), (35, 35), color, -1)
        elif kind == 1:
            cv.circle(a, center, 11, color, 3)
        elif kind == 2:
            cv.fillPoly(a, [np.array([[12, 12], [36, 14], [25, 36]])], color)
        elif kind == 3:
            cv.ellipse(a, center, (14, int(rng.integers(2, 7))), angle, 0, 360, color, -1)
    a = cv.GaussianBlur(a, (9, 9), rng.uniform(.3, 2.4))
    return features((a + rng.normal(0, 7, a.shape)).clip(0, 255).astype('uint8'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=type(ROOT))
    args = parser.parse_args()
    rng = np.random.default_rng(73)
    rows = []
    for label, folder in enumerate(['negative', 'positive']):
        if args.data:
            for f in sorted((args.data / folder).glob('*.png')):
                rows.append((features(cv.imdecode(np.fromfile(f, np.uint8), 0)), label))
        else:
            rows.extend((synthetic(rng, label), label) for _ in range(3000))
    if len(set(y for _, y in rows)) != 2:
        parser.error('需要正负两类样本')
    rng.shuffle(rows)
    X, y = zip(*rows)
    net = MLPClassifier((32, 16, 8), random_state=73, max_iter=100, early_stopping=True)
    net.fit(np.stack(X), y)
    print('Validation accuracy:', net.best_validation_score_)
    np.savez_compressed(ROOT / 'model.npz', **{
        f'{key}{i}': arr for key, layers in [('w', net.coefs_), ('b', net.intercepts_)]
        for i, arr in enumerate(layers)})
