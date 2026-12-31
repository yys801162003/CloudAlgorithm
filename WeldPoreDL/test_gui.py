import os
import tempfile
from pathlib import Path
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
import cv2 as cv
import numpy as np
from app import QApplication, Window

app = QApplication([])
window = Window()
window.show()
app.processEvents()
assert window.table.rowCount() == 3
assert all(not v.pixmap().isNull() for v in window.views)
with tempfile.TemporaryDirectory() as folder:
    path = Path(folder)
    window.export(path)
    assert len((path/'demo_marked.csv').read_text(encoding='utf-8-sig').splitlines()) == 4
    assert (path/'demo_marked.png').is_file()
    bright = path/'反色.png'
    cv.imencode('.png', 255-window.image)[1].tofile(bright)
    window.bright.setChecked(True)
    window.load(bright)
    assert len(window.hits) == 3
    window.image = np.zeros_like(window.image)
    window.threshold.setValue(.8)
    assert window.table.rowCount() == 0
window.close()
print('OK')
