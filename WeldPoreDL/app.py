import csv
import sys
from pathlib import Path
import cv2 as cv
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QDoubleSpinBox, QCheckBox, QTableWidget, QTableWidgetItem,
    QFileDialog, QMessageBox, QHeaderView)
from detector import ROOT, detect

HEADERS = ['编号', '左上 X', '左上 Y', '宽度 px', '高度 px', '模型得分']


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('WeldPore DL  |  焊缝气孔检测')
        self.resize(1120, 680)
        self.setStyleSheet("""
            QWidget {background:#101c2b;color:#e2ebf5;font-size:15px}
            QPushButton {background:#126b78;padding:10px 18px;border-radius:5px}
            QPushButton:hover {background:#158493}
            QHeaderView::section,QDoubleSpinBox {background:#203347;padding:7px}
            QTableWidget {gridline-color:#304457}
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 22, 22, 22)
        bar = QHBoxLayout()
        layout.addLayout(bar)
        self.threshold = QDoubleSpinBox()
        self.threshold.setRange(.01, .99)
        self.threshold.setSingleStep(.05)
        self.threshold.setValue(.75)
        self.bright = QCheckBox('亮孔模式')
        for title, action in [('打开图片', self.choose), ('合成示例', lambda: self.load(ROOT/'demo.png'))]:
            button = QPushButton(title)
            button.clicked.connect(action)
            bar.addWidget(button)
        bar.addStretch()
        bar.addWidget(QLabel('得分阈值'))
        bar.addWidget(self.threshold)
        bar.addWidget(self.bright)
        save = QPushButton('导出 PNG 和 CSV')
        save.clicked.connect(self.save)
        bar.addWidget(save)
        self.status = QLabel()
        self.status.setStyleSheet('font-size:20px;color:#66e0cf;padding:10px 0')
        layout.addWidget(self.status)
        panels = QHBoxLayout()
        layout.addLayout(panels, 2)
        self.views = []
        for title in ['原始图像', '检测结果  /  红框为疑似气孔']:
            col = QVBoxLayout()
            panels.addLayout(col, 1)
            col.addWidget(QLabel(title))
            view = QLabel()
            view.setAlignment(Qt.AlignCenter)
            view.setMinimumSize(280, 160)
            view.setStyleSheet('background:#080f18')
            from PySide6.QtWidgets import QSizePolicy
            view.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
            col.addWidget(view, 1)
            self.views.append(view)
        self.table = QTableWidget(0, len(HEADERS))
        self.table.setHorizontalHeaderLabels(HEADERS)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        layout.addWidget(self.table, 1)
        layout.addWidget(QLabel('合成数据训练模型   •   请人工复核，零检出不能排除缺陷'))
        self.load(ROOT/'demo.png')
        self.threshold.valueChanged.connect(self.run)
        self.bright.toggled.connect(self.run)

    def choose(self):
        path, _ = QFileDialog.getOpenFileName(self, '打开焊缝图像', '', '图片 (*.png *.bmp *.jpg *.jpeg *.tif *.tiff);;所有文件 (*)')
        if path:
            self.load(Path(path))

    def load(self, path):
        try:
            image = cv.imdecode(np.fromfile(path, np.uint8), cv.IMREAD_COLOR)
            if image is None:
                raise ValueError('无法解码图片')
        except (OSError, cv.error, ValueError) as error:
            QMessageBox.warning(self, '读取失败', str(error))
            return
        self.path, self.image = path, image
        self.run()

    def run(self):
        self.result, self.hits = detect(self.image, self.threshold.value(), self.bright.isChecked())
        self.status.setText(f'{self.path.name}    /    疑似气孔 {len(self.hits)} 处')
        self.table.setRowCount(len(self.hits))
        for i, row in enumerate(self.hits):
            for j, value in enumerate(row):
                self.table.setItem(i, j, QTableWidgetItem(str(value)))
        self.render_images()

    def render_images(self):
        for view, a in zip(self.views, (self.image, self.result)):
            h, w = a.shape[:2]
            img = QImage(a.data, w, h, a.strides[0], QImage.Format_BGR888)
            view.setPixmap(QPixmap.fromImage(img).scaled(view.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'result'):
            self.render_images()

    def export(self, folder):
        base = self.path.stem + '_marked'
        cv.imencode('.png', self.result)[1].tofile(folder / (base+'.png'))
        with (folder / (base+'.csv')).open('w', encoding='utf-8-sig', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(HEADERS)
            writer.writerows(self.hits)

    def save(self):
        folder = QFileDialog.getExistingDirectory(self, '选择输出目录')
        if folder:
            try:
                prefix = self.path.stem + '_marked'
                if any((Path(folder)/(prefix+s)).exists() for s in ['.csv', '.png']):
                    if QMessageBox.question(self, '文件已存在', '覆盖同名结果？') != QMessageBox.Yes:
                        return
                self.export(Path(folder))
                QMessageBox.information(self, '导出完成', folder)
            except (OSError, cv.error) as error:
                QMessageBox.warning(self, '导出失败', str(error))


if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = Window()
    window.show()
    sys.exit(app.exec())
