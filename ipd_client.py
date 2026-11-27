#!/usr/bin/env python3
# PyQt5 утилита для настройки IPD с помощью ползунка
import sys
import json
import urllib.request
from PyQt5 import QtWidgets, QtCore

class IPDClient(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("IPD Setter")
        self.resize(300, 100)

        # Метка для отображения текущего значения в мм
        self.label = QtWidgets.QLabel("IPD: 64.0 мм", self)
        self.label.setAlignment(QtCore.Qt.AlignCenter)

        # Ползунок (работает с целыми числами, от 50.0 мм до 75.0 мм с шагом 0.5 мм)
        # 500 = 50.0 мм, 750 = 75.0 мм
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal, self)
        self.slider.setRange(-10000, 10000)
        self.slider.setValue(640)
        self.slider.valueChanged.connect(self.on_slider_change)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(self.label)
        layout.addWidget(self.slider)

        # Отправляем начальное значение при запуске
        self.send_ipd(0.064)

    def on_slider_change(self, value):
        # Преобразуем значение шкалы в миллиметры и метры
        ipd_mm = value / 10.0
        ipd_m = ipd_mm / 1000.0

        self.label.setText(f"IPD: {ipd_mm:.1f} мм")
        self.send_ipd(ipd_m)

    def send_ipd(self, ipd):
        url = 'http://127.0.0.1:5000/ipd'
        data = json.dumps({"ipd": ipd}).encode('utf-8')
        req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"})
        
        try:
            with urllib.request.urlopen(req, timeout=0.5) as resp:
                pass  # Запрос успешно отправлен
        except Exception as e:
            # Не выводим всплывающие окна при каждом сдвиге, чтобы не блочить UI
            print(f"Ошибка отправки IPD ({ipd}m): {e}")

if __name__ == '__main__':
    app = QtWidgets.QApplication(sys.argv)
    w = IPDClient()
    w.show()
    sys.exit(app.exec_())