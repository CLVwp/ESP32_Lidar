import sys
import serial
import math
from PyQt5 import QtCore, QtWidgets
from PyQt5.QtCore import QThread, pyqtSignal

import matplotlib
matplotlib.use("Qt5Agg")

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from CalcLidarData import CalcLidarData


# ================================
#  THREAD LIDAR
# ================================
class LidarThread(QThread):
    dataReady = pyqtSignal(list, list)   # angles, distances

    def __init__(self, port="COM6"):
        super().__init__()
        self.port = port
        self.running = True

    def run(self):
        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=230400,
                timeout=5.0,
                bytesize=8,
                parity='N',
                stopbits=1
            )
        except Exception as e:
            print("Erreur ouverture COM :", e)
            return

        tmpString = ""
        i = 0
        angles = []
        distances = []
        flag2c = False

        while self.running:
            try:
                b = ser.read()
                tmpInt = int.from_bytes(b, 'big')

                if tmpInt == 0x54:
                    tmpString += b.hex() + " "
                    flag2c = True
                    continue

                elif tmpInt == 0x2C and flag2c:
                    tmpString += b.hex()

                    # Paquet valide ?
                    if not len(tmpString[0:-5].replace(" ", "")) == 90:
                        tmpString = ""
                        flag2c = False
                        continue

                    lidarData = CalcLidarData(tmpString[0:-5])

                    angles.extend(lidarData.Angle_i)
                    distances.extend(lidarData.Distance_i)

                    tmpString = ""
                    flag2c = False

                    i += 1

                    # 1 frame (=40 paquets environ)
                    if i % 40 == 0:
                        self.dataReady.emit(angles, distances)
                        angles = []
                        distances = []

                else:
                    tmpString += b.hex() + " "

                flag2c = False

            except Exception as e:
                print("Erreur lecture :", e)
                break

        ser.close()


# ================================
#  FENÊTRE PRINCIPALE
# ================================
class LidarWindow(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("LiDAR LD06 - Flux Temps Réel")
        self.resize(800, 800)

        # FIGURE POLAIRE
        self.figure = Figure(facecolor="black")
        self.canvas = FigureCanvas(self.figure)
        self.ax = self.figure.add_subplot(111, projection='polar')

        self.ax.set_facecolor("navy")
        self.ax.set_ylim([0, 20])
        self.ax.grid(True, color='blue', linestyle='dashed')

        layout = QtWidgets.QVBoxLayout()
        layout.addWidget(self.canvas)
        self.setLayout(layout)

        # Thread LIDAR
        self.thread = LidarThread(port="COM6")
        self.thread.dataReady.connect(self.update_plot)
        self.thread.start()

        self.scatter = None

    def update_plot(self, angles, distances):
        self.ax.clear()
        self.ax.set_facecolor("navy")
        self.ax.set_ylim([0, 20])
        self.ax.grid(True, color='blue', linestyle='dashed')
        self.ax.set_theta_offset(math.pi / 2)

        self.ax.scatter(angles, distances, c="cyan", s=5)
        self.canvas.draw()

    def closeEvent(self, event):
        self.thread.running = False
        self.thread.wait()
        event.accept()


# ================================
#  MAIN
# ================================
if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    window = LidarWindow()
    window.show()
    sys.exit(app.exec_())
