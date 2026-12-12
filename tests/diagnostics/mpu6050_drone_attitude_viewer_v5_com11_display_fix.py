"""
Gesture Music Controller — Drone-style MPU6050 attitude viewer
Reads the ESP32's existing CSV stream:
t_ms,ax,ay,az,gx,gy,gz,pad_mask,button

No axis remapping is applied. The displayed X/Y/Z are the ESP32 stream's
raw sensor axes. Accelerometer is expected in m/s^2; gyro in rad/s.
Yaw will drift over time because the MPU6050 has no magnetometer.
"""

import sys
import time
import math
import threading
from collections import deque

import numpy as np
import serial
from ahrs.filters import Madgwick
from PySide6 import QtCore, QtWidgets
import pyqtgraph as pg
import pyqtgraph.opengl as gl


BAUD = 115200
PORT_DEFAULT = "COM9"
HISTORY = 300
GRAVITY = 9.80665
CALIBRATION_SECONDS = 25.0
CALIBRATION_MIN_SAMPLES = 1000  # safety floor; actual duration is time-based

# Right-handed coordinate remap inferred from the neutral-pose tests:
# sensor +X -> model +Z, sensor +Y -> model -Y, sensor +Z -> model +X.
SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
])

# Display-only correction: reverse model X/Y tilt while preserving Z yaw.
# A 180-degree basis rotation about Z keeps this a proper rotation transform.
# Raw sensor values and numerical ROLL/PITCH/YAW readouts remain unchanged.
MODEL_DISPLAY_CORRECTION = np.diag([-1.0, -1.0, 1.0])


def q_normalize(q):
    n = np.linalg.norm(q)
    return q / n if n > 1e-12 else np.array([1., 0., 0., 0.])


def q_conjugate(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_multiply(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ])


def q_to_matrix(q):
    w, x, y, z = q_normalize(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
    ])


def q_to_euler(q):
    w, x, y, z = q_normalize(q)
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    sinp = 2*(w*y-z*x)
    pitch = math.copysign(math.pi/2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return np.degrees([roll, pitch, yaw])


def matrix_to_quaternion(m):
    """Convert a proper 3x3 rotation matrix to [w, x, y, z]."""
    m = np.asarray(m, dtype=float)
    tr = float(np.trace(m))
    if tr > 0.0:
        scale = math.sqrt(tr + 1.0) * 2.0
        q = np.array([0.25*scale, (m[2,1]-m[1,2])/scale,
                      (m[0,2]-m[2,0])/scale, (m[1,0]-m[0,1])/scale])
    elif m[0,0] > m[1,1] and m[0,0] > m[2,2]:
        scale = math.sqrt(1.0+m[0,0]-m[1,1]-m[2,2])*2.0
        q = np.array([(m[2,1]-m[1,2])/scale, 0.25*scale,
                      (m[0,1]+m[1,0])/scale, (m[0,2]+m[2,0])/scale])
    elif m[1,1] > m[2,2]:
        scale = math.sqrt(1.0+m[1,1]-m[0,0]-m[2,2])*2.0
        q = np.array([(m[0,2]-m[2,0])/scale, (m[0,1]+m[1,0])/scale,
                      0.25*scale, (m[1,2]+m[2,1])/scale])
    else:
        scale = math.sqrt(1.0+m[2,2]-m[0,0]-m[1,1])*2.0
        q = np.array([(m[1,0]-m[0,1])/scale, (m[0,2]+m[2,0])/scale,
                      (m[1,2]+m[2,1])/scale, 0.25*scale])
    return q_normalize(q)


class SensorReader(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.port = port
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self.status = "Opening serial port..."
        self.samples = 0
        self.gyro_bias = np.zeros(3)
        self.calibrated = False

    def run(self):
        try:
            with serial.Serial(self.port, BAUD, timeout=0.15) as ser:
                time.sleep(1.5)
                ser.reset_input_buffer()
                with self.lock:
                    self.status = f"Connected on {self.port} at {BAUD} baud"
                calibration_gyro = []
                calibration_acc = []
                calibration_started = time.monotonic()
                while not self.stop_event.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    try:
                        parts = raw.decode("ascii", "ignore").strip().split(",")
                        if len(parts) != 9:
                            continue
                        v = [float(x) for x in parts]
                        acc_raw = np.array(v[1:4], dtype=float)
                        gyro_raw = np.array(v[4:7], dtype=float)

                        # Calibrate the gyro at startup while the sensor is still.
                        # If movement is detected, discard the batch and try again.
                        if not self.calibrated:
                            calibration_gyro.append(gyro_raw)
                            calibration_acc.append(acc_raw)
                            n = len(calibration_gyro)
                            elapsed = time.monotonic() - calibration_started
                            with self.lock:
                                self.status = (
                                    f"Keep sensor STILL: gyro calibration "
                                    f"{min(elapsed, CALIBRATION_SECONDS):.0f}/{CALIBRATION_SECONDS:.0f} s "
                                    f"({n} samples)"
                                )
                            if elapsed >= CALIBRATION_SECONDS and n >= CALIBRATION_MIN_SAMPLES:
                                g = np.asarray(calibration_gyro)
                                a = np.asarray(calibration_acc)
                                accel_norm = np.linalg.norm(a, axis=1)
                                gyro_spread = np.max(np.std(g, axis=0))
                                accel_spread = np.max(np.std(a, axis=0))
                                gravity_ok = 8.0 <= float(np.mean(accel_norm)) <= 11.5
                                still_ok = gyro_spread < 0.025 and accel_spread < 0.35 and gravity_ok
                                if still_ok:
                                    # Average the full stable stationary batch to estimate
                                    # the per-axis zero-rate offset as accurately as possible.
                                    self.gyro_bias = np.mean(g, axis=0)
                                    self.calibrated = True
                                    with self.lock:
                                        self.status = (f"Gyro calibrated on {self.port}; bias "
                                                       f"[{self.gyro_bias[0]:+.4f}, "
                                                       f"{self.gyro_bias[1]:+.4f}, "
                                                       f"{self.gyro_bias[2]:+.4f}] rad/s")
                                else:
                                    calibration_gyro.clear()
                                    calibration_acc.clear()
                                    calibration_started = time.monotonic()
                                    with self.lock:
                                        self.status = "Movement detected during calibration — hold STILL; retrying"
                            continue

                        sample = {
                            "t_ms": v[0],
                            "acc": acc_raw,
                            "gyro": gyro_raw - self.gyro_bias,
                            "gyro_raw": gyro_raw,
                            "pads": int(v[7]),
                            "button": int(v[8]),
                            "arrival": time.monotonic()
                        }
                        with self.lock:
                            self.latest = sample
                            self.samples += 1
                    except (ValueError, OverflowError):
                        continue
        except Exception as exc:
            with self.lock:
                self.status = f"SERIAL ERROR: {exc}"

    def snapshot(self):
        with self.lock:
            return self.latest, self.status, self.samples

    def stop(self):
        self.stop_event.set()


class AttitudeWindow(QtWidgets.QMainWindow):
    def __init__(self, port):
        super().__init__()
        self.setWindowTitle("Gesture Music Controller — Live 3D Attitude (Axis-Mapped)")
        self.resize(1250, 820)

        self.reader = SensorReader(port)
        self.reader.start()

        self.filter = Madgwick(frequency=100.0, beta=0.075)
        self.q = None
        self.q_zero = None
        self.last_sensor_ms = None
        self.last_sample_seen = None
        self.last_sample_count = -1
        self.acc = np.zeros(3)
        self.gyro = np.zeros(3)  # bias-corrected gyro used by the attitude filter
        self.gyro_raw = np.zeros(3)
        self.gyro_bias = np.zeros(3)
        self.pads = 0
        self.button = 0

        self.acc_hist = [deque(maxlen=HISTORY) for _ in range(3)]
        self.gyro_hist = [deque(maxlen=HISTORY) for _ in range(3)]
        self.sample_index = deque(maxlen=HISTORY)

        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        layout = QtWidgets.QVBoxLayout(root)

        top = QtWidgets.QHBoxLayout()
        self.connection = QtWidgets.QLabel("Waiting for ESP32...")
        self.connection.setStyleSheet("font-weight:600;")
        self.zero_btn = QtWidgets.QPushButton("Set current pose as ZERO")
        self.zero_btn.clicked.connect(self.set_zero)
        top.addWidget(self.connection, 1)
        top.addWidget(self.zero_btn)
        layout.addLayout(top)

        body = QtWidgets.QHBoxLayout()
        layout.addLayout(body, 3)

        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor((22, 27, 35))
        self.view.opts["distance"] = 8
        self.view.opts["elevation"] = 22
        self.view.opts["azimuth"] = 35
        body.addWidget(self.view, 3)

        grid = gl.GLGridItem()
        grid.setSize(6, 6)
        grid.setSpacing(1, 1)
        self.view.addItem(grid)
        self.view.addItem(gl.GLAxisItem())
        self.view.addItem(self.make_aircraft())

        self.model = self.view.items[-1]
        self.axis_items = []
        axis_specs = [
            ((2.2, 0, 0), (1, 0.25, 0.25, 1)),
            ((0, 2.2, 0), (0.25, 1, 0.25, 1)),
            ((0, 0, 2.2), (0.25, 0.6, 1, 1))
        ]
        for end, color in axis_specs:
            line = gl.GLLinePlotItem(pos=np.array([[0, 0, 0], end]),
                                     color=color, width=3, antialias=True)
            self.view.addItem(line)
            self.axis_items.append(line)

        side = QtWidgets.QVBoxLayout()
        body.addLayout(side, 2)
        self.attitude = QtWidgets.QLabel("ROLL   0.0°\nPITCH  0.0°\nYAW    0.0°")
        self.attitude.setStyleSheet(
            "font-size:20px;font-family:Consolas,monospace;"
            "background:#202833;color:#f1f5f9;padding:14px;"
        )
        side.addWidget(self.attitude)

        self.raw = QtWidgets.QLabel("ACCELERATION (m/s²)\nX 0.00   Y 0.00   Z 0.00\n\n"
                                    "GYROSCOPE (rad/s)\nRAW X 0.0000 Y 0.0000 Z 0.0000\nBIAS X 0.0000 Y 0.0000 Z 0.0000\nCORR X 0.0000 Y 0.0000 Z 0.0000\n\n"
                                    "Touch pads: 0000   Button: 0")
        self.raw.setStyleSheet(
            "font-size:14px;font-family:Consolas,monospace;"
            "background:#202833;color:#dbeafe;padding:14px;"
        )
        side.addWidget(self.raw)
        hint = QtWidgets.QLabel(
            "3D model axes: X = red, Y = green, Z = blue.\n"
            "The model is relative to the pose at startup (or the ZERO button).\n"
            "Startup: keep sensor STILL for 25-second gyro calibration. Raw gyro, measured bias, "
            "and corrected gyro are shown. Yaw can still drift because there is no magnetometer."
        )
        hint.setWordWrap(True)
        side.addWidget(hint)
        side.addStretch(1)

        self.acc_plot = pg.PlotWidget(title="Raw accelerometer")
        self.acc_plot.setLabel("left", "Acceleration", units="m/s²")
        self.acc_plot.addLegend()
        self.acc_plot.showGrid(x=True, y=True, alpha=0.25)
        self.acc_curves = [
            self.acc_plot.plot(pen=pg.mkPen(c, width=2), name=n)
            for c, n in [("#ef5350", "X"), ("#66bb6a", "Y"), ("#42a5f5", "Z")]
        ]
        layout.addWidget(self.acc_plot, 1)

        self.gyro_plot = pg.PlotWidget(title="Raw gyroscope")
        self.gyro_plot.setLabel("left", "Angular velocity", units="rad/s")
        self.gyro_plot.addLegend()
        self.gyro_plot.showGrid(x=True, y=True, alpha=0.25)
        self.gyro_curves = [
            self.gyro_plot.plot(pen=pg.mkPen(c, width=2), name=n)
            for c, n in [("#ef5350", "X"), ("#66bb6a", "Y"), ("#42a5f5", "Z")]
        ]
        layout.addWidget(self.gyro_plot, 1)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.refresh)
        self.timer.start(30)

    def make_aircraft(self):
        # A simple recognizable fixed-wing drone/aircraft silhouette.
        # Nose points along the model's +X axis; wings extend along Y.
        verts = np.array([
            [ 2.0,  0.00, 0.00],   # nose
            [-1.4, -0.18, 0.00],   # fuselage rear left
            [-1.4,  0.18, 0.00],   # fuselage rear right
            [-0.2, -2.3, 0.00],    # left wing tip
            [ 0.55,-0.18, 0.04],
            [-0.2,  2.3, 0.00],    # right wing tip
            [ 0.55, 0.18, 0.04],
            [-1.35,-0.85, 0.00],   # tailplane left
            [-1.35, 0.85, 0.00],
            [-1.75, 0.00, 0.00]
        ], dtype=float)
        faces = np.array([
            [0, 4, 3], [0, 5, 6], [3, 4, 1], [5, 2, 6],
            [1, 7, 9], [2, 9, 8], [1, 2, 9], [7, 8, 9]
        ], dtype=np.uint32)
        mesh = gl.GLMeshItem(vertexes=verts, faces=faces, smooth=False,
                             drawEdges=True, edgeColor=(0.9, 0.95, 1, 1),
                             shader="shaded", glOptions="opaque")
        mesh.setGLOptions("opaque")
        return mesh

    def set_zero(self):
        if self.q is not None:
            self.q_zero = self.q.copy()
            self.connection.setText("Zero pose updated. Keep moving to inspect axes.")

    def refresh(self):
        sample, status, count = self.reader.snapshot()
        self.connection.setText(f"{status}   |   samples received: {count}")
        if sample is not None and count != self.last_sample_count:
            self.last_sample_count = count
            self.acc = sample["acc"]
            self.gyro = sample["gyro"]
            self.gyro_raw = sample["gyro_raw"]
            self.gyro_bias = self.reader.gyro_bias.copy()
            self.pads = sample["pads"]
            self.button = sample["button"]

            t_ms = sample["t_ms"]
            if self.q is None:
                # Initialize roll/pitch from gravity so the filter starts
                # consistent with the sensor's actual resting orientation.
                ax, ay, az = self.acc
                roll0 = math.atan2(ay, az)
                pitch0 = math.atan2(-ax, math.sqrt(ay*ay + az*az))
                cr, sr = math.cos(roll0/2), math.sin(roll0/2)
                cp, sp = math.cos(pitch0/2), math.sin(pitch0/2)
                self.q = q_normalize(np.array([
                    cr*cp, sr*cp, cr*sp, -sr*sp
                ]))
                self.q_zero = self.q.copy()
                self.last_sensor_ms = t_ms
            else:
                dt = (t_ms - self.last_sensor_ms) / 1000.0
                if dt < 0:
                    dt += 4294967.296  # handle 32-bit millisecond rollover
                self.last_sensor_ms = t_ms
                if 0.001 <= dt <= 0.15:
                    try:
                        self.q = self.filter.updateIMU(
                            self.q, gyr=self.gyro, acc=self.acc, dt=dt
                        )
                        self.q = q_normalize(np.asarray(self.q, dtype=float))
                    except Exception:
                        pass

            self.acc_hist[0].append(self.acc[0])
            self.acc_hist[1].append(self.acc[1])
            self.acc_hist[2].append(self.acc[2])
            self.gyro_hist[0].append(self.gyro[0])
            self.gyro_hist[1].append(self.gyro[1])
            self.gyro_hist[2].append(self.gyro[2])
            self.sample_index.append(count)

        if self.q is not None and self.q_zero is not None:
            q_rel = q_multiply(q_conjugate(self.q_zero), self.q)
            # Remap the sensor-frame rotation into the physical/model frame.
            sensor_mat = q_to_matrix(q_rel)
            mat = SENSOR_TO_MODEL @ sensor_mat @ SENSOR_TO_MODEL.T
            e = q_to_euler(matrix_to_quaternion(mat))
            self.attitude.setText(
                f"ROLL   {e[0]:7.1f}°\\nPITCH  {e[1]:7.1f}°\\nYAW    {e[2]:7.1f}°"
            )

            # Correct only the 3D model: reverse both tilt directions while
            # retaining flat rotation/yaw. Keep readouts and sensor data intact.
            display_mat = (MODEL_DISPLAY_CORRECTION @ mat @
                           MODEL_DISPLAY_CORRECTION.T)

            # PyQtGraph's GL view uses column-vector positions.
            self.model.resetTransform()
            transform = QtGuiMatrix(display_mat)
            self.model.applyTransform(transform, local=False)
            for i, line in enumerate(self.axis_items):
                end = np.eye(3)[i] * 2.2
                rotated = display_mat @ end
                line.setData(pos=np.array([[0, 0, 0], rotated]))

        self.raw.setText(
            "ACCELERATION (m/s²)\n"
            f"X {self.acc[0]:7.2f}   Y {self.acc[1]:7.2f}   Z {self.acc[2]:7.2f}\n\n"
            "GYROSCOPE (rad/s)\n"
            f"RAW X {self.gyro_raw[0]:+.4f} Y {self.gyro_raw[1]:+.4f} Z {self.gyro_raw[2]:+.4f}\n"
            f"BIAS  X {self.gyro_bias[0]:+.4f} Y {self.gyro_bias[1]:+.4f} Z {self.gyro_bias[2]:+.4f}\n"
            f"CORR  X {self.gyro[0]:+.4f} Y {self.gyro[1]:+.4f} Z {self.gyro[2]:+.4f}\n\n"
            f"Touch pads: {self.pads:04b}   Button: {self.button}"
        )

        if self.sample_index:
            x = np.asarray(self.sample_index)
            for i in range(3):
                self.acc_curves[i].setData(x, np.asarray(self.acc_hist[i]))
                self.gyro_curves[i].setData(x, np.asarray(self.gyro_hist[i]))

    def closeEvent(self, event):
        self.timer.stop()
        self.reader.stop()
        self.reader.join(timeout=1.0)
        event.accept()


def QtGuiMatrix(m):
    # Convert a 3x3 rotation matrix to a 4x4 QMatrix4x4.
    from PySide6.QtGui import QMatrix4x4
    values = np.eye(4, dtype=np.float32)
    values[:3, :3] = m.astype(np.float32)
    return QMatrix4x4(values.flatten().tolist())


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default=PORT_DEFAULT,
                        help="ESP32 serial port, e.g. COM9 or COM11")
    args = parser.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    win = AttitudeWindow(args.port)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
