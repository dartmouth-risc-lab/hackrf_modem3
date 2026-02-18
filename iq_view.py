import socket, struct
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore

HOST = "0.0.0.0"
PORT = 7355

MAGIC = 0x31505149  # 'IQP1' little-endian

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((HOST, PORT))
sock.setblocking(False)

app = pg.mkQApp("Live IQ")
win = pg.GraphicsLayoutWidget(show=True, title="Live IQ Constellation")
plot = win.addPlot(title="I/Q")
plot.setLabel('bottom', 'I')
plot.setLabel('left', 'Q')
plot.setAspectLocked(True)
plot.showGrid(x=True, y=True, alpha=0.2)

scatter = pg.ScatterPlotItem(size=3, pxMode=True)
plot.addItem(scatter)


def tick():
    try:
        data, _ = sock.recvfrom(1 << 20)
    except BlockingIOError:
        return

    if len(data) < 16:
        return

    magic, seq, n, flags = struct.unpack_from("<IIII", data, 0)
    if magic != MAGIC:
        return

    need = 16 + 8 * n
    if len(data) < need:
        return

    iq = np.frombuffer(data, dtype=np.float32, offset=16, count=2 * n)
    iq = iq.reshape(-1, 2)
    I = iq[:, 0]
    Q = iq[:, 1]

    pts = np.column_stack([I, Q])
    scatter.setData(pos=pts)


timer = QtCore.QTimer()
timer.timeout.connect(tick)
timer.start(15)

pg.exec()
