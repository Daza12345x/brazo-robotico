"""Vista 3D del brazo: canvas matplotlib si esta disponible, si no un aviso.

La escena llega como dict de EstadoRobot.escena(): segmentos, puntos, ejes,
tcp y trail. dibujar_escena() no depende de Qt y se puede probar con
cualquier backend de matplotlib.
"""
try:
    from PySide6.QtWidgets import QWidget, QVBoxLayout, QLabel
    _QT = True
except ImportError:
    _QT = False

try:
    import matplotlib
    matplotlib.use('QtAgg')
    from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
    from matplotlib.figure import Figure
    _MPL = True
except ImportError:
    _MPL = False


def dibujar_escena(ax, escena, mostrar_trail=True, mostrar_ejes=False):
    """Dibuja la escena en un Axes3D. Devuelve el ax."""
    ax.clear()
    for p0, p1, nombre in escena['segmentos']:
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]],
                label=nombre, linewidth=3)
    pts = escena['puntos']
    for nombre, p in pts.items():
        ax.scatter([p[0]], [p[1]], [p[2]], s=40)
        ax.text(p[0], p[1], p[2], ' ' + nombre)
    if mostrar_ejes:
        for nombre, e in escena['ejes'].items():
            p, d = e['punto'], e['dir']
            q1 = (p[0] + 60 * d[0], p[1] + 60 * d[1], p[2] + 60 * d[2])
            ax.plot([p[0], q1[0]], [p[1], q1[1]], [p[2], q1[2]],
                    linestyle='--', linewidth=1)
    if mostrar_trail and len(escena.get('trail', [])) > 1:
        tr = escena['trail']
        ax.plot([p[0] for p in tr], [p[1] for p in tr], [p[2] for p in tr],
                linestyle=':', linewidth=1, label='trayectoria')
    ax.set_xlabel('X (mm)')
    ax.set_ylabel('Y (mm)')
    ax.set_zlabel('Z (mm)')
    ax.legend(loc='best')
    # Caja cubica centrada en el hombro para no deformar el brazo.
    c = pts['O1']
    r = 260.0
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(c[2] - r, c[2] + r)
    return ax


if _QT and _MPL:
    class Vista3D(QWidget):
        def __init__(self, parent=None):
            super().__init__(parent)
            self.fig = Figure()
            self.ax = self.fig.add_subplot(111, projection='3d')
            self.canvas = FigureCanvasQTAgg(self.fig)
            lay = QVBoxLayout(self)
            lay.addWidget(self.canvas)

        def actualizar(self, escena, **opciones):
            dibujar_escena(self.ax, escena, **opciones)
            self.canvas.draw_idle()
elif _QT:
    class Vista3D(QWidget):
        def __init__(self, parent=None):
            super().__init__(parent)
            lay = QVBoxLayout(self)
            lay.addWidget(QLabel('3D no disponible: pip install matplotlib'))

        def actualizar(self, escena, **opciones):
            pass
