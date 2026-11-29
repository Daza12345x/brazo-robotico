"""Ventana principal: 5 pestanas (cartesiano, articular, 3D, PID, comunicacion).

Requiere PySide6. No se importa en las pruebas: solo gui.nucleo es testeado.
"""
from PySide6.QtWidgets import (QMainWindow, QWidget, QTabWidget,
                               QVBoxLayout, QHBoxLayout, QFormLayout, QLabel,
                               QLineEdit, QPushButton, QSlider, QDoubleSpinBox,
                               QTextEdit, QComboBox, QCheckBox, QMessageBox)
from PySide6.QtCore import Qt, QTimer

from gui.nucleo import EstadoRobot, ValidadorTrayectoria, Protocolo
from gui.vista3d import Vista3D
from robot.comunicacion import ClienteBrazo, TransporteSerie, crear_loopback

NOMBRES = ('J1 Base', 'J2 Hombro', 'J3 Codo', 'J4 Muneca')


class VentanaBrazo(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Brazo robotico 5 ejes - control')
        self.estado = EstadoRobot()
        self.validador = ValidadorTrayectoria(self.estado.modelo)
        self.limites = {j: None for j in ('J1', 'J2', 'J3', 'J4')}
        self.brazo = None  # ClienteBrazo (serie o simulador)
        self.sim = None
        tabs = QTabWidget()
        tabs.addTab(self._tab_cartesiano(), 'Cartesiano')
        tabs.addTab(self._tab_articular(), 'Articular')
        tabs.addTab(self._tab_3d(), '3D')
        tabs.addTab(self._tab_pid(), 'PID')
        tabs.addTab(self._tab_comunicacion(), 'Comunicacion')
        self.setCentralWidget(tabs)
        self.refrescar_3d()

    # ---------- cartesiano ----------
    def _tab_cartesiano(self):
        w = QWidget()
        f = QFormLayout(w)
        self.in_x = QLineEdit('-341.7')
        self.in_y = QLineEdit('-69.0')
        self.in_z = QLineEdit('2.6')
        self.in_g = QLineEdit('-90')
        f.addRow('X (mm)', self.in_x)
        f.addRow('Y (mm)', self.in_y)
        f.addRow('Z (mm)', self.in_z)
        f.addRow('gamma muñeca (°)', self.in_g)
        fila = QHBoxLayout()
        b_mover = QPushButton('MOVER AL PUNTO')
        b_home = QPushButton('HOME')
        b_mover.clicked.connect(self.mover_al_punto)
        b_home.clicked.connect(self.ir_home)
        fila.addWidget(b_mover)
        fila.addWidget(b_home)
        f.addRow(fila)
        self.lbl_cart = QLabel('listo')
        self.lbl_cart.setWordWrap(True)
        f.addRow('Estado', self.lbl_cart)
        return w

    def mover_al_punto(self):
        try:
            x, y, z = float(self.in_x.text()), float(self.in_y.text()), \
                float(self.in_z.text())
            g = float(self.in_g.text())
        except ValueError:
            return self._aviso('Coordenadas invalidas')
        r = self.validador.validar(x, y, z, gamma=g,
                                   q_actual=self.estado.q_actual,
                                   limites=self.limites)
        if not r['ok']:
            return self._aviso('No se mueve: ' + r['motivo'])
        self.estado.actualizar(r['q'])
        self._sincronizar_articular()
        self.refrescar_3d()
        fw = ''
        if self.brazo is not None:
            try:
                resp = self.brazo.mover(r['q'])
                fw = ' | FW:%s' % (resp['tipo'] if resp else 'sin-respuesta')
            except Exception as e:  # noqa - no tumbar la GUI por el cable
                fw = ' | FW:error %s' % e
        q = ['%.2f' % v for v in r['q']]
        self.lbl_cart.setText('OK q=%s rama=%s%s' % (q, r['rama'], fw))

    def ir_home(self):
        self.estado.actualizar((0.0, 0.0, 0.0, 0.0))
        self._sincronizar_articular()
        self.refrescar_3d()
        self.lbl_cart.setText('HOME (pose CAD)')

    def _aviso(self, texto):
        self.lbl_cart.setText(texto)
        QMessageBox.warning(self, 'Brazo', texto)

    # ---------- articular ----------
    def _tab_articular(self):
        w = QWidget()
        f = QFormLayout(w)
        self.sliders = []
        self.spins = []
        self.lbls_real = []
        for i, nombre in enumerate(NOMBRES):
            fila = QHBoxLayout()
            sl = QSlider(Qt.Horizontal)
            sl.setRange(-1800, 1800)
            sl.valueChanged.connect(self._desde_slider)
            sp = QDoubleSpinBox()
            sp.setRange(-180, 180)
            sp.setDecimals(2)
            sp.valueChanged.connect(self._desde_spin)
            real = QLabel('0.00')
            fila.addWidget(sl)
            fila.addWidget(sp)
            fila.addWidget(QLabel('real:'))
            fila.addWidget(real)
            f.addRow(nombre, fila)
            self.sliders.append(sl)
            self.spins.append(sp)
            self.lbls_real.append(real)
        lj5 = QLabel('J5 gripper: sin geometria en el CAD (fase 8)')
        f.addRow('J5', lj5)
        return w

    def _desde_slider(self):
        q = tuple(sl.value() / 10.0 for sl in self.sliders)
        self._aplicar_q(q, origen='slider')

    def _desde_spin(self):
        q = tuple(sp.value() for sp in self.spins)
        self._aplicar_q(q, origen='spin')

    def _aplicar_q(self, q, origen):
        self.estado.actualizar(q)
        for i in range(4):
            self.sliders[i].blockSignals(True)
            self.spins[i].blockSignals(True)
            self.sliders[i].setValue(int(round(q[i] * 10)))
            self.spins[i].setValue(q[i])
            self.lbls_real[i].setText('%.2f' % q[i])
            self.sliders[i].blockSignals(False)
            self.spins[i].blockSignals(False)
        self.refrescar_3d()

    def _sincronizar_articular(self):
        self._aplicar_q(self.estado.q_actual, origen='sync')

    # ---------- 3D ----------
    def _tab_3d(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        self.vista = Vista3D()
        self.chk_trail = QCheckBox('mostrar trayectoria')
        self.chk_trail.setChecked(True)
        self.chk_ejes = QCheckBox('mostrar ejes J1-J4')
        self.chk_ejes.stateChanged.connect(lambda _s: self.refrescar_3d())
        self.chk_trail.stateChanged.connect(lambda _s: self.refrescar_3d())
        lay.addWidget(self.vista)
        lay.addWidget(self.chk_trail)
        lay.addWidget(self.chk_ejes)
        return w

    def refrescar_3d(self):
        if hasattr(self, 'vista'):
            self.vista.actualizar(
                self.estado.escena(),
                mostrar_trail=self.chk_trail.isChecked(),
                mostrar_ejes=self.chk_ejes.isChecked())

    # ---------- PID ----------
    def _tab_pid(self):
        w = QWidget()
        f = QFormLayout(w)
        self.pid_spins = {}
        for i, nombre in enumerate(NOMBRES):
            fila = QHBoxLayout()
            for k in ('Kp', 'Ki', 'Kd'):
                sp = QDoubleSpinBox()
                sp.setRange(0, 1000)
                sp.setDecimals(3)
                fila.addWidget(QLabel(k))
                fila.addWidget(sp)
                self.pid_spins[(i, k)] = sp
            f.addRow(nombre, fila)
        nota = QLabel('Fase 5: los PID viven en el ESP32; aqui solo se '
                      'configuran y grafican.')
        nota.setWordWrap(True)
        f.addRow(nota)
        return w

    # ---------- comunicacion ----------
    def _tab_comunicacion(self):
        w = QWidget()
        f = QFormLayout(w)
        fila = QHBoxLayout()
        self.cb_puerto = QComboBox()
        self.cb_puerto.setEditable(True)
        self.cb_puerto.addItems(['COM3', 'COM4', '/dev/ttyUSB0'])
        b_serie = QPushButton('Conectar serie')
        b_sim = QPushButton('Conectar simulador')
        b_off = QPushButton('Desconectar')
        b_serie.clicked.connect(self.conectar_serie)
        b_sim.clicked.connect(self.conectar_simulador)
        b_off.clicked.connect(self.desconectar)
        fila.addWidget(self.cb_puerto)
        fila.addWidget(b_serie)
        fila.addWidget(b_sim)
        fila.addWidget(b_off)
        f.addRow('Puerto', fila)
        self.chk_seguir = QCheckBox('seguir telemetria en 3D y panel')
        self.chk_seguir.setChecked(True)
        f.addRow(self.chk_seguir)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        demo = Protocolo.codificar('mover', {'q': [0, 0, 0, 0]})
        self.log.setText('Protocolo JSON listo. Ejemplo:\n' + demo)
        f.addRow('Registro', self.log)
        self.timer = QTimer(self)
        self.timer.setInterval(500)
        self.timer.timeout.connect(self.consultar_telemetria)
        self.timer.start()
        return w

    def conectar_serie(self):
        try:
            t = TransporteSerie(self.cb_puerto.currentText())
        except Exception as e:
            return self._aviso('Serie: %s' % e)
        self.desconectar(silencioso=True)
        self.brazo = ClienteBrazo(t)
        if self.brazo.ping():
            self._anexar_log('conectado al puerto')
        else:
            self._anexar_log('sin respuesta del firmware')
            self.desconectar(silencioso=True)

    def conectar_simulador(self):
        import sys
        import os
        sim_dir = os.path.join(os.path.dirname(
            os.path.dirname(os.path.abspath(__file__))), 'firmware', 'sim')
        if sim_dir not in sys.path:
            sys.path.insert(0, sim_dir)
        import firmware_sim
        self.desconectar(silencioso=True)
        pc, fw = crear_loopback()
        self.sim = firmware_sim.SimFirmware(fw)
        self.sim.start()
        self.brazo = ClienteBrazo(pc)
        for j, c in firmware_sim.MAPA_REAL.items():
            self.brazo.calibrar(j, c['adc_min'], c['adc_max'],
                                c['deg_min'], c['deg_max'])
        self._anexar_log('simulador conectado y calibrado')

    def desconectar(self, silencioso=False):
        try:
            if self.brazo is not None:
                self.brazo.cerrar()
        finally:
            self.brazo = None
        try:
            if self.sim is not None:
                self.sim.detener()
        finally:
            self.sim = None
        if not silencioso:
            self._anexar_log('desconectado')

    def _anexar_log(self, texto):
        lineas = (self.log.toPlainText() + '\n' + texto).split('\n')
        self.log.setText('\n'.join(lineas[-30:]))

    def consultar_telemetria(self):
        if self.brazo is None or not self.chk_seguir.isChecked():
            return
        try:
            self.brazo.descartar_entrada()  # la cola trae telemetria vieja
            t = self.brazo.telemetria(timeout=0.2)
        except Exception:
            return
        if t is None:
            return
        d = t['datos']
        self._anexar_log('q=%s est=%s' % (d.get('q_real'), d.get('estado')))
        try:
            from gui.nucleo import DatosEscena
            q = tuple(d['q_real'][:4])
            for i in range(4):
                self.lbls_real[i].setText('%.2f' % q[i])
            esc = DatosEscena.desde_fk(q, self.estado.modelo)
            self.vista.actualizar(
                {'segmentos': esc.segmentos, 'puntos': esc.puntos,
                 'ejes': esc.ejes, 'tcp': esc.tcp,
                 'trail': self.estado.trail},
                mostrar_trail=self.chk_trail.isChecked(),
                mostrar_ejes=self.chk_ejes.isChecked())
        except Exception:
            pass
