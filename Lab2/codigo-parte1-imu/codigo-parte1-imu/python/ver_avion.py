#!/usr/bin/env python3
"""
ver_avion.py — Un avión de papel 3D por cada estimación de la orientación:

    Sólo acelerómetro     φ_acc, θ_acc   (no mide ψ: se dibuja con ψ = 0)
    Sólo giróscopo        integración de ω_b (deriva)
    Sólo magnetómetro     ψ_mag          (no mide φ ni θ: se dibuja nivelado)
    Kalman acc + gyro     el filtro sin magnetómetro (ψ deriva)
    Kalman completo       acc + gyro + mag

La orientación se arma como en la ecuación (6): R = R_z(ψ) R_y(θ) R_x(φ)
(ver myoki/avion.py). Cara de arriba blanca, de abajo azul;
punta del ala izquierda roja, derecha verde. Del avión
salen sus ejes x_b (nariz), y_b (ala derecha) y z_b (abajo), en flechas
gruesas; abajo, en flechas finas, los ejes fijos N, E, D.

Vectores medidos (salen del centro del avión, normalizados), cada uno sólo en
el panel del sensor que lo mide:
    g  (morado)   gravedad medida por el acelerómetro, g_b = −f_b   → «Sólo acelerómetro»
    B  (naranja)  campo magnético calibrado, (m_b − MAG_OFFSET)·MAG_ESCALA → «Sólo magnetómetro»
Están medidos en {b} y se dibujan rotados con la orientación ESTIMADA del
panel. Si la estimación es buena, g apunta recto hacia abajo y B queda fijo,
apuntando al norte magnético e inclinado hacia abajo, aunque el avión gire.
En flechas tenues, las direcciones esperadas (abajo, y el norte magnético con
la declinación del firmware y la inclinación medida). Abajo de cada panel, el
ángulo entre cada vector medido y el esperado.

    python ver_avion.py             los cinco
    python ver_avion.py kalman      sólo el Kalman completo, grande
    python ver_avion.py --sin-vectores   sin g ni B

Requiere pyqtgraph, PyQt6 y PyOpenGL (están en requirements.txt).
"""
import argparse
import sys
import threading

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from myoki import firmware, red
from myoki.avion import (NED_A_PANTALLA, R_rpy, bordes_avion, colores_iluminados,
                         triangulos_avion)

R2D = 180.0 / np.pi
# tópico: (título, ángulos que mide, m → (φ, θ, ψ))
FUENTES = {
    "est/acc":  ("Sólo acelerómetro", "φθ",  lambda m: (m["phi"], m["theta"], 0.0)),
    "est/gyro": ("Sólo giróscopo",    "φθψ", lambda m: (m["phi"], m["theta"], m["psi"])),
    "est/mag":  ("Sólo magnetómetro", "ψ",   lambda m: (0.0, 0.0, m["psi"])),
    "est/imu":  ("Kalman acc + gyro", "φθψ", lambda m: (m["phi"], m["theta"], m["psi"])),
    "est/kf":   ("Kalman completo",   "φθψ", lambda m: (m["phi"], m["theta"], m["psi"])),
}
L = 1.8          # medio lado de la escena
Z_SUELO = -L
L_NED, L_CUERPO = 1.0, 1.5      # largo de las flechas de los ejes
EJES = [("x", (0.85, 0.15, 0.15, 1)), ("y", (0.15, 0.6, 0.15, 1)), ("z", (0.15, 0.35, 0.9, 1))]
L_VEC = 1.3                     # largo de las flechas g y B
# nombre, color de la flecha medida (la esperada usa el mismo, más tenue)
VECTORES = [("g", (0.50, 0.15, 0.65)), ("B", (0.95, 0.55, 0.05))]
# índices en VECTORES que dibuja cada panel: sólo el del sensor que lo mide
VECTORES_PANEL = {"est/acc": (0,), "est/mag": (1,)}


def calibracion_mag():
    """MAG_OFFSET, MAG_ESCALA y declinación [rad] del firmware (o neutros)."""
    try:
        off = np.array(firmware.leer_arreglo("MAG_OFFSET"))
        esc = np.array(firmware.leer_arreglo("MAG_ESCALA"))
        dec = np.radians(firmware.leer().get("DECLINACION_DEG", 0.0))
    except SystemExit:
        print("[ver_avion] no encontré la calibración del magnetómetro en el firmware")
        off, esc, dec = np.zeros(3), np.ones(3), 0.0
    return off, esc, dec


def vectores_medidos(raw, off, esc):
    """(g_b, B_b) unitarios en {b} a partir de un mensaje imu/raw, o None."""
    f = np.array([raw["ax"], raw["ay"], raw["az"]])
    m = (np.array([raw["mx"], raw["my"], raw["mz"]]) - off) * esc
    nf, nm = np.linalg.norm(f), np.linalg.norm(m)
    if nf < 1e-6 or nm < 1e-6:
        return None
    return -f / nf, m / nm


def angulo(u, v):
    return np.degrees(np.arccos(np.clip(np.dot(u, v), -1.0, 1.0)))


def flecha(o, d):
    """Segmentos (para mode="lines") de una flecha de o a o + d con punta."""
    o, d = np.asarray(o, float), np.asarray(d, float)
    p = o + d
    largo = np.linalg.norm(d)
    u = d / largo
    a = np.cross(u, [0, 0, 1.0])                  # dos direcciones perpendiculares
    if np.linalg.norm(a) < 1e-6:
        a = np.cross(u, [1.0, 0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(u, a)
    h, r = 0.15 * largo, 0.05 * largo             # largo y radio de la punta
    seg = [o, p]
    for e in (a, -a, b, -b):
        seg += [p, p - h * u + r * e]
    return np.array(seg)


class Panel(QtWidgets.QWidget):
    """Una vista 3D con un avión, sus ejes, su sombra, el suelo y los ejes NED."""

    def __init__(self, titulo, mide, tri_b, rgb, sombra, seg_b, muestra=()):
        super().__init__()
        self.tri_b, self.rgb, self.seg_b, self.mide = tri_b, rgb, seg_b, mide
        self.muestra = tuple(muestra)            # índices de VECTORES a dibujar
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(2, 2, 2, 2)
        t = QtWidgets.QLabel(titulo)
        t.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        t.setStyleSheet("font-size: 15px; font-weight: bold;")
        lay.addWidget(t)

        self.vista = gl.GLViewWidget()
        self.vista.setBackgroundColor((235, 240, 246))
        # centro de la cámara entre el avión y el suelo, para que se vean el
        # avión con sus ejes y los ejes NED de abajo
        self.vista.setCameraPosition(pos=QtGui.QVector3D(0, 0, -0.9), distance=5.6,
                                     elevation=18, azimuth=-140)
        lay.addWidget(self.vista, stretch=1)

        suelo = gl.GLGridItem(color=(0, 0, 0, 40))
        suelo.setSize(2 * L, 2 * L)
        suelo.setSpacing(L / 2, L / 2)
        suelo.translate(0, 0, Z_SUELO)
        self.vista.addItem(suelo)
        # ejes NED fijos, en una esquina del suelo para no taparse con el avión
        o = np.array([-1.2, 1.2, Z_SUELO])
        for i, ((_, col), nombre) in enumerate(zip(EJES, "NED")):
            d = NED_A_PANTALLA[:, i] * L_NED
            self.vista.addItem(gl.GLLinePlotItem(pos=flecha(o, d), mode="lines", color=col,
                                                 width=1.5, antialias=True))
            self.vista.addItem(gl.GLTextItem(pos=o + 1.15 * d, text=nombre,
                                             color=tuple(int(255 * c) for c in col)))

        n = len(tri_b)
        self.caras = np.arange(3 * n).reshape(n, 3)
        self.caras_sombra = self.caras[sombra]
        vacio = gl.MeshData(vertexes=np.zeros((3 * n, 3)), faces=self.caras_sombra)
        self.sombra = gl.GLMeshItem(meshdata=vacio, smooth=False, drawEdges=False, shader=None,
                                    color=(0, 0, 0, 0.15), glOptions="translucent")
        self.malla = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=np.zeros((3 * n, 3)),
                                                        faces=self.caras),
                                   smooth=False, drawEdges=False, shader=None, glOptions="opaque")
        self.bordes = gl.GLLinePlotItem(pos=np.zeros((2 * len(seg_b), 3)), mode="lines",
                                        color=(0.35, 0.33, 0.3, 1), width=1.2, antialias=True)
        for item in (self.sombra, self.malla, self.bordes):
            self.vista.addItem(item)

        # ejes del cuerpo x_b, y_b, z_b: salen del avión y giran con él (gruesos)
        self.ejes_b, self.textos_b = [], []
        for e, col in EJES:
            linea = gl.GLLinePlotItem(pos=np.zeros((10, 3)), mode="lines", color=col,
                                      width=3, antialias=True)
            txt = gl.GLTextItem(pos=np.zeros(3), text=f"{e}_b",
                                color=tuple(int(255 * c) for c in col))
            self.vista.addItem(linea)
            self.vista.addItem(txt)
            self.ejes_b.append(linea)
            self.textos_b.append(txt)

        # vectores medidos (gruesos) y sus direcciones esperadas (tenues)
        self.vec, self.vec_txt, self.vec_ref = {}, {}, {}
        for i in self.muestra:
            nombre, col = VECTORES[i]
            ref = gl.GLLinePlotItem(pos=np.zeros((10, 3)), mode="lines", color=(*col, 0.35),
                                    width=1.5, antialias=True, glOptions="translucent")
            linea = gl.GLLinePlotItem(pos=np.zeros((10, 3)), mode="lines", color=(*col, 1),
                                      width=3.5, antialias=True)
            txt = gl.GLTextItem(pos=np.zeros(3), text=nombre,
                                color=tuple(int(255 * c) for c in col))
            for item in (ref, linea, txt):
                item.setVisible(False)           # hasta que llegue imu/raw
                self.vista.addItem(item)
            self.vec_ref[i] = ref
            self.vec[i] = linea
            self.vec_txt[i] = txt

        self.texto = QtWidgets.QLabel("esperando datos…")
        self.texto.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.texto.setStyleSheet("font-family: monospace; font-size: 14px;")
        lay.addWidget(self.texto)

    def actualizar(self, phi, theta, psi, nota="", vectores=None, referencias=None):
        """vectores = (g_b, B_b) unitarios en {b}; referencias = (g_n, B_n)
        esperados en NED. Sólo se dibujan los de self.muestra; si faltan, ninguno."""
        M = NED_A_PANTALLA @ R_rpy(phi, theta, psi)       # {b} → NED → pantalla
        tri = self.tri_b @ M.T                            # (T, 3, 3)
        v = tri.reshape(-1, 3)
        self.malla.setMeshData(vertexes=v, faces=self.caras,
                               faceColors=colores_iluminados(tri, self.rgb))
        vs = v.copy()
        vs[:, 2] = Z_SUELO + 0.005                        # proyección sobre el suelo
        self.sombra.setMeshData(vertexes=vs, faces=self.caras_sombra)
        self.bordes.setData(pos=(self.seg_b @ M.T).reshape(-1, 3))
        for i in range(3):
            d = M[:, i] * L_CUERPO                        # eje i del cuerpo en pantalla
            self.ejes_b[i].setData(pos=flecha(np.zeros(3), d))
            self.textos_b[i].setData(pos=1.12 * d)
        partes = [f"{s} = {a * R2D:6.1f}°" if s in self.mide else f"{s} =    —  "
                  for s, a in (("φ", phi), ("θ", theta), ("ψ", psi))]
        lineas = ["   ".join(partes)]
        if self.muestra and vectores is not None and referencias is not None:
            R = R_rpy(phi, theta, psi)                    # {b} → NED
            errores = []
            for i in self.muestra:
                nombre = VECTORES[i][0]
                v_n = R @ vectores[i]                     # medido, llevado a NED
                d = NED_A_PANTALLA @ v_n * L_VEC
                self.vec[i].setData(pos=flecha(np.zeros(3), d))
                self.vec_txt[i].setData(pos=1.1 * d)
                self.vec_ref[i].setData(pos=flecha(np.zeros(3), NED_A_PANTALLA @ referencias[i] * L_VEC))
                for item in (self.vec[i], self.vec_txt[i], self.vec_ref[i]):
                    item.setVisible(True)
                errores.append(f"∠{nombre} = {angulo(v_n, referencias[i]):5.1f}°")
            lineas.append("   ".join(errores))
        if nota:
            lineas.append(nota)
        self.texto.setText("\n".join(lineas))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("modo", nargs="?", choices=["todos", "kalman"], default="todos")
    ap.add_argument("--host", default="localhost", help="IP del PC donde corre el puente")
    ap.add_argument("--sin-vectores", action="store_true", help="no dibujar g ni B")
    args = ap.parse_args()
    con_vectores = not args.sin_vectores
    off, esc, dec = calibracion_mag()

    topicos = ["est/kf"] if args.modo == "kalman" else list(FUENTES)
    ultimo = {top: None for top in topicos}        # sólo interesa el ÚLTIMO mensaje
    if con_vectores and any(top in VECTORES_PANEL for top in topicos):
        ultimo["imu/raw"] = None
    candado = threading.Lock()

    def recibir():
        sub = red.suscriptor(args.host, list(ultimo), hwm=50)   # no acumular mensajes viejos
        while True:
            top, m = red.recibir(sub)
            if top in ultimo:
                with candado:
                    ultimo[top] = m

    threading.Thread(target=recibir, daemon=True).start()
    print(f"[ver_avion] conectado a {args.host}")

    app = pg.mkQApp("Lab 2 MYOKI — avión de papel")
    tri_b, rgb, sombra = triangulos_avion()
    seg_b = bordes_avion()
    ventana = QtWidgets.QWidget()
    ventana.setWindowTitle("Lab 2 MYOKI — orientación estimada · R = R_z(ψ) R_y(θ) R_x(φ)")
    paneles = {top: Panel(FUENTES[top][0], FUENTES[top][1], tri_b, rgb, sombra, seg_b,
                          VECTORES_PANEL.get(top, ()) if con_vectores else ())
               for top in topicos}

    if len(topicos) == 1:
        QtWidgets.QHBoxLayout(ventana).addWidget(paneles[topicos[0]])
        ventana.resize(800, 720)
    else:
        # arriba los tres sensores solos; abajo, más grandes, los dos Kalman
        grilla = QtWidgets.QGridLayout(ventana)
        for i, top in enumerate(["est/acc", "est/gyro", "est/mag"]):
            grilla.addWidget(paneles[top], 0, 2 * i, 1, 2)
        for i, top in enumerate(["est/imu", "est/kf"]):
            grilla.addWidget(paneles[top], 1, 3 * i, 1, 3)
        grilla.setRowStretch(0, 2)
        grilla.setRowStretch(1, 3)
        ventana.resize(1500, 950)
    ventana.show()
    for p in paneles.values():
        p.actualizar(0.0, 0.0, 0.0, "esperando datos…")

    vistos = {top: None for top in ultimo}
    angulos = {top: None for top in topicos}         # última orientación de cada panel
    estado = {"vec": None, "ref": None}
    g_n = np.array([0.0, 0.0, 1.0])                  # la gravedad apunta hacia abajo (+D)

    def refrescar():
        with candado:
            copia = dict(ultimo)
        raw = copia.pop("imu/raw", None)
        hay_vec_nuevo = raw is not None and raw is not vistos["imu/raw"]
        if hay_vec_nuevo:
            vistos["imu/raw"] = raw
            v = vectores_medidos(raw, off, esc)
            if v is not None:
                estado["vec"] = v
                # B esperado: norte magnético (azimut = declinación, porque ψ
                # incluye δ) con la inclinación medida ahora; el ángulo entre g
                # y B no depende de la orientación, así que no es circular.
                incl = np.arcsin(np.clip(np.dot(v[0], v[1]), -1.0, 1.0))
                estado["ref"] = (g_n, np.array([np.cos(incl) * np.cos(dec),
                                                np.cos(incl) * np.sin(dec), np.sin(incl)]))
        for top, m in copia.items():
            nuevo = m is not None and m is not vistos[top]
            if nuevo:
                vistos[top] = m
                angulos[top] = FUENTES[top][2](m)
            if angulos[top] is not None and (nuevo or hay_vec_nuevo):
                paneles[top].actualizar(*angulos[top], vectores=estado["vec"],
                                        referencias=estado["ref"])

    timer = QtCore.QTimer()
    timer.timeout.connect(refrescar)
    timer.start(16)                                  # ≈ 60 fps
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
