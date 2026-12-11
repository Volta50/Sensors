"""
avion.py — Avión de papel 3D y rotaciones del enunciado.

El avión se define en el marco del cuerpo {b} (NED): x_b = nariz, y_b = ala
derecha, z_b = abajo. La orientación se arma como en la ecuación (6):
        R = R_z(ψ) R_y(θ) R_x(φ),     p_n = R p_b
y para dibujar con "z hacia arriba" se pasa de NED a pantalla con (N, −E, −D).

Forma de "dardo" plano: un triángulo sin pliegues y una quilla (el doblez
central que se agarra con los dedos) hacia abajo. La cara de arriba es
blanca y la de abajo azul, para distinguir si el avión está invertido. La
punta del ala izquierda es roja y la de la derecha verde (en las dos caras),
como las luces de navegación de un avión, para distinguir el lado.
"""
import numpy as np

PAPEL, ABAJO = "#f7f5ef", "#3f6fb0"
ROJO, VERDE = "#d62828", "#2a9d3c"
# La cara de abajo es una copia del ala desplazada este tanto hacia +z_b: el
# test de profundidad muestra la de arriba vista desde arriba y la de abajo
# vista desde abajo, sin depender del sentido de los triángulos.
SEPARACION = 0.01


def caras_avion():
    """Lista de (vértices Nx3 en {b}, color, tipo), tipo ∈ {"arriba", "abajo",
    "quilla"}. Largo ≈ 2, envergadura ≈ 1,6."""
    nariz = np.array([1.0, 0.0, 0.0])
    cola = np.array([-1.0, 0.0, 0.0])
    c = []
    for s in (+1, -1):                       # +1 ala derecha (+y), −1 izquierda
        punta = np.array([-1.0, 0.80 * s, 0.0])
        borde = np.array([-0.7, 0.68 * s, 0.0])           # sobre el borde de ataque
        fuga = np.array([-1.0, 0.55 * s, 0.0])            # sobre el borde de fuga
        luz = VERDE if s > 0 else ROJO
        for tipo, dz, col in (("arriba", 0.0, PAPEL), ("abajo", SEPARACION, ABAJO)):
            d = np.array([0.0, 0.0, dz])
            c.append(([nariz + d, cola + d, fuga + d, borde + d], col, tipo))
            c.append(([borde + d, fuga + d, punta + d], luz, tipo))
        # quilla: dos caras casi juntas que bajan desde el eje
        c.append(([np.array([0.85, 0.0, SEPARACION]), cola + [0, 0, SEPARACION],
                   np.array([-1.0, 0.012 * s, 0.24]), np.array([0.35, 0.012 * s, 0.10])],
                  ABAJO, "quilla"))
    return [(np.array(v, float), col, tipo) for v, col, tipo in c]


# ----------------------------------------------------------------------------
#  Rotaciones del enunciado y paso NED → pantalla
# ----------------------------------------------------------------------------
def Rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def R_rpy(phi, theta, psi):
    return Rz(psi) @ Ry(theta) @ Rx(phi)          # ecuación (6)


NED_A_PANTALLA = np.diag([1.0, -1.0, -1.0])      # (N, E, D) → (N, −E, −D)
LUZ = np.array([0.3, -0.4, 0.85]) / np.linalg.norm([0.3, -0.4, 0.85])


def _rgb(color_hex):
    return np.array([int(color_hex[i:i + 2], 16) / 255 for i in (1, 3, 5)])


def triangulos_avion():
    """(tri, rgb, sombra): tri (T, 3, 3) con los vértices de cada triángulo en
    {b}, rgb (T, 3) con su color base y sombra (T,) bool con los triángulos
    que proyectan sombra (sin la copia de abajo, que la oscurecería al doble)."""
    tri, rgb, sombra = [], [], []
    for v, col, tipo in caras_avion():
        for i in range(1, len(v) - 1):          # abanico: polígono → triángulos
            tri.append([v[0], v[i], v[i + 1]])
            rgb.append(_rgb(col))
            sombra.append(tipo != "abajo")
    return np.array(tri, float), np.array(rgb, float), np.array(sombra)


def bordes_avion():
    """Segmentos (S, 2, 3) del contorno en {b}: el papel blanco sobre fondo
    blanco se lee mejor con las aristas marcadas."""
    seg = []
    for v, _, tipo in caras_avion():
        if tipo == "abajo":
            continue
        for i in range(len(v)):
            seg.append([v[i], v[(i + 1) % len(v)]])
    return np.array(seg, float)


def colores_iluminados(tri_pantalla, rgb):
    """Sombreado plano con luz fija en el mundo. |n·L| ilumina igual las dos
    caras del papel."""
    n = np.cross(tri_pantalla[:, 1] - tri_pantalla[:, 0], tri_pantalla[:, 2] - tri_pantalla[:, 0])
    nn = np.linalg.norm(n, axis=1)
    nn[nn < 1e-12] = 1.0
    k = 0.6 + 0.4 * np.abs(n @ LUZ) / nn
    return np.c_[np.clip(rgb * k[:, None], 0, 1), np.ones(len(rgb))]
