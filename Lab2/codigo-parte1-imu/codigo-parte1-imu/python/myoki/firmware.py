"""
firmware.py — Lee y escribe constantes de myoki_imu_kf.ino.

Así el firmware es la única fuente de los valores de diseño: el sintonizador y
el simulador los leen de ahí, y analizar_R.py / calibrar_mag.py pueden escribir
lo que calculan (después hay que volver a cargar el firmware en la ESP32).
"""
import re

from .datos import FIRMWARE

_NUM = r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?"


def leer(ruta=FIRMWARE):
    """{nombre: float} con todos los #define numéricos del firmware."""
    with open(ruta, encoding="utf-8") as f:
        texto = f.read()
    return {m.group(1): float(m.group(2))
            for m in re.finditer(rf"^#define\s+(\w+)\s+({_NUM})f?\b", texto, re.M)}


def _sin_comentarios(ruta):
    """Texto del firmware sin comentarios: así una versión vieja comentada
    (`//const float MAG_OFFSET[3] = ...`) no se toma por la vigente."""
    with open(ruta, encoding="utf-8") as f:
        texto = f.read()
    texto = re.sub(r"/\*.*?\*/", "", texto, flags=re.S)
    return re.sub(r"//[^\n]*", "", texto)


def leer_matriz(nombre, ruta=FIRMWARE):
    """`const float NOMBRE[3][3] = {...}` → lista de 9 números (por filas)."""
    texto = _sin_comentarios(ruta)
    m = re.search(rf"const float\s+{nombre}\s*\[3\]\s*\[3\]\s*=\s*\{{(.*?)\}};", texto, re.S)
    if not m:
        raise SystemExit(f"No encontré {nombre} en el firmware")
    return [float(x) for x in re.findall(_NUM, re.sub(r"//.*", "", m.group(1)))]


def leer_arreglo(nombre, ruta=FIRMWARE):
    """`const float NOMBRE[n] = {...}` → lista de números."""
    texto = _sin_comentarios(ruta)
    m = re.search(rf"const float\s+{nombre}\s*\[\d+\]\s*=\s*\{{(.*?)\}};", texto, re.S)
    if not m:
        raise SystemExit(f"No encontré {nombre} en el firmware")
    return [float(x) for x in re.findall(_NUM, m.group(1))]


def escribir(defines=None, arreglos=None, comentario="", ruta=FIRMWARE):
    """
    Reemplaza el valor de cada #define y de cada `const float NOMBRE[3] = {...};`.
    defines  = {"R_PHI": 4.06e-5, ...}       arreglos = {"MAG_OFFSET": [x, y, z], ...}
    El comentario (p. ej. la grabación de donde salió) se pone al final de la línea,
    después de las unidades que ya tenía.
    """
    with open(ruta, encoding="utf-8", newline="") as f:
        texto = f.read()
    nl = "\r\n" if "\r\n" in texto else "\n"        # respetar los fin de línea del archivo
    lineas = texto.split(nl)
    pendientes = set(defines or {}) | set(arreglos or {})

    def unidades(linea):
        m = re.search(r"//\s*(\[[^\]]*\])", linea)
        return m.group(1) if m else ""

    for i, l in enumerate(lineas):
        for nombre, v in (defines or {}).items():
            if re.match(rf"#define\s+{nombre}\s", l):
                lineas[i] = _alinear(f"#define {nombre:<16} {_num(v)}f", 36, _cola(unidades(l), comentario))
                pendientes.discard(nombre)
        for nombre, vs in (arreglos or {}).items():
            if re.match(rf"const float\s+{nombre}\s*\[", l):
                cuerpo = ", ".join(f"{x:.5g}f" for x in vs)
                lineas[i] = _alinear(f"const float {nombre}[{len(vs)}] = {{ {cuerpo} }};", 60,
                                     _cola(unidades(l), comentario))
                pendientes.discard(nombre)
    if pendientes:
        raise SystemExit(f"No encontré en el firmware: {', '.join(sorted(pendientes))}")
    with open(ruta, "w", encoding="utf-8", newline="") as f:
        f.write(nl.join(lineas))


def _num(v):
    return f"{v:.4g}" if 0.01 <= abs(v) < 1e4 or v == 0 else f"{v:.3e}"


def _alinear(codigo, columna, cola):
    return codigo + " " * max(2, columna - len(codigo)) + cola if cola else codigo


def _cola(unidades, comentario):
    texto = " ".join(t for t in (unidades, comentario) if t)
    return f"// {texto}" if texto else ""


def preguntar_y_escribir(defines=None, arreglos=None, comentario=""):
    """Pregunta antes de tocar el firmware. Devuelve True si escribió."""
    try:
        r = input("\n¿Escribir estos valores en myoki_imu_kf.ino? [s/N] ").strip().lower()
    except EOFError:
        r = ""
    if r not in ("s", "si", "sí", "y"):
        print("No se cambió el firmware.")
        return False
    escribir(defines, arreglos, comentario)
    print("Firmware actualizado. Vuelva a cargarlo en la ESP32 para que se apliquen.")
    return True
