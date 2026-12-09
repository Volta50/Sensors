"""
serie.py — Encuentra el puerto serie de la ESP32 sin tener que escribirlo.

Busca los conversores USB-serie que usan las placas ESP32 (por su VID USB).
Si hay varios, toma el primero y avisa.
"""
from serial.tools import list_ports

CHIPS_USB = {
    0x10C4: "CP210x (Silicon Labs)",   # ESP32 DevKit V1
    0x1A86: "CH340/CH9102",
    0x0403: "FTDI",
    0x303A: "Espressif (USB nativo)",
}


def candidatos():
    return [p for p in list_ports.comports() if p.vid in CHIPS_USB]


def detectar_puerto(obligatorio=True):
    """Devuelve el puerto de la ESP32 ('COM5', '/dev/ttyUSB0', ...) o None."""
    c = candidatos()
    if not c:
        if not obligatorio:
            return None
        otros = [f"  {p.device}: {p.description}" for p in list_ports.comports()]
        raise SystemExit("No encontré la ESP32 (¿está conectada por USB? ¿falta el driver "
                         "CP210x?).\nPuertos disponibles:\n" + ("\n".join(otros) or "  (ninguno)"))
    if len(c) > 1:
        print("[serie] hay varias placas: " + ", ".join(p.device for p in c)
              + f". Uso {c[0].device}; para otra: python puente.py <puerto>")
    return c[0].device
