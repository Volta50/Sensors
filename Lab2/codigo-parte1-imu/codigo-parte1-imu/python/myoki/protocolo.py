"""
protocolo.py — Formato de la trama binaria que envía la ESP32 y de los
mensajes que se publican en ZeroMQ. Lo comparten el puente, el simulador y los
suscriptores.

Trama UART (little-endian, ver struct Payload en el firmware):
    0xAA 0x55 | len (1 B) | payload (len B) | Fletcher-16 (2 B)

Mensajes ZeroMQ: multipart [tópico, JSON]. Unidades SI (rad, rad/s, g).
    imu/raw   lecturas de los sensores en el marco del cuerpo {b}
              (acelerómetro [g], giróscopo [rad/s], magnetómetro sin calibrar [µT])
    est/kf    Kalman completo (acc + gyro + mag)  x̂ = [φ θ ψ b_φ b_θ b_ψ]
    est/imu   Kalman sin magnetómetro (sólo acc + gyro): φ, θ, ψ
    est/gyro  estimación sólo giróscopo (integración)
    est/acc   estimación sólo acelerómetro (φ_acc, θ_acc)  — ecs. (19)-(20)
    est/mag   estimación sólo magnetómetro (ψ_mag)          — ecs. (23)-(25)
              (sólo cuando hay un dato nuevo del magnetómetro)
    diag/kf   diagonal de P, ganancia K (6×3) y temporización del lazo
    cfg/kf    valores de Q y R que la ESP32 está usando (tras cada cambio)

Comandos hacia la ESP32 (sintonización en vivo): socket PUSH → PULL del puente
en el puerto PUERTO_CMD; texto "Q <q_eta> <q_b> [<q_psi>]", "R <r_phi> <r_theta> [<r_psi>]"
o "?".
(diag/kf no empieza por "est/kf" a propósito: en ZeroMQ el filtro por tópico es
por PREFIJO, y quien se suscriba a "est/kf" no debe recibir también P y K.)
"""
import struct

SYNC = b"\xAA\x55"
# k, t_us, loop_us, overruns, err_i2c, f_b[3], w_b[3], x[6], eta_gyro[3],
# z_acc[2], P_diag[6], K[18], m_b[3], psi_mag, mag_estado, x_imu[3]
FORMATO = "<IIHHH" + "3f" + "3f" + "6f" + "3f" + "2f" + "6f" + "18f" + "3f" + "f" + "B" + "3f"
LEN_PAYLOAD = struct.calcsize(FORMATO)  # 207 bytes

PUERTO_ZMQ = 5556
PUERTO_CMD = 5557
TOPICOS = ("imu/raw", "est/kf", "est/imu", "est/gyro", "est/acc", "est/mag", "diag/kf", "cfg/kf")


def leer_cfg(linea: str):
    """'# CFG q_eta=2e-08 q_b=...' -> dict con floats, o None si no es una línea CFG."""
    if not linea.startswith("# CFG "):
        return None
    out = {}
    for par in linea[6:].split():
        clave, _, valor = par.partition("=")
        try:
            out[clave] = float(valor)
        except ValueError:
            return None
    return out or None


def fletcher16(datos: bytes) -> int:
    s1 = s2 = 0
    for b in datos:
        s1 = (s1 + b) % 255
        s2 = (s2 + s1) % 255
    return (s2 << 8) | s1


def decodificar(payload: bytes) -> dict:
    """payload (bytes) -> diccionario con nombres en la notación del enunciado."""
    v = struct.unpack(FORMATO, payload)
    i = 0

    def tomar(n):
        nonlocal i
        out = list(v[i:i + n])
        i += n
        return out

    k, t_us, loop_us, overruns, err_i2c = tomar(5)
    f_b = tomar(3)
    w_b = tomar(3)
    x = tomar(6)
    eta_gyro = tomar(3)
    z_acc = tomar(2)
    P_diag = tomar(6)
    K = tomar(18)
    m_b = tomar(3)
    psi_mag, mag_estado = tomar(2)
    x_imu = tomar(3)
    return dict(x_imu=x_imu, k=k, t_us=t_us, loop_us=loop_us, overruns=overruns,
                err_i2c=err_i2c, f_b=f_b, w_b=w_b, x=x, eta_gyro=eta_gyro,
                z_acc=z_acc, P_diag=P_diag, K=K, m_b=m_b, psi_mag=psi_mag,
                mag_presente=bool(mag_estado & 1), mag_nuevo=bool(mag_estado & 2))


def a_mensajes(d: dict, t: float) -> dict:
    """Arma el contenido de cada tópico. t = tiempo [s] según el reloj de la ESP32."""
    x = d["x"]
    msgs = {
        "imu/raw": dict(t=t, k=d["k"],
                        ax=d["f_b"][0], ay=d["f_b"][1], az=d["f_b"][2],    # [g]
                        wx=d["w_b"][0], wy=d["w_b"][1], wz=d["w_b"][2],    # [rad/s]
                        mx=d["m_b"][0], my=d["m_b"][1], mz=d["m_b"][2],    # [µT]
                        mag_nuevo=d["mag_nuevo"]),
        "est/kf": dict(t=t, k=d["k"], phi=x[0], theta=x[1], psi=x[2],
                       b_phi=x[3], b_theta=x[4], b_psi=x[5]),
        "est/imu": dict(t=t, k=d["k"], phi=d["x_imu"][0], theta=d["x_imu"][1],
                        psi=d["x_imu"][2]),
        "est/gyro": dict(t=t, k=d["k"], phi=d["eta_gyro"][0],
                         theta=d["eta_gyro"][1], psi=d["eta_gyro"][2]),
        "est/acc": dict(t=t, k=d["k"], phi=d["z_acc"][0], theta=d["z_acc"][1]),
        "diag/kf": dict(t=t, k=d["k"], P_diag=d["P_diag"], K=d["K"],
                        loop_us=d["loop_us"], overruns=d["overruns"],
                        err_i2c=d["err_i2c"]),
    }
    if d["mag_presente"] and d["mag_nuevo"]:
        msgs["est/mag"] = dict(t=t, k=d["k"], psi=d["psi_mag"])
    return msgs


class Desempaquetador:
    """Busca tramas válidas en un flujo de bytes (se re-sincroniza solo)."""

    def __init__(self):
        self.buf = bytearray()
        self.malas = 0
        self.texto = bytearray()   # líneas '# ...' que imprime la ESP32 al arrancar

    def alimentar(self, datos: bytes):
        self.buf += datos
        tramas = []
        n_total = 3 + LEN_PAYLOAD + 2
        while True:
            j = self.buf.find(SYNC)
            if j < 0:
                # guardar el último byte por si es el 0xAA de la próxima trama
                self.texto += self.buf[:-1]
                del self.buf[:-1]
                break
            if j > 0:
                self.texto += self.buf[:j]
                del self.buf[:j]
            if len(self.buf) < n_total:
                break
            if self.buf[2] != LEN_PAYLOAD:
                self.malas += 1
                del self.buf[:1]
                continue
            payload = bytes(self.buf[3:3 + LEN_PAYLOAD])
            chk = self.buf[3 + LEN_PAYLOAD] | (self.buf[4 + LEN_PAYLOAD] << 8)
            if chk != fletcher16(payload):
                self.malas += 1
                del self.buf[:1]
                continue
            tramas.append(decodificar(payload))
            del self.buf[:n_total]
        return tramas

    def lineas_texto(self):
        """Devuelve las líneas de texto completas recibidas fuera de las tramas."""
        out = []
        while b"\n" in self.texto:
            linea, _, resto = self.texto.partition(b"\n")
            self.texto = bytearray(resto)
            s = linea.decode("utf-8", "ignore").strip()
            if s.startswith("#"):
                out.append(s)
        if len(self.texto) > 4096:   # basura binaria acumulada: descartarla
            self.texto.clear()
        return out
