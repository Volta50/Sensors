"""Actividad 4: efecto del FIR de orden 10 vs orden 20 sobre una señal ruidosa."""
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import firwin, lfilter

fs = 25_000
fc = 0.8 * fs / 2          # 10 kHz
T = 0.02                   # 20 ms de señal
t = np.arange(0, T, 1 / fs)
rng = np.random.default_rng(0)

# Señal útil: vibración con componentes de 1, 4 y 9 kHz
util = 1.0 * np.sin(2 * np.pi * 1e3 * t) + 0.5 * np.sin(2 * np.pi * 4e3 * t) \
     + 0.3 * np.sin(2 * np.pi * 9e3 * t)
interf = 1.0 * np.sin(2 * np.pi * 12e3 * t)      # Interferencia de 12 kHz
ruido = 0.01 * rng.standard_normal(t.size)        # Ruido blanco
x = util + interf + ruido

filtros = {M: firwin(M + 1, fc, fs=fs, window="hamming") for M in (10, 20)}
salidas = {}
for M, b in filtros.items():
    y = lfilter(b, 1, x)
    d = M // 2                                   # retardo de grupo [muestras]
    y = np.r_[y[d:], np.zeros(d)]                # alinear con la entrada
    salidas[M] = y


def rms(v):
    return np.sqrt(np.mean(v ** 2))


n0 = 40                                          # descartar transitorio inicial
print(f"Error RMS respecto a la señal útil (entrada): {rms((x - util)[n0:-n0]):.3f}")
for M, y in salidas.items():
    print(f"Error RMS orden {M}: {rms((y - util)[n0:-n0]):.3f}")

# Amplitud de cada tono antes y después (proyección sobre seno/coseno)
def amplitud(v, f0):
    c = np.exp(-2j * np.pi * f0 * t[n0:-n0])
    return 2 * np.abs(np.mean(v[n0:-n0] * c))

print("\nAmplitud de cada componente:")
print("  f [kHz] | entrada | orden 10 | orden 20")
for f0 in (1e3, 4e3, 9e3, 12e3):
    print(f"  {f0/1e3:7.0f} | {amplitud(x, f0):7.3f} | {amplitud(salidas[10], f0):8.3f} | {amplitud(salidas[20], f0):8.3f}")

# --- Gráficas ---
fig, axs = plt.subplots(2, 1, figsize=(10, 8))

# Tiempo: 2 ms
m = (t >= 0.005) & (t < 0.007)
axs[0].plot(t[m] * 1e3, x[m], color="0.75", label="Entrada ruidosa")
axs[0].plot(t[m] * 1e3, util[m], "k", lw=2, label="Señal útil")
for M, y in salidas.items():
    axs[0].plot(t[m] * 1e3, y[m], lw=1.3, label=f"FIR orden {M}")
axs[0].set_xlabel("Tiempo [ms]")
axs[0].set_ylabel("Amplitud")
axs[0].set_title("Señal en el tiempo")
axs[0].legend(loc="upper right", fontsize=8)
axs[0].grid(True)

# Espectro
win = np.hanning(t.size)
f = np.fft.rfftfreq(t.size, 1 / fs)
def espectro(v):
    return 20 * np.log10(np.abs(np.fft.rfft(v * win)) / (win.sum() / 2) + 1e-6)
axs[1].plot(f / 1e3, espectro(x), color="0.75", label="Entrada ruidosa")
for M, y in salidas.items():
    axs[1].plot(f / 1e3, espectro(y), lw=1.2, label=f"FIR orden {M}")
axs[1].axvline(10, color="gray", ls="--", lw=0.8)
axs[1].axvline(12, color="r", ls="--", lw=0.8)
axs[1].set_xlabel("Frecuencia [kHz]")
axs[1].set_ylabel("Magnitud [dB]")
axs[1].set_title("Espectro")
axs[1].set_ylim(-80, 5)
axs[1].legend(fontsize=8)
axs[1].grid(True)

plt.tight_layout()
plt.savefig("fir_ruido_10_vs_20.png", dpi=200)
plt.show()
