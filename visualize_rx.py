import numpy as np

# Optional plotting (won't crash if matplotlib missing)
try:
    import matplotlib.pyplot as plt
    HAVE_PLT = True
except Exception as e:
    print("[viz] matplotlib not available:", e)
    HAVE_PLT = False

def load_syms(path="rx_syms.txt"):
    a = np.loadtxt(path)
    if a.ndim == 1:
        a = a.reshape(-1, 2)
    return a[:,0] + 1j*a[:,1]

def load_bits(path="rx_bits.txt"):
    b = np.loadtxt(path)
    if b.size == 0:
        return np.array([], dtype=np.uint8)
    return b.astype(np.uint8)

syms = load_syms()
bits = load_bits()

mag = np.abs(syms)
print(f"[viz] symbols={len(syms)} bits={len(bits)}")
print(f"[viz] |sym|: mean={mag.mean():.4f} median={np.median(mag):.4f} p10={np.percentile(mag,10):.4f} p90={np.percentile(mag,90):.4f}")
print(f"[viz] |sym|<0.2: {(mag < 0.2).mean()*100:.2f}%")
print(f"[viz] |sym|<0.1: {(mag < 0.1).mean()*100:.2f}%")

# phase change proxy (after differential, should cluster)
dphi = np.angle(syms[1:] * np.conj(syms[:-1])) if len(syms) > 1 else np.array([])
if dphi.size:
    print(f"[viz] dphi std={np.std(dphi):.3f} rad")

if HAVE_PLT:
    plt.figure()
    plt.scatter(syms.real, syms.imag, s=3)
    plt.title("Constellation (rx_syms)")
    plt.xlabel("I"); plt.ylabel("Q")
    plt.axis("equal")
    plt.grid(True)

    plt.figure()
    plt.hist(mag, bins=80)
    plt.title("|symbol| histogram")
    plt.xlabel("|sym|"); plt.ylabel("count")
    plt.grid(True)

    if dphi.size:
        plt.figure()
        plt.hist(dphi, bins=80)
        plt.title("Angle(s[n]*conj(s[n-1])) histogram")
        plt.xlabel("rad"); plt.ylabel("count")
        plt.grid(True)

    plt.show()
