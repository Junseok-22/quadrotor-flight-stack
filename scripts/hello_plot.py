"""Environment check: numpy + matplotlib work headless (WSL)."""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else "hello_plot.png"
t = np.linspace(0, 2, 500)
z = 1 - np.exp(-3 * t) * np.cos(8 * t)  # toy altitude step response
plt.plot(t, z)
plt.xlabel("t [s]")
plt.ylabel("z [m]")
plt.title("hello quadrotor")
plt.grid(True)
plt.savefig(out, dpi=100)
print(f"numpy {np.__version__}, matplotlib {matplotlib.__version__}")
