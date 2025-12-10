import numpy as np
import matplotlib.pyplot as plt

# ------------------------------------
# Load CSV using NumPy
# ------------------------------------
csv_path = "joint4_log.csv"   # change as needed

# Load header separately
with open(csv_path, "r") as f:
    header = f.readline().strip().split(",")

# Load data (skip header row)
data = np.loadtxt(csv_path, delimiter=",", skiprows=1)

print("Loaded columns:", header)
print("Data shape:", data.shape)

# ------------------------------------
# Plot each column vs index
# ------------------------------------
plt.figure(figsize=(10, 6))

num_cols = data.shape[1]

for i in range(1, num_cols):
    plt.plot(data[:, 0], data[:, i], label=header[i])

plt.xlabel("Time (s)")
plt.ylabel("Position (mm)")
# plt.grid(True)
plt.legend()
plt.title("Joint4 Pos Log")

plt.tight_layout()

# ------------------------------------
# Save 600 dpi figure
# ------------------------------------

output_path = "joint4_plot_600dpi.png"
plt.savefig(output_path, dpi=600)
plt.show()
print(f"Saved high-resolution plot to {output_path}")

