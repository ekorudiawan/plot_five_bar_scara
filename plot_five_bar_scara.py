import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from mpl_toolkits.mplot3d import Axes3D

# Parameter robot SCARA (dalam meter)
# Sesuaikan dengan desain Anda
l0 = 0.0415  # Jarak tengah base ke lengan 1
l1 = 0.25664  # Panjang lengan 1 (active link)
l2 = 0.26256  # Panjang lengan 2 (passive link)

# Batas sudut joint (dalam derajat)
theta_a1_min, theta_a1_max = 0, 180
theta_a2_min, theta_a2_max = 0, 180

# Batas Z-axis (dalam meter)
z_min, z_max = 0.0, 0.8

def five_bar_forward_kinematics(theta_a1, theta_a2, l0, l1, l2):
    """
    Menghitung posisi end-effector berdasarkan sudut joint aktif
    
    Parameters:
    - theta_a1: sudut joint aktif kiri (radians)
    - theta_a2: sudut joint aktif kanan (radians)
    - l0, l1, l2: parameter panjang link
    
    Returns:
    - (x, y): posisi end-effector atau (None, None) jika tidak valid
    """
    m = 2 * l0 + l1 * (np.cos(theta_a2) - np.cos(theta_a1))
    n = l1 * (np.sin(theta_a2) - np.sin(theta_a1))
    d = np.sqrt(m**2 + n**2)
    
    # Cek apakah posisi dapat dicapai
    if d >= 2 * l2:
        return None, None
    
    phi_1 = np.arccos(d / (2 * l2))
    phi_2 = np.arctan2(n, m)
    theta_p1 = phi_1 + phi_2
    
    x = -l0 + l1 * np.cos(theta_a1) + l2 * np.cos(theta_p1)
    y = l1 * np.sin(theta_a1) + l2 * np.sin(theta_p1)
    
    return x, y

# Generate workspace points
resolution = 50  # Resolusi grid
theta_a1_range = np.linspace(np.radians(theta_a1_min), np.radians(theta_a1_max), resolution)
theta_a2_range = np.linspace(np.radians(theta_a2_min), np.radians(theta_a2_max), resolution)

# Menyimpan posisi yang valid
x_positions = []
y_positions = []

for theta_a1 in theta_a1_range:
    for theta_a2 in theta_a2_range:
        x, y = five_bar_forward_kinematics(theta_a1, theta_a2, l0, l1, l2)
        if x is not None and y is not None and y >= 0:  # Filter hanya y positif atau nol
            x_positions.append(x)
            y_positions.append(y)

x_positions = np.array(x_positions)
y_positions = np.array(y_positions)

# Visualisasi 2D Workspace (X-Y Plane)
fig, ax1 = plt.subplots(1, 1, figsize=(10, 8))

# Scatter plot reachable workspace
scatter = ax1.scatter(x_positions, y_positions, c='blue', s=1, alpha=0.5)
ax1.set_xlabel('X Position (m)', fontsize=12)
ax1.set_ylabel('Y Position (m)', fontsize=12)
ax1.set_title('SCARA Five-Bar Linkage\nReachable Workspace (X-Y Plane)', fontsize=14, fontweight='bold')
ax1.grid(True, alpha=0.3)
ax1.axis('equal')
ax1.axhline(y=0, color='k', linewidth=0.5)
ax1.axvline(x=0, color='k', linewidth=0.5)

# Tambahkan marker untuk base positions
ax1.plot(-l0, 0, 'ro', markersize=10, label='Left Base')
ax1.plot(l0, 0, 'go', markersize=10, label='Right Base')
ax1.legend()

plt.tight_layout()
plt.show()

# Statistik workspace
print("=" * 50)
print("SCARA FIVE-BAR LINKAGE WORKSPACE ANALYSIS")
print("=" * 50)
print(f"Link Parameters:")
print(f"  l0 (base distance): {l0:.3f} m")
print(f"  l1 (active link): {l1:.3f} m")
print(f"  l2 (passive link): {l2:.3f} m")
print(f"\nJoint Limits:")
print(f"  Joint 1: {theta_a1_min}° to {theta_a1_max}°")
print(f"  Joint 2: {theta_a2_min}° to {theta_a2_max}°")
print(f"  Joint 3 (Z-axis): {z_min:.3f} m to {z_max:.3f} m")
print(f"\nWorkspace Statistics (X-Y Plane):")
print(f"  X range: {x_positions.min():.3f} m to {x_positions.max():.3f} m")
print(f"  Y range: {y_positions.min():.3f} m to {y_positions.max():.3f} m")
print(f"  Workspace width: {x_positions.max() - x_positions.min():.3f} m")
print(f"  Workspace depth: {abs(y_positions.max() - y_positions.min()):.3f} m")
print(f"  Total reachable points: {len(x_positions)}/{resolution*resolution}")
print(f"  Reachability: {len(x_positions)/(resolution*resolution)*100:.1f}%")
print("=" * 50)