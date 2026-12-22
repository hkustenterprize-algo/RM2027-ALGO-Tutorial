import numpy as np

rng = np.random.default_rng(7)
xy = rng.uniform(-0.2, 0.2, size=(120, 2))
z = 0.1 * xy[:, 0] - 0.05 * xy[:, 1] + rng.normal(0.0, 0.01, size=120)
P = np.column_stack((xy, z))

mean = P.mean(axis=0)
D = P - mean
cov = D.T @ D / len(P)
vals, vecs = np.linalg.eigh(cov)
normal = vecs[:, 0]
if normal[2] < 0:
    normal = -normal

np.set_printoptions(precision=4, suppress=True)
print("covariance =\n", cov)
print("normal =", normal)

# 可视化部分使用 matplotlib
import matplotlib.pyplot as plt

theta = np.linspace(0, 2 * np.pi, 40)
phi = np.linspace(0, np.pi, 20)
sphere = np.stack([
    np.outer(np.cos(theta), np.sin(phi)),
    np.outer(np.sin(theta), np.sin(phi)),
    np.outer(np.ones_like(theta), np.cos(phi)),
], axis=-1)
R = vecs * (np.sqrt(np.maximum(vals, 0.0)) * 2.0)  # 2σ
ellipsoid = mean + sphere @ R.T

fig = plt.figure(figsize=(8, 6))
ax = fig.add_subplot(111, projection="3d")
ax.scatter(P[:, 0], P[:, 1], P[:, 2], s=25, label="point cloud")
ax.scatter(*mean, s=50, color="black", label="mean")
ax.plot_surface(
    ellipsoid[..., 0],
    ellipsoid[..., 1],
    ellipsoid[..., 2],
    color="tab:orange",
    alpha=0.25,
    linewidth=0,
)
ax.quiver(
    *mean,
    *normal,
    length=0.35,
    color="tab:red",
    linewidth=2,
    label="unit normal",
)
ax.set(
    xlabel="x",
    ylabel="y",
    zlabel="z",
    title="Point cloud, unit normal, and 2σ covariance ellipsoid",
)
ax.set_box_aspect((1, 1, 1))
lim = 0.4
ax.set_xlim(mean[0] - lim, mean[0] + lim)
ax.set_ylim(mean[1] - lim, mean[1] + lim)
ax.set_zlim(mean[2] - lim, mean[2] + lim)
ax.legend()
plt.show()
