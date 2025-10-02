# 20250805 Wakkk
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from scipy.optimize import leastsq

mag_average_magnitude = 0.5669031500186283  # 测量平均值 / 理论实际磁场强度

data = np.load("mag_data.npy")
# [timestamp, mx, my, mz] 数据格式
offset = 100
timestamp = data[offset:, 0]
_mag_x = data[offset:, 1]
_mag_y = data[offset:, 2]
_mag_z = data[offset:, 3]
_mag_norm = np.sqrt(_mag_x ** 2 + _mag_y ** 2 + _mag_z ** 2) # 原始模值
original_data_len = len(timestamp) # 原始数据长度

# 对数据进行初步筛选
relative_error = 0.5 # 允许的最大相对误差
mag_norm_min = mag_average_magnitude * (1 - relative_error)  # 允许的最小模值
mag_norm_max = mag_average_magnitude * (1 + relative_error)  # 允许的最大模值

mag_x = []
mag_y = []
mag_z = []
mag_norm = [] # 经过筛选后的模值
for i in range(original_data_len):
    if _mag_norm[i] < mag_norm_min or _mag_norm[i] > mag_norm_max:
        continue
    mag_x.append(_mag_x[i])
    mag_y.append(_mag_y[i])
    mag_z.append(_mag_z[i])
    mag_norm.append(_mag_norm[i])

adopted_data_len = len(mag_norm) # 经过筛选后的数据长度

print("original_data_len:", original_data_len)
original_norm_min = np.min(_mag_norm)
original_norm_max = np.max(_mag_norm)
print("original_norm_min:", original_norm_min)
print("original_norm_max:", original_norm_max)

print("adopted_data_len:", adopted_data_len)
adopted_norm_min = np.min(mag_norm)
adopted_norm_max = np.max(mag_norm)
print("adopted_norm_min:", adopted_norm_min)
print("adopted_norm_max:", adopted_norm_max)

# # 绘制筛选后的数据
# fig = plt.figure()
# ax = fig.add_subplot(111, projection='3d')
# ax.scatter(mag_x, mag_y, mag_z, c='b', s=1)
# ax.set_xlabel('MAG X')
# ax.set_ylabel('MAG Y')
# ax.set_zlabel('MAG Z')
# plt.show()

#########################################CALIB#########################################

mean_magnitude = np.mean(mag_norm)
variance_magnitude = np.var(mag_norm)
print(f"Average Magnitude: {mean_magnitude}")
print(f"Average Variance: {variance_magnitude}")

def ellipsoid_eq(params, x, y, z):
    x_scale, y_scale, z_scale, x_bias, y_bias, z_bias = params  # 三轴比例和三轴偏置
    return ((x - x_bias)/x_scale)**2 + ((y - y_bias)/y_scale)**2 + ((z - z_bias)/z_scale)**2 - 1

def residuals(params, x, y, z):
    return ellipsoid_eq(params, x, y, z)

# 初始参数估计
initial_guess = [mean_magnitude, mean_magnitude, mean_magnitude, 0.0, 0.0, 0.0]

result, ier = leastsq(residuals, initial_guess, args=(mag_x, mag_y, mag_z))
x_scale, y_scale, z_scale, x_bias, y_bias, z_bias = result

print(f"Param: x_scale = {x_scale}, y_scale = {y_scale}, z_scale = {z_scale}, x_bias = {x_bias}, y_bias = {y_bias}, z_bias = {z_bias}")

fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection='3d')

ax.scatter(mag_x, mag_y, mag_z, c='r', marker='.', s=1, label='Data Points')

u = np.linspace(0, 2 * np.pi, 100)
v = np.linspace(0, np.pi, 100)

x = x_scale * np.outer(np.cos(u), np.sin(v)) + x_bias
y = y_scale * np.outer(np.sin(u), np.sin(v)) + y_bias
z = z_scale * np.outer(np.ones_like(u), np.cos(v)) + z_bias

ax.plot_surface(x, y, z, color='b', alpha=0.2, label='Fitted Ellipsoid')

ax.set_xlabel('X Axis')
ax.set_ylabel('Y Axis')
ax.set_zlabel('Z Axis')

ax.legend()
plt.show()
