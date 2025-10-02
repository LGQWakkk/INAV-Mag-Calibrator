# 20250918 Wakkk
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from calibrator import *

data = np.load("mag_data.npy")
# 数据格式: [timestamp, mx, my, mz]
offset = 100 # 跳过读取初始的干扰较大数据
timestamp = data[offset:, 0]
_mag_x = data[offset:, 1]
_mag_y = data[offset:, 2]
_mag_z = data[offset:, 3]
_mag_norm = np.sqrt(_mag_x ** 2 + _mag_y ** 2 + _mag_z ** 2) # 原始模值序列
mag_average_magnitude = np.mean(_mag_norm) # 计算平均模值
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
calibrator = SensorCalibrator()
for i in range(adopted_data_len):
    calibrator.push_sample_for_offset_calculation([mag_x[i], mag_y[i], mag_z[i]])
valid, offset = calibrator.solve_for_offset()
calibrator.reset_state()
print("offset:", offset)
# 此程序求解结果:
# offset: [-0.05992511441867032, -0.029627868728180257, 0.00410642379538516]
# Scipy求解结果参考:
# x_scale = 0.4453439565871948, y_scale = 0.45347589775265035, z_scale = 0.4489776059015431
# x_bias = -0.0590642226514415, y_bias = -0.031782564834763986, z_bias = 0.004148478756233919
