# 20250918 Wakkk Test
import numpy as np
import math

class SensorCalibrator:
    def __init__(self):
        # 初始化校准状态
        self.XtY = np.zeros(4, dtype=np.float64)
        self.XtX = np.zeros((4, 4), dtype=np.float64)
    
    def reset_state(self):
        """重置校准状态"""
        self.XtY.fill(0)
        self.XtX.fill(0)
    
    def push_sample_for_offset_calculation(self, sample):
        """
        推送样本用于偏移计算
        sample: 包含3个元素的列表或numpy数组
        """
        x, y, z = sample[0], sample[1], sample[2]
        
        # 更新XtX矩阵
        self.XtX[0][0] += x * x
        self.XtX[0][1] += x * y
        self.XtX[0][2] += x * z
        self.XtX[0][3] += x
        
        self.XtX[1][0] += y * x
        self.XtX[1][1] += y * y
        self.XtX[1][2] += y * z
        self.XtX[1][3] += y
        
        self.XtX[2][0] += z * x
        self.XtX[2][1] += z * y
        self.XtX[2][2] += z * z
        self.XtX[2][3] += z
        
        self.XtX[3][0] += x
        self.XtX[3][1] += y
        self.XtX[3][2] += z
        self.XtX[3][3] += 1
        
        # 计算平方和并更新XtY
        square_sum = x*x + y*y + z*z
        self.XtY[0] += x * square_sum
        self.XtY[1] += y * square_sum
        self.XtY[2] += z * square_sum
        self.XtY[3] += square_sum
    
    def push_sample_for_scale_calculation(self, axis, sample, target):
        """
        推送样本用于比例计算
        axis: 坐标轴
        sample: 包含3个元素的列表或numpy数组
        target: 目标值
        """
        scaled_samples = [s / target for s in sample]
        
        for i in range(3):
            self.XtX[axis][i] += scaled_samples[i] * scaled_samples[i]
            self.XtX[3][i] += scaled_samples[i] * scaled_samples[i]
        
        self.XtX[axis][3] += 1
        self.XtY[axis] += 1
        self.XtY[3] += 1
    
    def _gauss_lr(self, mat):
        """高斯LR分解(内部使用)"""
        n = 4
        for i in range(n):
            # 计算R
            for j in range(i, n):
                for k in range(i):
                    mat[i][j] -= mat[i][k] * mat[k][j]
            
            # 计算L
            for j in range(i + 1, n):
                for k in range(i):
                    mat[j][i] -= mat[j][k] * mat[k][i]
                mat[j][i] /= mat[i][i]
    
    def _forward_substitution(self, lr, b):
        """前向替换(内部使用)"""
        n = 4
        y = np.zeros(n, dtype=np.float64)
        for i in range(n):
            y[i] = b[i]
            for k in range(i):
                y[i] -= lr[i][k] * y[k]
        return y
    
    def _backward_substitution(self, lr, y):
        """后向替换（内部使用）"""
        n = 4
        x = np.zeros(n, dtype=np.float64)
        for i in range(n-1, -1, -1):
            x[i] = y[i]
            for k in range(i+1, n):
                x[i] -= lr[i][k] * x[k]
            x[i] /= lr[i][i]
        return x
    
    def _solve_lgs(self, a, b):
        """解线性方程组（内部使用）"""
        # 创建矩阵副本以避免修改原始数据
        mat = np.copy(a)
        self._gauss_lr(mat)
        y = self._forward_substitution(mat, b)
        x = self._backward_substitution(mat, y)
        return x
    
    def _validate_result(self, result):
        """验证结果是否有效(非NaN和非INF)"""
        for val in result:
            if math.isnan(val) or math.isinf(val):
                return False
        return True
    
    def solve_for_offset(self):
        """求解偏移量"""
        # 创建矩阵副本以避免修改原始数据
        xtx_copy = np.copy(self.XtX)
        xty_copy = np.copy(self.XtY)
        
        beta = self._solve_lgs(xtx_copy, xty_copy)
        result = [beta[i] / 2 for i in range(3)]
        return self._validate_result(result), result
    
    def solve_for_scale(self):
        """求解比例因子"""
        # 创建矩阵副本以避免修改原始数据
        xtx_copy = np.copy(self.XtX)
        xty_copy = np.copy(self.XtY)
        
        beta = self._solve_lgs(xtx_copy, xty_copy)
        result = [math.sqrt(beta[i]) for i in range(3)]
        return self._validate_result(result), result

# TEST
if __name__ == '__main__':
    calibrator = SensorCalibrator()
    calibrator.push_sample_for_scale_calculation(0, [-1.2, 0.0, 0.0], 1.0)
    calibrator.push_sample_for_scale_calculation(0, [1.2, 0.0, 0.0], 1.0)
    calibrator.push_sample_for_scale_calculation(1, [0.0, -1.0, 0.0], 1.0)
    calibrator.push_sample_for_scale_calculation(1, [0.0, 1.0, 0.0], 1.0)
    calibrator.push_sample_for_scale_calculation(2, [0.0, 0.0, -1.0], 1.0)
    calibrator.push_sample_for_scale_calculation(2, [0.0, 0.0, 1.0], 1.0)
    valid, offset = calibrator.solve_for_scale()
    calibrator.reset_state()
    print(valid, offset)
