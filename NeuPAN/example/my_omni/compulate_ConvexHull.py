from scipy.spatial import ConvexHull
import numpy as np

# 车身四个角点 (0.3m x 0.2m 矩形)
body = np.array([
    [-0.15, -0.10],  # 左下
    [ 0.15, -0.10],  # 右下
    [ 0.15,  0.10],  # 右上
    [-0.15,  0.10]   # 左上
])

# 轮子1 (右前) 的四个角点
wheel1 = np.array([
    [0.04, 0.105], [0.16, 0.105],
    [0.04, 0.155], [0.16, 0.155]
])

# 轮子2 (右后) 的四个角点
wheel2 = np.array([
    [-0.16, 0.105], [-0.04, 0.105],
    [-0.16, 0.155], [-0.04, 0.155]
])

# 轮子3 (左前) 的四个角点
wheel3 = np.array([
    [0.04, -0.155], [0.16, -0.155],
    [0.04, -0.105], [0.16, -0.105]
])

# 轮子4 (左后) 的四个角点
wheel4 = np.array([
    [-0.16, -0.155], [-0.04, -0.155],
    [-0.16, -0.105], [-0.04, -0.105]
])

# 合并所有点
all_points = np.vstack([body, wheel1, wheel2, wheel3, wheel4])

# 计算凸包
hull = ConvexHull(all_points)

# 获取凸包顶点坐标（按逆时针顺序）
hull_vertices = all_points[hull.vertices]
print("机器人整体的凸包顶点坐标 (单位: 米):")
print(hull_vertices)