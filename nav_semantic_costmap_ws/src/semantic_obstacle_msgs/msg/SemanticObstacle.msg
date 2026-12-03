# 单个语义障碍物（支持沿外形膨胀）
geometry_msgs/Point position          # 簇中心（兼容旧逻辑）
int32 type                            # 0静态 1准静态 2动态 3未知 4远距离语义
float64 radius                        # 本体等效半径（由点云外包估算）
geometry_msgs/Point[] points          # 障碍物轮廓/占据点（与 header 同坐标系）
