int32 id # 追踪ID（-1表示未分配）
string team # "red" / "blue" / "unknown"
float32 confidence # 检测置信度（0~1）


# 边界框（像素）
float32 xmin
float32 ymin
float32 xmax
float32 ymax


# 图像坐标系下的中心/朝向与速度（像素/像素每秒）
float32 cx
float32 cy
float32 yaw # 简化自朝向（由轨迹估计），单位：弧度
float32 vx
float32 vy


builtin_interfaces/Time stamp