# Robot Inspection Skill - 机器人巡检拍照技能

## 功能描述
用于机器人自动巡检任务：切换指定轨迹，然后每隔固定时间拍摄一张照片保存，按时间顺序命名。适用于园区巡检、测绘、数据采集等场景。

**支持功能：**
- 按正确流程切换轨迹（清理 → 依次切到第N条 → 执行）
- 自动定时拍照，保存到指定目录
- 照片按时间戳命名，自动排序
- 后台持续运行，不中断巡检

## 依赖
- ROS2 Humble
- 已运行 `detour_follow_path` 节点（轨迹管理）
- 已运行 RealSense 相机节点
- `cv_bridge` 和 OpenCV Python 包

## 使用方法

### 参数
- `N`: 要切换到第N条轨迹（从1开始计数，默认=2）
- `interval_minutes`: 拍照间隔分钟数（默认=1）
- `save_dir`: 照片保存目录（默认=/home/tom/Pictures/ceshi）

### 示例
```
帮我自检机器人状态，切换到第二条轨迹，开始巡检，每隔一分钟拍一张照片保存在/home/tom/Pictures/ceshi
```

或者：
```
切换到第3条轨迹，开始巡检，每2分钟拍一张照片保存到/home/tom/Pictures/test
```

## 轨迹切换正确流程（根据 detour_follow_path_node.cpp 源码分析）

节点逻辑：
- 清空后，`traj_next` 按文件列表字母顺序依次循环选择
- 文件自动排序，第一个文件索引 `0` = 第1条，第二个文件索引 `1` = 第2条
- 所以要选中第N条轨迹，需要发布 **N-1次** `traj_next`

**正确步骤：**
1. **清空选择**：发布 `std_msgs/msg/Empty` 到 `/traj_clear_selected`
2. **依次加载**：发布 **N-1次** `std_msgs/msg/Empty` 到 `/traj_next`
   - 切第1条：发布 1次 → 索引 0
   - 切第2条：发布 2次 → 索引 1 ✅
   - 切第N条：发布 N次 → 索引 N-1
3. **预览**：加载后自动发布路径到 `/traj_preview`
4. **执行**：发布 `std_msgs/msg/Empty` 到 `/traj_execute_selected`

**轨迹目录**：默认轨迹保存在 `/home/tom/Downloads/ros2_ws/guiji`，扩展名为 `.path`，按文件名自动排序

## 拍照程序
后台运行ROS节点，订阅 `/camera/camera/color/image_raw`，每隔指定时间保存一张JPG照片，文件名格式：
```
YYYYMMDD_HHMMSS_xxxx.jpg
```
其中 `xxxx` 是递增序号，保证自动按时间排序。

## 停止巡检拍照
```
killall -9 python3 && pkill -f inspection_camera
```

## 作者
OpenClaw 基于用户代码自动生成
