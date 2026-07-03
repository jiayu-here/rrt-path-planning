# RRT / RRT* 路径规划演示工程

这是一个纯 Python 标准库实现的二维路径规划工程，不需要安装第三方包。

工程支持：

- 基础 RRT：优先快速找到一条可行路径。
- RRT*：在可行路径基础上继续重连优化，通常能得到更短路径。
- 圆形、矩形、多边形障碍物。
- JSON 地图配置。
- GUI 可视化演示：运行、暂停、继续、单步、速度调节、换随机种子。
- 路径导出：CSV 保存简化路径，JSON 保存完整路径和元数据。
- 单元测试：覆盖默认地图、窄通道地图、无解地图、导出功能和非法起点。

## 目录说明

- `src/rrt.py`：RRT / RRT* 核心算法，包含采样、扩展、碰撞检测、RRT* 重连、路径回溯和路径简化。
- `src/map_io.py`：地图 JSON 读取、规划器构造、路径 CSV / JSON 导出。
- `maps/default.json`：默认混合障碍物地图。
- `maps/narrow_passage.json`：窄通道测试地图。
- `maps/blocked_wall.json`：无解测试地图。
- `app.py`：图形界面和命令行入口。
- `tests/test_rrt.py`：自动验证用例。
- `run_demo.bat`：双击启动可视化演示。
- `run_tests.bat`：双击运行测试。
- `outputs/`：路径导出结果目录。

## 运行演示

双击：

```bat
run_demo.bat
```

或在命令行进入工程目录后运行：

```bat
python app.py
```

界面说明：

- `算法`：选择 `rrt` 或 `rrt_star`。
- `运行`：重新规划并播放随机树生长过程。
- `暂停 / 继续`：控制动画播放，不会重新计算路径。
- `单步`：每次只画一批树枝，便于观察扩展过程。
- `换种子`：更换随机种子并重新规划。
- `导出路径`：把当前成功路径保存到 `outputs/`。
- `速度`：控制每帧绘制多少个树节点。

## 命令行运行

基础 RRT：

```bat
python app.py --headless --algorithm rrt --export
```

RRT*：

```bat
python app.py --headless --algorithm rrt_star --export
```

指定地图：

```bat
python app.py --headless --map maps\narrow_passage.json --algorithm rrt
```

## 地图配置

地图文件是 JSON。核心字段：

```json
{
  "width": 820,
  "height": 520,
  "start": [55, 460],
  "goal": [770, 60],
  "obstacles": [
    { "type": "circle", "x": 170, "y": 390, "radius": 58 },
    { "type": "rectangle", "x": 380, "y": 300, "width": 130, "height": 80 },
    { "type": "polygon", "points": [[520, 130], [625, 105], [670, 180]] }
  ],
  "planner": {
    "step_size": 24,
    "goal_radius": 22,
    "goal_sample_rate": 0.14,
    "max_iterations": 550,
    "robot_radius": 5,
    "rewire_radius": 45
  }
}
```

参数含义：

- `step_size`：随机树每次向采样点扩展的最大距离。
- `goal_radius`：新节点距离终点多近时，尝试连接终点。
- `goal_sample_rate`：直接采样终点的概率，适当增大可以更快靠近目标。
- `max_iterations`：最大迭代次数。
- `robot_radius`：机器人半径，碰撞检测会按这个半径给障碍物留安全距离。
- `rewire_radius`：RRT* 查找附近节点并尝试重连的半径。

## 路径导出

导出后会在 `outputs/` 生成：

- `latest_rrt.csv` / `latest_rrt_star.csv`：最终简化路径点。
- `latest_rrt.json` / `latest_rrt_star.json`：原始路径、简化路径、迭代次数、节点数量、地图和算法信息。

CSV 格式：

```csv
index,x,y
0,55.000000,460.000000
1,120.681045,332.841503
```

## 运行测试

双击：

```bat
run_tests.bat
```

或命令行运行：

```bat
python -m unittest discover -s tests -v
```
