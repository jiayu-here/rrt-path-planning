"""RRT / RRT* 演示程序入口。

这个文件负责两件事：
1. 命令行模式：运行算法、打印结果、可选导出路径；
2. 图形界面模式：把地图、随机树、原始路径和简化路径画出来。

算法核心不写在这里，而是在 src/rrt.py 中。这样界面代码只负责展示和交互，
算法代码只负责计算路径，两个部分互不干扰。
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import tkinter as tk


PROJECT_DIR = Path(__file__).resolve().parent
SRC_DIR = PROJECT_DIR / "src"
DEFAULT_MAP_PATH = PROJECT_DIR / "maps" / "default.json"
OUTPUT_DIR = PROJECT_DIR / "outputs"

# 把 src 目录加入导入路径，这样 app.py 可以直接 import rrt 和 map_io。
sys.path.insert(0, str(SRC_DIR))

from map_io import build_planner_from_map, export_result_paths, load_map_config, MapConfig
from rrt import CircleObstacle, Obstacle, PolygonObstacle, RectangleObstacle, RRTPlanner, RRTResult


def build_planner(
    seed: int = 7,
    algorithm: str = "rrt",
    map_path: str | Path = DEFAULT_MAP_PATH,
) -> RRTPlanner:
    """给测试和命令行复用的规划器构造函数。

    这里不直接写死地图参数，而是读取 map_path。
    这样测试、命令行和 GUI 都走同一套地图读取逻辑，避免三处参数不一致。
    """

    config = load_map_config(map_path)
    return build_planner_from_map(config, algorithm=algorithm, seed=seed)


def run_headless(map_path: Path, seed: int, algorithm: str, export: bool) -> int:
    """命令行模式：只运行算法，不打开图形窗口。

    这个模式适合验证算法是否能跑通，也适合把路径结果导出给其他软件使用。
    返回 0 表示成功，返回 1 表示没有找到路径。
    """

    config = load_map_config(map_path)
    planner = build_planner_from_map(config, algorithm=algorithm, seed=seed)
    result = planner.plan()

    if not result.success:
        # 无解或迭代次数不足时，result.success 为 False；此时没有路径可打印。
        print(f"{algorithm} failed after {result.iterations} iterations.")
        return 1

    # 同时打印原始路径和简化路径长度，便于比较路径简化是否有效。
    raw_length = planner.path_length(result.path)
    simplified_length = planner.path_length(result.simplified_path)

    print(f"{algorithm} success in {result.iterations} iterations.")
    print(f"Map: {config.name}")
    print(f"Tree nodes: {len(result.nodes)}")
    print(f"Raw path length: {raw_length:.2f}")
    print(f"Simplified path length: {simplified_length:.2f}")
    print("Simplified path:")
    for x, y in result.simplified_path:
        print(f"  ({x:.1f}, {y:.1f})")

    if export:
        csv_path, json_path = export_result_paths(
            result,
            OUTPUT_DIR,
            f"latest_{algorithm}",
            result_metadata(config, planner, result, seed),
        )
        print(f"Exported CSV: {csv_path}")
        print(f"Exported JSON: {json_path}")

    return 0


class RRTApp:
    """Tkinter 可视化窗口。

    算法会先完整计算出随机树，然后界面按批次把树画出来。
    这样做的好处是逻辑简单、结果稳定，也方便暂停、单步和速度控制。
    """

    def __init__(self, root: tk.Tk, map_path: Path, seed: int) -> None:
        # root 是 Tkinter 主窗口；map_path 是当前要展示的地图文件。
        self.root = root
        self.map_path = map_path
        self.map_config = load_map_config(map_path)
        self.seed = seed

        # planner / result 会在点击“运行”后创建。初始化时先设成 None，表示还没有结果。
        self.planner: RRTPlanner | None = None
        self.result: RRTResult | None = None

        # draw_index 表示动画已经画到 result.nodes 的哪个节点。
        # 初始为 1，因为第 0 个节点是起点，没有父节点，不需要画边。
        self.draw_index = 1

        # 这两个状态只控制动画播放，不影响算法本身。
        self.is_paused = False
        self.animation_complete = False

        # Tkinter 变量会自动和界面控件同步，例如 OptionMenu、Scale、Label。
        self.algorithm_var = tk.StringVar(value="rrt")
        self.speed_var = tk.IntVar(value=35)
        self.pause_text = tk.StringVar(value="暂停")
        self.status_var = tk.StringVar(value=f"地图：{self.map_config.name}")

        self.root.title("RRT 路径规划演示")
        # 窗口大小根据地图宽高自动调整，底部额外留出工具栏空间。
        window_width = max(int(self.map_config.width) + 48, 940)
        window_height = int(self.map_config.height) + 145
        self.root.geometry(f"{window_width}x{window_height}")
        self.root.minsize(900, 620)

        self.canvas = tk.Canvas(
            root,
            width=int(self.map_config.width),
            height=int(self.map_config.height),
            bg="#f8fafc",
            highlightthickness=1,
            highlightbackground="#cbd5e1",
        )
        self.canvas.pack(padx=18, pady=(18, 10))

        toolbar = tk.Frame(root)
        toolbar.pack(fill="x", padx=18)

        # 工具栏从左到右依次是：算法选择、运行控制、随机种子、导出、动画速度、状态提示。
        tk.Label(toolbar, text="算法").pack(side="left")
        tk.OptionMenu(toolbar, self.algorithm_var, "rrt", "rrt_star").pack(side="left", padx=(6, 10))
        tk.Button(toolbar, text="运行", command=self.run).pack(side="left")
        tk.Button(toolbar, textvariable=self.pause_text, command=self.toggle_pause).pack(side="left", padx=(8, 0))
        tk.Button(toolbar, text="单步", command=self.step_once).pack(side="left", padx=(8, 0))
        tk.Button(toolbar, text="换种子", command=self.new_seed).pack(side="left", padx=(8, 0))
        tk.Button(toolbar, text="导出路径", command=self.export_current_path).pack(side="left", padx=(8, 0))

        tk.Label(toolbar, text="速度").pack(side="left", padx=(18, 4))
        tk.Scale(toolbar, from_=5, to=120, orient="horizontal", variable=self.speed_var, length=140).pack(side="left")
        tk.Label(toolbar, textvariable=self.status_var, anchor="w").pack(side="left", padx=14)

        self.draw_static_map()

    def run(self) -> None:
        """重新规划并播放随机树生长过程。

        注意：这里是先完整运行算法，得到 result.nodes；
        然后再用动画把 nodes 逐批画出来。这样暂停和单步只影响显示，不影响规划结果。
        """

        # 每次重新运行前都清空画布，恢复地图、起点和终点。
        self.draw_static_map()
        self.is_paused = False
        self.animation_complete = False
        self.pause_text.set("暂停")
        self.draw_index = 1

        algorithm = self.algorithm_var.get()
        self.status_var.set(f"正在运行 {algorithm} ...")
        # 先刷新界面文字，避免算法运行几秒时界面还停留在旧状态。
        self.root.update_idletasks()

        # 根据当前算法选择和随机种子创建规划器。
        self.planner = build_planner_from_map(self.map_config, algorithm=algorithm, seed=self.seed)
        self.result = self.planner.plan()

        if not self.result.success:
            # 未找到路径时仍然把已经探索出的树画出来，方便观察为什么失败。
            self.status_var.set(f"{algorithm} 未找到路径，迭代 {self.result.iterations} 次")
            self.draw_tree_range(1, len(self.result.nodes))
            self.animation_complete = True
            return

        self.status_var.set(
            f"{algorithm} 成功：{len(self.result.nodes)} 个节点，"
            f"路径 {self.planner.path_length(self.result.simplified_path):.1f}px"
        )
        self.animate_tree()

    def toggle_pause(self) -> None:
        """暂停或继续动画，不会重新计算路径。"""

        if self.result is None or self.animation_complete:
            # 没有结果或动画已经结束时，暂停按钮没有实际作用。
            return

        self.is_paused = not self.is_paused
        self.pause_text.set("继续" if self.is_paused else "暂停")

        if not self.is_paused:
            self.animate_tree()

    def step_once(self) -> None:
        """单步绘制一批树枝，适合观察 RRT 如何扩展。"""

        if self.result is None or self.animation_complete:
            return

        self.is_paused = True
        # 单步时强制进入暂停状态，防止点一下后又继续自动播放。
        self.pause_text.set("继续")
        self.draw_next_batch()

    def new_seed(self) -> None:
        """换一个随机种子后重新规划，用来观察随机算法的不同结果。"""

        # seed 只影响随机采样顺序，不改变地图、起点、终点或障碍物。
        self.seed += 1
        self.run()

    def export_current_path(self) -> None:
        """把当前成功路径导出到 outputs 目录。"""

        if self.result is None or self.planner is None or not self.result.success:
            # 只有成功路径才有导出意义；失败结果没有 simplified_path。
            self.status_var.set("没有可导出的成功路径")
            return

        # 文件名带上算法和 seed，避免不同实验结果互相覆盖。
        stem = f"latest_{self.result.algorithm}_seed{self.seed}"
        csv_path, json_path = export_result_paths(
            self.result,
            OUTPUT_DIR,
            stem,
            result_metadata(self.map_config, self.planner, self.result, self.seed),
        )
        self.status_var.set(f"已导出：{csv_path.name} / {json_path.name}")

    def animate_tree(self) -> None:
        # 如果暂停或已经画完，就不再安排下一帧。
        if self.result is None or self.is_paused or self.animation_complete:
            return

        self.draw_next_batch()

        if not self.animation_complete:
            # 18 毫秒后继续画下一批节点，形成动画效果。
            self.root.after(18, self.animate_tree)

    def draw_next_batch(self) -> None:
        if self.result is None:
            return

        # speed_var 表示每一帧画多少个节点。数值越大，动画越快。
        batch_size = max(1, self.speed_var.get())
        end = min(self.draw_index + batch_size, len(self.result.nodes))
        self.draw_tree_range(self.draw_index, end)
        self.draw_index = end

        if self.draw_index >= len(self.result.nodes):
            self.finish_animation()

    def finish_animation(self) -> None:
        if self.result is None or self.planner is None or self.animation_complete:
            return

        self.animation_complete = True
        # 蓝色树画完后，再叠加路径：
        # 橙色是树上回溯得到的原始路径，红色是去掉多余中间点后的简化路径。
        self.draw_path(self.result.path, "#f97316", 2)
        self.draw_path(self.result.simplified_path, "#dc2626", 4)
        self.draw_point(self.map_config.start, "#16a34a", "S")
        self.draw_point(self.map_config.goal, "#dc2626", "G")
        self.status_var.set(
            f"完成：原始 {self.planner.path_length(self.result.path):.1f}px，"
            f"简化 {self.planner.path_length(self.result.simplified_path):.1f}px"
        )

    def draw_static_map(self) -> None:
        """绘制地图边界、障碍物、起点和终点。"""

        width = self.map_config.width
        height = self.map_config.height
        # delete("all") 会清空上一轮树、路径和地图元素。
        self.canvas.delete("all")
        self.canvas.create_rectangle(1, 1, width - 1, height - 1, outline="#94a3b8")

        for obstacle in self.map_config.obstacles:
            self.draw_obstacle(obstacle)

        self.draw_point(self.map_config.start, "#16a34a", "S")
        self.draw_point(self.map_config.goal, "#dc2626", "G")

    def draw_obstacle(self, obstacle: Obstacle) -> None:
        """根据障碍物类型选择对应的绘制方式。"""

        if isinstance(obstacle, CircleObstacle):
            # Tkinter 画圆需要给出外接矩形左上角和右下角坐标。
            self.canvas.create_oval(
                obstacle.x - obstacle.radius,
                obstacle.y - obstacle.radius,
                obstacle.x + obstacle.radius,
                obstacle.y + obstacle.radius,
                fill="#64748b",
                outline="#334155",
            )
            return

        if isinstance(obstacle, RectangleObstacle):
            # 矩形障碍物直接用左上角和右下角绘制。
            self.canvas.create_rectangle(
                obstacle.x,
                obstacle.y,
                obstacle.x + obstacle.width,
                obstacle.y + obstacle.height,
                fill="#64748b",
                outline="#334155",
            )
            return

        if isinstance(obstacle, PolygonObstacle):
            # 多边形需要把 [(x,y), ...] 展平成 [x1,y1,x2,y2,...]。
            coordinates = [coordinate for point in obstacle.points for coordinate in point]
            self.canvas.create_polygon(*coordinates, fill="#64748b", outline="#334155")

    def draw_tree_range(self, start: int, end: int) -> None:
        """把节点和父节点连线，形成 RRT 随机树。"""

        if self.result is None:
            return

        for index in range(start, end):
            node = self.result.nodes[index]
            if node.parent is None:
                # 起点没有父节点，所以没有边可以画。
                continue

            parent = self.result.nodes[node.parent]
            self.canvas.create_line(
                parent.point[0],
                parent.point[1],
                node.point[0],
                node.point[1],
                fill="#93c5fd",
                width=1,
            )

    def draw_path(self, path: list[tuple[float, float]], color: str, width: int) -> None:
        # zip(path, path[1:]) 会生成相邻点对：(p0,p1), (p1,p2), ...
        for a, b in zip(path, path[1:]):
            self.canvas.create_line(a[0], a[1], b[0], b[1], fill=color, width=width)

    def draw_point(self, point: tuple[float, float], color: str, label: str) -> None:
        # 起点和终点用小圆点加文字标记，S 表示 Start，G 表示 Goal。
        x, y = point
        self.canvas.create_oval(x - 9, y - 9, x + 9, y + 9, fill=color, outline="white", width=2)
        self.canvas.create_text(x, y - 19, text=label, fill=color, font=("Segoe UI", 11, "bold"))


def result_metadata(config: MapConfig, planner: RRTPlanner, result: RRTResult, seed: int) -> dict[str, object]:
    """生成导出 JSON 里的元数据。"""

    return {
        "map": config.name,
        "seed": seed,
        "algorithm": result.algorithm,
        "raw_path_length": round(planner.path_length(result.path), 6),
        "simplified_path_length": round(planner.path_length(result.simplified_path), 6),
    }


def main() -> int:
    # 同一个 app.py 同时支持 GUI 和命令行：
    # 不加 --headless 时打开窗口；加 --headless 时只打印规划结果。
    parser = argparse.ArgumentParser(description="RRT / RRT* path planning demo")
    parser.add_argument("--headless", action="store_true", help="run algorithm without opening the GUI")
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP_PATH, help="path to a map JSON file")
    parser.add_argument("--algorithm", choices=["rrt", "rrt_star"], default="rrt", help="planning algorithm")
    parser.add_argument("--seed", type=int, default=7, help="random seed")
    parser.add_argument("--export", action="store_true", help="export path CSV and JSON in headless mode")
    args = parser.parse_args()

    if args.headless:
        return run_headless(args.map, args.seed, args.algorithm, args.export)

    root = tk.Tk()
    app = RRTApp(root, args.map, args.seed)
    app.run()
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
