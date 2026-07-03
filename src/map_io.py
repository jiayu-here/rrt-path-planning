"""地图配置和路径导出模块。

这个文件把“数据格式”和“算法实现”分开：
- 地图用 JSON 写，便于用户改起点、终点、障碍物和参数；
- JSON 读进来后转成 MapConfig；
- MapConfig 再构造 RRTPlanner；
- 规划完成后，把路径导出成 CSV / JSON。

这样做的好处是：以后换地图不需要改 rrt.py，也不需要改 app.py。
"""

from __future__ import annotations

from dataclasses import dataclass
import csv
import json
from pathlib import Path
from typing import Any

from rrt import (
    CircleObstacle,
    Obstacle,
    Point,
    PolygonObstacle,
    RectangleObstacle,
    RRTPlanner,
    RRTResult,
)


@dataclass(frozen=True)
class MapConfig:
    """地图配置。

    这个对象是 JSON 地图文件进入程序后的结构化表示。把地图数据和算法代码分开后，
    只改 JSON 就能调整地图尺寸、起终点、障碍物和规划参数。
    """

    name: str
    width: float
    height: float
    start: Point
    goal: Point
    obstacles: list[Obstacle]
    planner: dict[str, float | int]


def load_map_config(path: str | Path) -> MapConfig:
    """从 JSON 文件读取地图配置。

    JSON 只是普通字典和列表，不适合直接传给算法。
    这里会把每个字段转换成明确类型，例如 Point、CircleObstacle、RectangleObstacle。
    """

    map_path = Path(path)
    # 明确使用 UTF-8，这样地图名称或注释字段里出现中文时不会受系统默认编码影响。
    with map_path.open("r", encoding="utf-8") as file:
        data = json.load(file)

    # obstacles 在 JSON 中是一个字典列表，需要逐个解析成对应的障碍物对象。
    obstacles = [parse_obstacle(item) for item in data.get("obstacles", [])]

    return MapConfig(
        name=str(data.get("name", map_path.stem)),
        width=float(data["width"]),
        height=float(data["height"]),
        start=parse_point(data["start"]),
        goal=parse_point(data["goal"]),
        obstacles=obstacles,
        planner=dict(data.get("planner", {})),
    )


def build_planner_from_map(
    config: MapConfig,
    *,
    algorithm: str = "rrt",
    seed: int | None = None,
    overrides: dict[str, float | int] | None = None,
) -> RRTPlanner:
    """用地图配置创建 RRTPlanner。

    overrides 用于命令行或测试临时覆盖参数，例如把 max_iterations 调小来测试无解地图。
    """

    # 先复制一份配置文件里的 planner 参数，避免修改 MapConfig 原始内容。
    planner_params = dict(config.planner)
    if overrides:
        # overrides 优先级更高，适合测试或命令行临时调参。
        planner_params.update(overrides)

    return RRTPlanner(
        config.width,
        config.height,
        config.start,
        config.goal,
        config.obstacles,
        algorithm=algorithm,  # type: ignore[arg-type]
        seed=seed,
        **planner_params,
    )


def parse_obstacle(data: dict[str, Any]) -> Obstacle:
    """把 JSON 里的障碍物字典转换成具体障碍物对象。"""

    obstacle_type = str(data["type"]).lower()

    if obstacle_type == "circle":
        # 圆形：需要圆心 x/y 和半径 radius。
        return CircleObstacle(float(data["x"]), float(data["y"]), float(data["radius"]))

    if obstacle_type == "rectangle":
        # 矩形：使用左上角 x/y，加 width/height 表示尺寸。
        return RectangleObstacle(
            float(data["x"]),
            float(data["y"]),
            float(data["width"]),
            float(data["height"]),
        )

    if obstacle_type == "polygon":
        # 多边形：points 是顶点列表，顶点顺时针或逆时针都可以。
        return PolygonObstacle(tuple(parse_point(point) for point in data["points"]))

    raise ValueError(f"unknown obstacle type: {obstacle_type}")


def parse_point(data: Any) -> Point:
    """把 [x, y] 这样的 JSON 坐标转换成算法内部使用的 Point。"""

    if len(data) != 2:
        raise ValueError("point must contain exactly two numbers")
    return (float(data[0]), float(data[1]))


def export_result_paths(
    result: RRTResult,
    output_dir: str | Path,
    stem: str,
    metadata: dict[str, Any],
) -> tuple[Path, Path]:
    """导出规划结果。

    CSV 文件只保存最终简化路径，便于 MATLAB、Excel 或其他程序读取。
    JSON 文件保存更多信息，包括原始路径、简化路径、迭代次数和地图/算法元数据。
    """

    if not result.success:
        # 失败结果没有可用路径，导出会误导使用者，所以这里直接拒绝。
        raise ValueError("cannot export a failed planning result")

    output_path = Path(output_dir)
    # outputs 目录不存在时自动创建，方便用户第一次运行就能直接导出。
    output_path.mkdir(parents=True, exist_ok=True)

    csv_path = output_path / f"{stem}.csv"
    json_path = output_path / f"{stem}.json"

    with csv_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        # CSV 只保留最终简化路径，列结构简单，适合 Excel / MATLAB / 其他程序读取。
        writer.writerow(["index", "x", "y"])
        for index, (x, y) in enumerate(result.simplified_path):
            writer.writerow([index, f"{x:.6f}", f"{y:.6f}"])

    # JSON 保存更完整的信息，方便后续复盘：用了什么算法、多少节点、原始路径是什么。
    payload = {
        "metadata": metadata,
        "algorithm": result.algorithm,
        "iterations": result.iterations,
        "tree_nodes": len(result.nodes),
        "raw_path": points_to_records(result.path),
        "simplified_path": points_to_records(result.simplified_path),
    }

    with json_path.open("w", encoding="utf-8") as file:
        json.dump(payload, file, ensure_ascii=False, indent=2)

    return csv_path, json_path


def points_to_records(path: list[Point]) -> list[dict[str, float | int]]:
    """把 [(x, y), ...] 转成 JSON 更友好的字典列表。"""

    return [
        {
            "index": index,
            "x": round(point[0], 6),
            "y": round(point[1], 6),
        }
        for index, point in enumerate(path)
    ]
