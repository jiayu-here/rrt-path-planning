from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest


PROJECT_DIR = Path(__file__).resolve().parents[1]
SRC_DIR = PROJECT_DIR / "src"
MAPS_DIR = PROJECT_DIR / "maps"
sys.path.insert(0, str(SRC_DIR))
sys.path.insert(0, str(PROJECT_DIR))

from app import build_planner, result_metadata
from map_io import build_planner_from_map, export_result_paths, load_map_config
from rrt import CircleObstacle, PolygonObstacle, RectangleObstacle, RRTPlanner


class RRTPlannerTest(unittest.TestCase):
    def test_rrt_finds_collision_free_path_on_default_map(self) -> None:
        # 基础 RRT 的最低要求：能在默认地图里找到一条从起点到终点的无碰撞路径。
        planner = build_planner(seed=7, algorithm="rrt")
        result = planner.plan()

        self.assertTrue(result.success)
        self.assertEqual(result.path[0], planner.start)
        self.assertEqual(result.path[-1], planner.goal)

        for a, b in zip(result.simplified_path, result.simplified_path[1:]):
            self.assertTrue(planner.segment_is_free(a, b))

    def test_rrt_star_finds_collision_free_path_on_default_map(self) -> None:
        # RRT* 会继续优化到 max_iterations，因此这里主要验证它也能稳定输出安全路径。
        planner = build_planner(seed=7, algorithm="rrt_star")
        result = planner.plan()

        self.assertTrue(result.success)
        self.assertEqual(result.algorithm, "rrt_star")
        self.assertEqual(result.simplified_path[0], planner.start)
        self.assertEqual(result.simplified_path[-1], planner.goal)

        for a, b in zip(result.simplified_path, result.simplified_path[1:]):
            self.assertTrue(planner.segment_is_free(a, b))

    def test_path_simplification_preserves_endpoints_and_shortens_path(self) -> None:
        # 路径简化只允许删掉多余中间点，不能改起点终点，也不能让路径变长。
        planner = build_planner(seed=7, algorithm="rrt")
        result = planner.plan()

        self.assertTrue(result.success)
        self.assertEqual(result.simplified_path[0], planner.start)
        self.assertEqual(result.simplified_path[-1], planner.goal)
        self.assertLessEqual(planner.path_length(result.simplified_path), planner.path_length(result.path))

    def test_map_loader_supports_circle_rectangle_and_polygon(self) -> None:
        # 默认地图故意混合三类障碍物，用来验证 JSON 配置能覆盖常见地图元素。
        config = load_map_config(MAPS_DIR / "default.json")

        self.assertTrue(any(isinstance(obstacle, CircleObstacle) for obstacle in config.obstacles))
        self.assertTrue(any(isinstance(obstacle, RectangleObstacle) for obstacle in config.obstacles))
        self.assertTrue(any(isinstance(obstacle, PolygonObstacle) for obstacle in config.obstacles))

    def test_narrow_passage_map_has_a_solution(self) -> None:
        # 窄通道地图比默认地图更难，能检查采样和碰撞检测是否能处理狭小可通行区域。
        config = load_map_config(MAPS_DIR / "narrow_passage.json")
        planner = build_planner_from_map(config, algorithm="rrt", seed=11)
        result = planner.plan()

        self.assertTrue(result.success)
        for a, b in zip(result.simplified_path, result.simplified_path[1:]):
            self.assertTrue(planner.segment_is_free(a, b))

    def test_blocked_wall_map_has_no_solution(self) -> None:
        # 这张地图用一整堵墙把起点和终点隔开，用来验证无解时不会伪造路径。
        config = load_map_config(MAPS_DIR / "blocked_wall.json")
        planner = build_planner_from_map(config, algorithm="rrt", seed=3)
        result = planner.plan()

        self.assertFalse(result.success)
        self.assertEqual(result.path, [])

    def test_export_path_files(self) -> None:
        # 导出功能要同时生成 CSV 和 JSON；CSV 方便表格工具读，JSON 保存完整元数据。
        config = load_map_config(MAPS_DIR / "default.json")
        planner = build_planner_from_map(config, algorithm="rrt", seed=7)
        result = planner.plan()
        self.assertTrue(result.success)

        with tempfile.TemporaryDirectory() as temp_dir:
            csv_path, json_path = export_result_paths(
                result,
                temp_dir,
                "path_test",
                result_metadata(config, planner, result, seed=7),
            )

            self.assertTrue(csv_path.exists())
            self.assertTrue(json_path.exists())
            self.assertIn("index,x,y", csv_path.read_text(encoding="utf-8").splitlines()[0])

            payload = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(payload["algorithm"], "rrt")
            self.assertGreaterEqual(len(payload["simplified_path"]), 2)

    def test_invalid_start_inside_obstacle_is_rejected(self) -> None:
        # 起点落在障碍物安全范围内时，问题本身无效，规划器应该立刻报错。
        with self.assertRaises(ValueError):
            RRTPlanner(
                100,
                100,
                (50, 50),
                (90, 90),
                [CircleObstacle(50, 50, 10)],
                robot_radius=2,
            )


if __name__ == "__main__":
    unittest.main()
