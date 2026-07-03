"""RRT / RRT* 核心算法模块。

这个文件只负责路径规划本身，不负责界面、不负责读写地图文件。

坐标约定：
- 地图左上角是 (0, 0)；
- x 轴向右增大；
- y 轴向下增大；
- 这和 Tkinter 画布坐标一致，所以算法结果可以直接拿去画图。

RRT 基本思想：
1. 从起点建立一棵树；
2. 每轮随机采样一个点；
3. 找树上离采样点最近的节点；
4. 从最近节点朝采样点扩展一步；
5. 如果新边不撞障碍物，就把新节点加入树；
6. 新节点能接近并连上终点时，就沿 parent 指针回溯出路径。

RRT* 在 RRT 基础上多做两件事：
1. 给新节点选择附近节点中“从起点走过来总代价更小”的父节点；
2. 如果附近旧节点经过新节点会更短，就把旧节点重连到新节点下面。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Iterable, Literal


Point = tuple[float, float]
Algorithm = Literal["rrt", "rrt_star"]
# 浮点数比较不能直接用 ==。EPSILON 是一个很小的容差，用在线段相交等几何判断里。
EPSILON = 1e-9


@dataclass(frozen=True)
class CircleObstacle:
    """圆形障碍物。

    RRT 在扩展一条新边时，只需要判断“点是否在障碍物内”和“线段是否穿过障碍物”。
    圆形障碍物的判断最简单：点到圆心的距离小于半径就碰撞；线段到圆心的距离
    小于半径就说明这条边会擦到或穿过圆。
    """

    x: float
    y: float
    radius: float

    def contains(self, point: Point, clearance: float = 0.0) -> bool:
        # clearance 表示额外安全距离。这里用 robot_radius 传入，相当于把障碍物膨胀一圈，
        # 这样规划出的路径会给机器人自身半径留出空间。
        return distance((self.x, self.y), point) <= self.radius + clearance

    def intersects_segment(self, a: Point, b: Point, clearance: float = 0.0) -> bool:
        # 线段和圆是否碰撞，可以转化为“圆心到线段的最短距离是否小于膨胀后的半径”。
        return distance_point_to_segment((self.x, self.y), a, b) <= self.radius + clearance


@dataclass(frozen=True)
class RectangleObstacle:
    """轴对齐矩形障碍物。

    x、y 表示左上角坐标，width、height 表示宽高。这里不支持旋转矩形，
    是为了让地图配置和碰撞检测保持清晰，适合教学演示。
    """

    x: float
    y: float
    width: float
    height: float

    def contains(self, point: Point, clearance: float = 0.0) -> bool:
        # 对矩形做安全膨胀时，只要把四条边分别向外扩 clearance 即可。
        left, top, right, bottom = self.bounds(clearance)
        return left <= point[0] <= right and top <= point[1] <= bottom

    def intersects_segment(self, a: Point, b: Point, clearance: float = 0.0) -> bool:
        # 如果线段端点已经在膨胀矩形内，肯定碰撞；否则再判断线段是否穿过矩形四条边。
        if self.contains(a, clearance) or self.contains(b, clearance):
            return True

        vertices = self.vertices(clearance)
        edges = zip(vertices, vertices[1:] + vertices[:1])
        return any(segments_intersect(a, b, edge_start, edge_end) for edge_start, edge_end in edges)

    def bounds(self, clearance: float = 0.0) -> tuple[float, float, float, float]:
        # 返回矩形四条边的位置。clearance > 0 时返回膨胀后的矩形边界。
        return (
            self.x - clearance,
            self.y - clearance,
            self.x + self.width + clearance,
            self.y + self.height + clearance,
        )

    def vertices(self, clearance: float = 0.0) -> list[Point]:
        # 按顺时针返回矩形四个顶点，后续用这些顶点组成四条边。
        left, top, right, bottom = self.bounds(clearance)
        return [(left, top), (right, top), (right, bottom), (left, bottom)]


@dataclass(frozen=True)
class PolygonObstacle:
    """多边形障碍物。

    points 按顺时针或逆时针给出顶点即可。碰撞检测分三层：
    1. 点是否在多边形内部；
    2. 线段是否和多边形任意边相交；
    3. 考虑机器人半径时，线段到多边形边的距离是否小于安全距离。
    """

    points: tuple[Point, ...]

    def __post_init__(self) -> None:
        # 多边形至少需要 3 个点。少于 3 个点无法围成封闭区域。
        if len(self.points) < 3:
            raise ValueError("polygon obstacle needs at least three points")

        # 把输入点统一转成 float 元组，避免 JSON 里读出的 list 在后续比较时造成不一致。
        normalized = tuple((float(x), float(y)) for x, y in self.points)
        object.__setattr__(self, "points", normalized)

    def contains(self, point: Point, clearance: float = 0.0) -> bool:
        # 先判断点是否在多边形内部；如果已经在内部，不需要再检查边界距离。
        if point_in_polygon(point, self.points):
            return True

        # clearance > 0 时，多边形边界附近也视为不可通行，用来给机器人半径留余量。
        if clearance <= 0:
            return False

        return any(
            distance_point_to_segment(point, edge_start, edge_end) <= clearance
            for edge_start, edge_end in polygon_edges(self.points)
        )

    def intersects_segment(self, a: Point, b: Point, clearance: float = 0.0) -> bool:
        # 线段端点只要有一个落在障碍物内部，就说明这条边不可用。
        if self.contains(a, clearance) or self.contains(b, clearance):
            return True

        for edge_start, edge_end in polygon_edges(self.points):
            # 路径线段直接穿过多边形边界，属于碰撞。
            if segments_intersect(a, b, edge_start, edge_end):
                return True
            # 即使没有真正相交，如果离多边形边界太近，也会因为机器人半径而不安全。
            if clearance > 0 and distance_segment_to_segment(a, b, edge_start, edge_end) <= clearance:
                return True

        return False


Obstacle = CircleObstacle | RectangleObstacle | PolygonObstacle


@dataclass(frozen=True)
class Node:
    """RRT 树节点。

    point 是当前节点坐标；parent 是父节点在 nodes 列表中的下标；
    cost 是从起点沿树走到当前节点的累计路径长度。基础 RRT 只需要 parent，
    RRT* 还需要 cost 来比较“换一个父节点后路径是否更短”。
    """

    point: Point
    parent: int | None
    cost: float = 0.0


@dataclass(frozen=True)
class RRTResult:
    """规划结果。

    nodes 保存整棵随机树，path 是从树上回溯得到的原始路径，
    simplified_path 是去掉多余中间点后的路径。iterations 是实际迭代次数：
    基础 RRT 找到第一条路就返回，RRT* 会继续迭代以优化路径。
    """

    success: bool
    nodes: list[Node]
    path: list[Point]
    simplified_path: list[Point]
    iterations: int
    algorithm: str


class RRTPlanner:
    """二维 RRT / RRT* 路径规划器。

    基础 RRT 的目标是尽快找到一条可行路径；RRT* 在找到路径后继续优化，
    通过“选择更好的父节点”和“重连附近节点”来逐步降低路径长度。
    """

    def __init__(
        self,
        width: float,
        height: float,
        start: Point,
        goal: Point,
        obstacles: Iterable[Obstacle],
        *,
        step_size: float = 20.0,
        goal_radius: float = 18.0,
        goal_sample_rate: float = 0.12,
        max_iterations: int = 3000,
        robot_radius: float = 3.0,
        rewire_radius: float = 70.0,
        algorithm: Algorithm = "rrt",
        seed: int | None = None,
    ) -> None:
        if algorithm not in ("rrt", "rrt_star"):
            raise ValueError("algorithm must be 'rrt' or 'rrt_star'")

        # width / height 定义二维搜索空间的边界。
        self.width = float(width)
        self.height = float(height)

        # start / goal 是规划问题的起点和终点。
        self.start = start
        self.goal = goal

        # obstacles 是障碍物列表，可以混合圆形、矩形、多边形。
        self.obstacles = list(obstacles)

        # step_size 控制树每次最多长多远。太小会慢，太大容易跨过窄通道细节。
        self.step_size = float(step_size)

        # goal_radius 是“到终点附近”的判定半径。新节点进入这个半径后会尝试直连终点。
        self.goal_radius = float(goal_radius)

        # goal_sample_rate 是直接采样终点的概率。它让随机树偶尔主动朝终点靠近。
        self.goal_sample_rate = float(goal_sample_rate)

        # max_iterations 是最大搜索次数，防止无解地图无限运行。
        self.max_iterations = int(max_iterations)

        # robot_radius 会作为 clearance 传给障碍物，相当于把障碍物向外膨胀。
        self.robot_radius = float(robot_radius)

        # rewire_radius 只用于 RRT*，表示新节点附近多大范围内的节点参与优化重连。
        self.rewire_radius = float(rewire_radius)
        self.algorithm = algorithm

        # 使用独立 random.Random，避免影响 Python 全局随机状态，也方便用 seed 复现实验。
        self.random = random.Random(seed)

        # 起点和终点必须先检查，否则后面的搜索会在一个无效问题上浪费时间。
        self._validate_point("start", start)
        self._validate_point("goal", goal)

    def plan(self) -> RRTResult:
        """执行路径规划。

        基础 RRT：一旦新节点可以连接终点，就立即返回。
        RRT*：记录可行终点，但继续生长到 max_iterations，让树有机会重连并优化路径。
        """

        nodes = [Node(self.start, None, 0.0)]
        # children 只服务于 RRT* 的重连优化。某个节点换父节点后，用 children 可以只刷新
        # 它自己的子树成本，而不用每次都扫描整棵树。
        children: list[set[int]] = [set()]
        goal_indices: list[int] = []

        for iteration in range(1, self.max_iterations + 1):
            # 第一步：采样。
            # 大多数时候在地图范围内随机取点；少数时候直接取终点。
            # 直接采样终点能提高找到路径的概率，但比例太高会降低对复杂空间的探索。
            sample = self._sample()

            # 第二步：找最近节点。
            # RRT 的树不是网格，不知道该往哪里走，所以总是从“离采样点最近”的已有节点扩展。
            nearest_index = self._nearest_node_index(nodes, sample)

            # 第三步：扩展一步。
            # 这里不会直接把采样点加入树，而是从最近节点朝采样点走 step_size 的距离。
            # 这样树会逐段生长，碰撞检测也更稳定。
            new_point = self._steer(nodes[nearest_index].point, sample)

            # 新边必须整段无碰撞，否则这个采样点对当前树没有贡献。
            if not self._segment_is_free(nodes[nearest_index].point, new_point):
                continue

            # 第四步：选择父节点。
            # 基础 RRT 使用 nearest_index 作为父节点。
            # RRT* 会额外检查附近节点，选择让累计路径长度最短的父节点。
            near_indices = self._near_node_indices(nodes, new_point) if self.algorithm == "rrt_star" else []
            parent_index = self._choose_parent(nodes, nearest_index, new_point, near_indices)
            new_cost = nodes[parent_index].cost + distance(nodes[parent_index].point, new_point)

            # 第五步：把新节点加入树。
            # parent 保存父节点下标，所以最终可以从终点一路回溯到起点。
            nodes.append(Node(new_point, parent_index, new_cost))
            children.append(set())
            new_index = len(nodes) - 1
            children[parent_index].add(new_index)

            if self.algorithm == "rrt_star":
                # 第六步：RRT* 优化。
                # 新节点加入后，附近旧节点可能经过它会更短，所以尝试把旧节点重连到新节点。
                self._rewire(nodes, children, new_index, near_indices)

            if distance(new_point, self.goal) <= self.goal_radius and self._segment_is_free(new_point, self.goal):
                # 第七步：尝试连接终点。
                # 只有新节点离终点足够近，并且直连终点无碰撞时，才把终点作为树节点加入。
                goal_cost = nodes[new_index].cost + distance(new_point, self.goal)
                nodes.append(Node(self.goal, new_index, goal_cost))
                children.append(set())
                goal_indices.append(len(nodes) - 1)
                children[new_index].add(goal_indices[-1])

                if self.algorithm == "rrt":
                    # 基础 RRT 追求尽快找到第一条可行路径，所以成功后立即返回。
                    path = self._build_path(nodes, goal_indices[-1])
                    return self._success_result(nodes, path, iteration)

        if goal_indices:
            # RRT* 可能产生多个终点连接，最终选择累计 cost 最短的那个。
            best_goal_index = min(goal_indices, key=lambda index: nodes[index].cost)
            path = self._build_path(nodes, best_goal_index)
            return self._success_result(nodes, path, self.max_iterations)

        return RRTResult(False, nodes, [], [], self.max_iterations, self.algorithm)

    def simplify_path(self, path: list[Point]) -> list[Point]:
        """用可直连的长线段替换多段折线。

        RRT 和 RRT* 生成的是树上的离散节点序列，通常会有很多折点。
        简化逻辑从当前点开始，尽量寻找后面最远且可无碰撞直连的点，
        能直连就跳过去，从而减少中间节点。
        """

        if len(path) <= 2:
            return path[:]

        simplified = [path[0]]
        index = 0

        while index < len(path) - 1:
            next_index = len(path) - 1
            while next_index > index + 1:
                if self._segment_is_free(path[index], path[next_index]):
                    break
                next_index -= 1

            simplified.append(path[next_index])
            index = next_index

        return simplified

    def path_length(self, path: list[Point]) -> float:
        # 路径长度就是相邻路径点之间的欧氏距离总和。
        return sum(distance(a, b) for a, b in zip(path, path[1:]))

    def segment_is_free(self, a: Point, b: Point) -> bool:
        # 对外暴露的检查接口，测试和路径简化都会用到。
        return self._segment_is_free(a, b)

    def _success_result(self, nodes: list[Node], path: list[Point], iterations: int) -> RRTResult:
        # 成功结果统一在这里创建，避免 RRT 和 RRT* 两条分支重复组装字段。
        return RRTResult(
            success=True,
            nodes=nodes,
            path=path,
            simplified_path=self.simplify_path(path),
            iterations=iterations,
            algorithm=self.algorithm,
        )

    def _validate_point(self, name: str, point: Point) -> None:
        # 起点或终点非法时直接抛错。这样调用者能立刻知道地图配置本身有问题。
        if not self._point_is_in_bounds(point):
            raise ValueError(f"{name} point is outside the map")
        if not self._point_is_free(point):
            raise ValueError(f"{name} point is inside an obstacle")

    def _sample(self) -> Point:
        # goal_sample_rate 让采样偶尔直接落在终点上，避免随机树长期在无关区域扩散。
        if self.random.random() < self.goal_sample_rate:
            return self.goal
        return (self.random.uniform(0, self.width), self.random.uniform(0, self.height))

    def _nearest_node_index(self, nodes: list[Node], point: Point) -> int:
        # 这里用线性扫描，代码最直观。节点量很大时可以换成 KD-Tree。
        return min(range(len(nodes)), key=lambda index: squared_distance(nodes[index].point, point))

    def _near_node_indices(self, nodes: list[Node], point: Point) -> list[int]:
        # RRT* 优化只关心新节点附近的一小圈节点。半径越大，优化更充分，但计算更慢。
        # 这里比较平方距离，避免每个节点都调用 sqrt，提高一点效率。
        radius_squared = self.rewire_radius * self.rewire_radius
        return [
            index
            for index, node in enumerate(nodes)
            if squared_distance(node.point, point) <= radius_squared
        ]

    def _choose_parent(
        self,
        nodes: list[Node],
        nearest_index: int,
        new_point: Point,
        near_indices: list[int],
    ) -> int:
        # 基础 RRT 总是接到最近节点。RRT* 会在附近节点中挑一个累计路径最短的父节点。
        best_parent = nearest_index
        best_cost = nodes[nearest_index].cost + distance(nodes[nearest_index].point, new_point)

        for near_index in near_indices:
            near_node = nodes[near_index]
            # 候选父节点必须能无碰撞连到新节点，否则路径虽然短但不可走。
            if not self._segment_is_free(near_node.point, new_point):
                continue

            candidate_cost = near_node.cost + distance(near_node.point, new_point)
            # cost 越小，表示从起点沿树走到 new_point 的路径越短。
            if candidate_cost < best_cost:
                best_parent = near_index
                best_cost = candidate_cost

        return best_parent

    def _rewire(
        self,
        nodes: list[Node],
        children: list[set[int]],
        new_index: int,
        near_indices: list[int],
    ) -> None:
        """RRT* 重连附近节点。

        如果“起点 -> 新节点 -> 附近节点”的路径比附近节点原来的路径更短，
        且新节点到附近节点之间无碰撞，就把附近节点的父节点改成新节点。
        """

        new_node = nodes[new_index]

        for near_index in near_indices:
            # 新节点原来的父节点已经连过了，不需要再重连一次。
            if near_index == new_node.parent:
                continue
            # 如果 near_index 是 new_index 的祖先，把祖先挂到子节点下面会形成环，必须跳过。
            if self._is_ancestor(nodes, near_index, new_index):
                continue

            near_node = nodes[near_index]
            # 重连后的新边仍然必须无碰撞。
            if not self._segment_is_free(new_node.point, near_node.point):
                continue

            candidate_cost = new_node.cost + distance(new_node.point, near_node.point)
            if candidate_cost + EPSILON < near_node.cost:
                # 从旧父节点的 children 集合里移除，再挂到新节点下面。
                if near_node.parent is not None:
                    children[near_node.parent].discard(near_index)
                children[new_index].add(near_index)
                nodes[near_index] = Node(near_node.point, new_index, candidate_cost)
                self._update_descendant_costs(nodes, children, near_index)

    def _update_descendant_costs(
        self,
        nodes: list[Node],
        children: list[set[int]],
        parent_index: int,
    ) -> None:
        # 某个节点被重连后，只有它的子孙节点 cost 会变化；用 children 精准遍历这棵子树。
        for child_index in list(children[parent_index]):
            child = nodes[child_index]
            parent = nodes[parent_index]
            new_cost = parent.cost + distance(parent.point, child.point)
            nodes[child_index] = Node(child.point, parent_index, new_cost)
            self._update_descendant_costs(nodes, children, child_index)

    def _is_ancestor(self, nodes: list[Node], possible_ancestor: int, child_index: int) -> bool:
        # 防止把祖先节点重连到子节点下面，否则树会变成环，路径回溯会死循环。
        current = nodes[child_index].parent
        while current is not None:
            if current == possible_ancestor:
                return True
            current = nodes[current].parent
        return False

    def _steer(self, origin: Point, target: Point) -> Point:
        # 从 origin 朝 target 走一步，最大长度为 step_size。
        dx = target[0] - origin[0]
        dy = target[1] - origin[1]
        length = math.hypot(dx, dy)

        if length <= self.step_size:
            next_point = target
        else:
            scale = self.step_size / length
            next_point = (origin[0] + dx * scale, origin[1] + dy * scale)

        # 采样点可能在地图边界附近，保险起见把新点限制在画布范围内。
        x = min(max(next_point[0], 0.0), self.width)
        y = min(max(next_point[1], 0.0), self.height)
        return (x, y)

    def _segment_is_free(self, a: Point, b: Point) -> bool:
        # 一条边可用需要同时满足：
        # 1. 两个端点都在地图范围内；
        # 2. 两个端点都不在障碍物安全区内；
        # 3. 整条线段不穿过任何障碍物安全区。
        if not self._point_is_in_bounds(a) or not self._point_is_in_bounds(b):
            return False
        if not self._point_is_free(a) or not self._point_is_free(b):
            return False
        return all(
            not obstacle.intersects_segment(a, b, self.robot_radius)
            for obstacle in self.obstacles
        )

    def _point_is_in_bounds(self, point: Point) -> bool:
        # 地图边界是闭区间，所以刚好落在边界上的点也算合法。
        return 0.0 <= point[0] <= self.width and 0.0 <= point[1] <= self.height

    def _point_is_free(self, point: Point) -> bool:
        # 只要点被任意一个障碍物包含，就不是自由空间。
        return all(not obstacle.contains(point, self.robot_radius) for obstacle in self.obstacles)

    def _build_path(self, nodes: list[Node], index: int) -> list[Point]:
        # index 通常是终点节点下标。沿 parent 一直往上走，会得到：
        # goal -> ... -> start。最后反转成 start -> ... -> goal。
        path: list[Point] = []
        visited: set[int] = set()

        while index is not None:
            if index in visited:
                raise RuntimeError("RRT tree contains a cycle")
            visited.add(index)

            path.append(nodes[index].point)
            index = nodes[index].parent

        path.reverse()
        return path


def distance(a: Point, b: Point) -> float:
    # math.hypot(dx, dy) 等价于 sqrt(dx*dx + dy*dy)，数值稳定且可读性好。
    return math.hypot(a[0] - b[0], a[1] - b[1])


def squared_distance(a: Point, b: Point) -> float:
    # 最近节点搜索只需要比较距离大小，不需要真实距离，所以用平方距离省掉 sqrt。
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def distance_point_to_segment(point: Point, a: Point, b: Point) -> float:
    # 点到线段距离：先求点在线段所在直线上的投影比例，再把比例夹到 [0, 1]。
    ax, ay = a
    bx, by = b
    px, py = point
    dx = bx - ax
    dy = by - ay

    if dx == 0 and dy == 0:
        return distance(point, a)

    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = min(1.0, max(0.0, t))
    closest = (ax + t * dx, ay + t * dy)
    return distance(point, closest)


def distance_segment_to_segment(a: Point, b: Point, c: Point, d: Point) -> float:
    # 两条线段如果相交，距离就是 0；否则最短距离一定出现在某个端点到另一条线段之间。
    if segments_intersect(a, b, c, d):
        return 0.0

    return min(
        distance_point_to_segment(a, c, d),
        distance_point_to_segment(b, c, d),
        distance_point_to_segment(c, a, b),
        distance_point_to_segment(d, a, b),
    )


def polygon_edges(points: tuple[Point, ...]) -> list[tuple[Point, Point]]:
    # 把顶点列表变成边列表，例如 [p0, p1, p2] -> [(p0,p1), (p1,p2), (p2,p0)]。
    return list(zip(points, points[1:] + points[:1]))


def point_in_polygon(point: Point, polygon: tuple[Point, ...]) -> bool:
    # 射线法：从 point 向右发出一条射线，穿过多边形边界奇数次则在内部。
    x, y = point
    inside = False

    for a, b in polygon_edges(polygon):
        if point_on_segment(point, a, b):
            return True

        ax, ay = a
        bx, by = b
        # 只有边的两个端点分别在射线上下两侧时，这条边才可能被射线穿过。
        crosses_y = (ay > y) != (by > y)
        if not crosses_y:
            continue

        # 求出这条边和水平射线 y = point.y 的交点 x 坐标。
        intersection_x = (bx - ax) * (y - ay) / (by - ay) + ax
        if x < intersection_x:
            inside = not inside

    return inside


def segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    # 用叉积判断两条线段是否跨立。
    # ab_c 表示点 c 在有向线段 a->b 的哪一侧，正负号不同表示分居两侧。
    ab_c = cross(a, b, c)
    ab_d = cross(a, b, d)
    cd_a = cross(c, d, a)
    cd_b = cross(c, d, b)

    if opposite_signs(ab_c, ab_d) and opposite_signs(cd_a, cd_b):
        return True

    # 处理共线或端点刚好接触的情况。没有这部分，贴边碰撞会被漏掉。
    return (
        abs(ab_c) <= EPSILON and point_on_segment(c, a, b)
        or abs(ab_d) <= EPSILON and point_on_segment(d, a, b)
        or abs(cd_a) <= EPSILON and point_on_segment(a, c, d)
        or abs(cd_b) <= EPSILON and point_on_segment(b, c, d)
    )


def cross(a: Point, b: Point, c: Point) -> float:
    # 二维叉积：(b - a) x (c - a)。结果正负表示 c 在 a->b 的左侧还是右侧。
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def opposite_signs(a: float, b: float) -> bool:
    # 判断两个数是否一正一负，并用 EPSILON 避免浮点误差造成误判。
    return (a > EPSILON and b < -EPSILON) or (a < -EPSILON and b > EPSILON)


def point_on_segment(point: Point, a: Point, b: Point) -> bool:
    # 点在线段上需要同时满足：在端点包围盒内，并且与线段共线。
    return (
        min(a[0], b[0]) - EPSILON <= point[0] <= max(a[0], b[0]) + EPSILON
        and min(a[1], b[1]) - EPSILON <= point[1] <= max(a[1], b[1]) + EPSILON
        and abs(cross(a, b, point)) <= EPSILON
    )
