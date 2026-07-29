# RRT\* — 多路径运动规划

C++17 实现的 RRT\*（Rapidly-exploring Random Tree Star）路径规划算法，支持多路径输出。

## 特性

- **标准 RRT\* 优化**：chooseParent + rewire 两步布线，渐进最优
- **多路径输出**：一次运行返回所有找到的路径，按代价升序排列（自动去重）
- **目标偏向采样**：可配置的目标点采样概率
- **动态邻域半径**：未指定 `search_radius` 时自动使用 $\gamma \cdot (\log N / N)^{1/d}$ 公式
- **碰撞检测回调**：通过 `std::function` 注入自定义障碍物判断逻辑
- **模板无关**：仅依赖 Eigen3，不绑定任何地图格式

## 依赖

- **C++17**（GCC ≥ 8 / Clang ≥ 7 / MSVC ≥ 2019）
- **CMake** ≥ 3.10
- **Eigen3**（线性代数库）

```bash
# Ubuntu / Debian
sudo apt install cmake libeigen3-dev

# Arch Linux
sudo pacman -S cmake eigen

# macOS (Homebrew)
brew install cmake eigen
```

## 构建

```bash
cd RRT*
mkdir build && cd build
cmake ..
make -j$(nproc)
```

## 使用

```cpp
#include "RRT_star.h"

// 1. 定义碰撞检测函数
bool isCollisionFree(const Point& a, const Point& b) {
    // 在此添加障碍物判断逻辑
    return true;  // 无障碍
}

// 2. 配置参数
RRT_star::Params params;
params.start             = Point(0.0, 0.0);
params.goal              = Point(10.0, 10.0);
params.step_size         = 0.5;    // 最大扩展步长
params.goal_sample_rate  = 0.1;    // 10% 概率直接向目标生长
params.goal_tolerance    = 0.5;    // 到达目标的距离阈值
params.max_iter          = 5000;   // 最大迭代次数
params.search_radius     = 0.0;    // 0 表示使用动态邻域半径
params.is_free           = isCollisionFree;

// 3. 规划
RRT_star rrt(params);
auto all_paths = rrt.plan();

// 4. 使用结果
for (const auto& path : all_paths) {
    for (const auto& p : path) {
        std::cout << "(" << p.x() << ", " << p.y() << ")\n";
    }
}
```

## 参数说明

| 参数 | 类型 | 说明 |
|------|------|------|
| `start` | `Point` | 起点坐标 |
| `goal` | `Point` | 终点坐标 |
| `step_size` | `double` | 每次扩展的最大步长 |
| `goal_sample_rate` | `double` | 目标偏向采样概率 (0~1) |
| `goal_tolerance` | `double` | 判定到达目标的距离阈值 |
| `max_iter` | `int` | 最大迭代次数 |
| `search_radius` | `double` | 重布线邻域半径，≤0 时使用动态值 |
| `is_free` | `CollisionChecker` | 碰撞检测回调 `bool(Point, Point)` |

## 目录结构

```
RRT*/
├── CMakeLists.txt          # CMake 构建配置
├── include/
│   ├── Node.h              # 树节点定义
│   └── RRT_star.h          # RRT* 算法接口
└── src/
    ├── main.cpp            # 主程序入口
    └── RRT_star.cpp        # 算法核心实现
```

## 算法说明

1. **采样** — 以 `goal_sample_rate` 概率直接采样目标点，否则在空间中随机采样
2. **最近邻** — 在树中找到距离采样点最近的节点
3. **扩展** — 从最近节点向采样点方向步进 `step_size`
4. **选父节点** — 在邻域中选择使新节点代价最小的父节点
5. **重布线** — 遍历邻域旧节点，若通过新节点可达且代价更小则重连
6. **代价传播** — 递归更新重连节点的所有后代代价
7. **路径提取** — 迭代结束后回溯所有到达目标区域的路径，去重并按代价升序输出
