#include "RRT_star.h"
#include <iostream>

// 用户自定义碰撞检测（示例：完全无障碍）
bool isCollisionFree(const Point& a, const Point& b) {
    // 在此添加真实障碍物判断逻辑，例如线段与多边形相交测试
    return true;
}

int main() {
    RRT_star::Params params;
    params.start = Point(0.0, 0.0);
    params.goal  = Point(10.0, 10.0);
    params.step_size = 0.5;
    params.goal_sample_rate = 0.1;        // 10%概率直接向目标生长
    params.goal_tolerance = 0.5;
    params.max_iter = 5000;
    params.search_radius = 0.0;           // 0表示使用动态半径
    params.is_free = isCollisionFree;

    RRT_star rrt(params);
    auto all_paths = rrt.plan();

    if (all_paths.empty()) {
        std::cout << "No path found.\n";
    } else {
        std::cout << all_paths.size() << " path(s) found:\n";
        for (size_t i = 0; i < all_paths.size(); ++i) {
            std::cout << "\n--- Path " << (i + 1) << " (" << all_paths[i].size() << " waypoints) ---\n";
            for (const auto& p : all_paths[i]) {
                std::cout << "(" << p.x() << ", " << p.y() << ")\n";
            }
        }
    }
    return 0;
}