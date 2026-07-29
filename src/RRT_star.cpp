#include "RRT_star.h"
#include <algorithm>
#include <cmath>
#include <limits>

RRT_star::RRT_star(const Params& params)
        :params_(params), gen_(std::random_device{}()), dis_(0.0, 1.0)
{
    //调用时这里应该由地图定
    double min_x = std::min(params.start.x(), params.goal.x()) - 10.0;
    double max_x = std::max(params.start.x(), params.goal.x()) + 10.0;
    double min_y = std::min(params.start.y(), params.goal.y()) - 10.0;
    double max_y = std::max(params.start.y(), params.goal.y()) + 10.0;
    dis_x_ = std::uniform_real_distribution<>(min_x, max_x);
    dis_y_ = std::uniform_real_distribution<>(min_y, max_y);
}

Point RRT_star::sample() 
{
    if (dis_(gen_) < params_.goal_sample_rate) {
        return params_.goal;    // 目标偏向采样
    } else {
        return Point(dis_x_(gen_), dis_y_(gen_));
    }
}

//最近节点
int RRT_star::nearest(const Point& pt) const 
{
    int best_idx = 0;
    double min_dist = (tree_[0].position - pt).squaredNorm();
    for (size_t i = 1; i < tree_.size(); ++i) {
        double d = (tree_[i].position - pt).squaredNorm();
        if (d < min_dist) {
            min_dist = d;
            best_idx = i;
        }
    }
    return best_idx;
}

//扩展新节点，to是随机生成的，但新节点有目的性
Point RRT_star::steer(const Point& from, const Point& to) const 
{
    Point dir = to - from;          // 方向向量
    double dist = dir.norm();       // 两点间的欧氏距离
    if (dist <= params_.step_size) {
        return to;                  // 如果距离小于步长，直接返回目标点
    }
    // 距离大于步长：单位方向向量 × 步长，再叠加到 from 上
    return from + (dir / dist) * params_.step_size;
}

//邻域搜索
//这里用的是论文里说的那种，动态半径
std::vector<int> RRT_star::near(const Point& pt) const 
{
    double radius = params_.search_radius;
    if (radius <= 0.0) {
        // 动态邻域半径：r = γ·(log(N)/N)^(1/d)，γ=20，d=2
        //d指的是维度，γ可变20～30
        //类型转换
        double N = static_cast<double>(tree_.size());
        radius = 20.0 * std::pow(std::log(N + 1.0) / (N + 1.0), 0.5);
    }
    double r2 = radius * radius;
    std::vector<int> result;
    for (size_t i = 0; i < tree_.size(); ++i) {
        if ((tree_[i].position - pt).squaredNorm() <= r2) {
            result.push_back(i);
        }
    }
    return result;
}

//选最优父类，调整路径
// new_pos是由steer生成的
int RRT_star::chooseParent(const Point& new_pos,
                          const std::vector<int>& near_ids) const {
    int best_parent = -1;
    //初始化为double类型能表示的最大值
    double min_cost = std::numeric_limits<double>::max();
    for (int id : near_ids) {
        //是否连线有障碍
        if (!params_.is_free(tree_[id].position, new_pos))
            continue;
        double cost = tree_[id].cost + (tree_[id].position - new_pos).norm();
        if (cost < min_cost) {
            min_cost = cost;
            best_parent = id;
        }
    }
    return best_parent;
}

// 递归更新子树代价
void RRT_star::propagateCost(int node_id)
{
    for (int child_id : tree_[node_id].children) {
        tree_[child_id].cost = tree_[node_id].cost +
                               (tree_[node_id].position - tree_[child_id].position).norm();
        propagateCost(child_id);   // 递归更新所有后代
    }
}

//重布线优化
void RRT_star::rewire(int new_node_id, const std::vector<int>& near_ids)
{
    const Point& new_pos = tree_[new_node_id].position;
    for (int id : near_ids)
    {
        if (id == new_node_id) continue;
        if(!params_.is_free(new_pos, tree_[id].position))
            continue;
        double potential_cost = tree_[new_node_id].cost +
                                (new_pos - tree_[id].position).norm();
        //新节点路线比原来的代价小
        if(potential_cost < tree_[id].cost - 1e-9)
        {
            //移除当前节点的父节点id，换成new_pos
            int old_parent = tree_[id].parent_id;
            //如果不是根节点
            if(old_parent != -1)
            {
                auto& children = tree_[old_parent].children;
                children.erase
                (std::remove(children.begin(), children.end(), id), children.end());
            }
            tree_[id].parent_id = new_node_id;
            tree_[id].cost = potential_cost;
            tree_[new_node_id].children.push_back(id);

            //更新所有后代代价
            propagateCost(id);
        }
    }
}

//轨迹回滚
std::vector<Point> RRT_star::extractPath(int goal_node_id) const {
    std::vector<Point> path;
    int current = goal_node_id;
    while (current != -1) {
        path.push_back(tree_[current].position);
        current = tree_[current].parent_id; // 沿parent_id回溯
    }
    //顺序颠倒一下
    std::reverse(path.begin(), path.end());
    return path;
}

//一条的全流程
//注意：
/*
    第一次布线（为新节点选最优父节点）
    在 chooseParent() 中，遍历邻域节点，找一个能使 新节点到起点的总代价最小 的节点作为它的父节点
        布线对象：新节点自身

        目的：让新节点以当前最优的方式接入树中

    第二次布线（重布线已有节点）
    在 rewire() 中，遍历邻域中已有的其他节点，检查它们如果 改认新节点为父，代价是否比原来更小

        布线对象：树中已有的邻域节点

        目的：利用新节点的加入，改善已有树的结构，降低其他节点的代价


*/

std::vector<std::vector<Point>> RRT_star::plan()
{
    //初始化
    tree_.clear();
    tree_.emplace_back(params_.start, -1, 0.0);

    std::vector<int> goal_nodes;

    for (int iter = 0; iter < params_.max_iter; ++iter)
    {
        Point sample_pt = sample(); //随机采样
        int nearest_id = nearest(sample_pt);
        Point new_pos = steer(tree_[nearest_id].position, sample_pt);

        //碰撞检测
        if (!params_.is_free(tree_[nearest_id].position, new_pos))
            continue;
        std::vector<int> near_ids = near(new_pos);
        int best_parent = chooseParent(new_pos, near_ids);
        if (best_parent == -1)      // 邻域内无可连接的父节点
            continue;
        double new_cost = tree_[best_parent].cost +
                          (tree_[best_parent].position - new_pos).norm();

        //添加新节点new_pos
        tree_.emplace_back(new_pos, best_parent, new_cost);
        int new_node_id = static_cast<int>(tree_.size()) - 1;
        tree_[best_parent].children.push_back(new_node_id);
        
        //重布线
        rewire(new_node_id, near_ids);

        //检查是否到达目标区域，记录所有成功节点
        double dist_to_goal = (new_pos - params_.goal).norm();
        if (dist_to_goal <= params_.goal_tolerance &&
            params_.is_free(new_pos, params_.goal))
        {
            goal_nodes.push_back(new_node_id);
        }
    }

    //按代价升序排序，使输出从优到劣
    std::sort(goal_nodes.begin(), goal_nodes.end(),
              [&](int a, int b) {
                  return tree_[a].cost < tree_[b].cost;
              });

    //提取所有路径（末端已在 goal_tolerance 范围内，即到达目标）
    std::vector<std::vector<Point>> all_paths;
    for (int id : goal_nodes)
        all_paths.push_back(extractPath(id));

    //去重：相同路点序列只保留第一条（即代价最小的）
    auto path_equal = [](const std::vector<Point>& a,
                         const std::vector<Point>& b) -> bool {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if ((a[i] - b[i]).squaredNorm() > 1e-9) return false;
        return true;
    };
    std::vector<std::vector<Point>> unique_paths;
    for (auto& p : all_paths) {
        bool dup = false;
        for (auto& q : unique_paths)
            if (path_equal(p, q)) { dup = true; break; }
        if (!dup) unique_paths.push_back(std::move(p));
    }

    return unique_paths;
}