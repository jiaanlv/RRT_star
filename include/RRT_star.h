#pragma once

#include "Node.h"
#include <functional>
#include <random>
#include <vector>

// 一会儿怕不是要用lambda
using CollisionChecker = std::function<bool(const Point&, const Point& )>;

class RRT_star
{
    public:
    struct Params
    {
        double step_size;            // 最大扩展步长
        double goal_sample_rate;     // 目标点采样概率
        double goal_tolerance;       // 到达目标的距离阈值
        int max_iter;                // 最大迭代次数
        double search_radius;        // 重布线邻域半径，若<=0则使用动态值
        Point start, goal;           // 起点与目标
        CollisionChecker is_free;    // 碰撞检测回调
    };

    explicit RRT_star(const Params& params);
    std::vector<std::vector<Point>> plan();  //返回所有找到的路径（按代价升序），失败返回空

    private:
    Params params_;
    std::vector<Node> tree_;         // 存储所有节点的列表

    // 随机数生成器
    std::mt19937 gen_;
    std::uniform_real_distribution<> dis_;       // [0,1]
    std::uniform_real_distribution<> dis_x_;     // 采样x范围
    std::uniform_real_distribution<> dis_y_;     // 采样y范围

    // 核心子函数
    Point sample();                                         // 随机采样
    int nearest(const Point& pt) const;                     // 找到最近节点索引
    Point steer(const Point& from, const Point& to) const;  // 向目标步进
    std::vector<int> near(const Point& pt) const;           // 邻域搜索
    int chooseParent(const Point& new_pos,
                     const std::vector<int>& near_ids) const; // 选择代价最小的父节点
    void rewire(int new_node_id, const std::vector<int>& near_ids); // 重布线优化
    void propagateCost(int node_id);                        // 递归更新子树代价
    std::vector<Point> extractPath(int goal_node_id) const; // 从终点回溯路径
};