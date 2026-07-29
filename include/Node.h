#pragma once

#include <Eigen/Dense>
#include <vector>


using Point = Eigen::Vector2d;  //起了个别名

struct Node
{
    Point position;  //节点位置
    int parent_id = -1;  //父节点索引，-1表示起点
    double cost = 0.0;  //累积路经高度
    std::vector<int> children;  //该节点的子节点索引列表，用于重布线和代价

    Node(const Point& pos, int parent = -1, double c = 0.0)
        :position(pos), parent_id(parent), cost(c) {}


};
