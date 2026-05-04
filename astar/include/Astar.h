#ifndef ASTAR_H
#define ASTAR_H

#include <iostream>
#include <opencv2/opencv.hpp>
#include <cmath>
#include <nav_msgs/OccupancyGrid.h>
#include <tf/tf.h>
#include <vector>
#include <queue>
#include <algorithm>

using namespace std;
using namespace cv;



struct MapParamNode{
    Point StartPoint, TargetPoint;
    Mat Rotation;
    Mat Translation;
    double resolution ;
    int height;
    int width;
    int x;
    int y;

};

struct AstarNode{
    Point pos;
    double g;
    double h;
    double f;
    AstarNode* parent;

    AstarNode(Point _pos, double _g, double _h, AstarNode* _p = nullptr):
        pos(_pos), g(_g), h(_h), f(_h + _g), parent(_p) {}

        bool operator>(const AstarNode& other) const {
            return f > other.f;    
        }
};

// 定义比较器，让 priority_queue 存放节点指针时依然能按 f 值排序
struct CompareNode {
    bool operator()(const AstarNode* a, const AstarNode* b) const {
        return a->f > b->f; // f 值最小的节点在队列最顶部
    }
};

class AstarPlanner {
    public:
    AstarPlanner(const Mat&, const MapParamNode&);
    
    bool PlanPath(const Point&, const Point&, vector<Point>& pathlist);

    private:
    Mat Map_dilated;
    MapParamNode mapParam;
    int dilationGrid;

    double calculate_h(const Point& current, const Point& target);

    bool isValid(const Point& pos);

    void dilate_Map();
};










#endif
