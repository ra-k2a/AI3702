#include "Astar.h"
#include <ros/ros.h>

using namespace std;
using namespace cv;

AstarPlanner::AstarPlanner(const Mat& Map, const MapParamNode& Param){
    Map_dilated = Map.clone();
    mapParam = Param;
    dilationGrid = 3;
    dilate_Map();
}

double AstarPlanner::calculate_h(const Point& current, const Point& target){
    int dx = abs(current.x - target.x);
    int dy = abs(current.y - target.y);

    double h = abs(dx - dy) + sqrt(2) * min(dx, dy);
    return h;
}

bool AstarPlanner::isValid(const Point& pos){
    int x = pos.x; int y = pos.y;
    if (x < 0 || x >= mapParam.width || y < 0 || y >= mapParam.height) {return false;}

    if (Map_dilated.at<uchar>(x, y) == 0){ return false;}

    return true;
}

void AstarPlanner::dilate_Map(){
    Mat originalMap = Map_dilated.clone(); 
    
    for (int y = 0; y < originalMap.rows; ++y) {
        for (int x = 0; x < originalMap.cols; ++x) {
            if (originalMap.at<uchar>(y, x) == 0) {
                
                // 向四周膨胀 3 格
                for (int dy = -dilationGrid; dy <= dilationGrid; ++dy) {
                    for (int dx = -dilationGrid; dx <= dilationGrid; ++dx) {
                        
                        int ny = y + dy;
                        int nx = x + dx;
                        
                        if (ny >= 0 && ny < Map_dilated.rows && 
                            nx >= 0 && nx < Map_dilated.cols) {
                            
                            Map_dilated.at<uchar>(ny, nx) = 0; 
                        }
                    }
                }
            }
        }
    }
}




bool AstarPlanner::PlanPath(const Point& start, const Point& target, vector<Point>& pathlist) {
    // 如果起点或终点本身就是障碍物或越界，直接失败
    if (!isValid(start) || !isValid(target)) {
        cout << "[Warning] Start or Target point is invalid!" << endl;
        return false;
    }
    
    ROS_INFO(">>> PLANNING!!");
    pathlist.clear();

    priority_queue<AstarNode*, vector<AstarNode*>, CompareNode> openList;
    
    vector<vector<bool>> closedList(mapParam.height, vector<bool>(mapParam.width, false));
    
    // 记录到达每个方格的最小 g 值，初始化为无穷大 
    vector<vector<double>> min_g(mapParam.height, vector<double>(mapParam.width, 1e9));
    
    vector<AstarNode*> allCreatedNodes;

    double start_h = calculate_h(start, target);
    AstarNode* startNode = new AstarNode(start, 0.0, start_h, nullptr);
    openList.push(startNode);
    allCreatedNodes.push_back(startNode);
    min_g[start.y][start.x] = 0.0;

    int dx[8] = { 0,  0, -1, 1, -1, 1, -1, 1};
    int dy[8] = {-1,  1,  0, 0, -1, -1, 1, 1};
    // 移动代价:直线代价为 1.0，对角线代价为 sqrt(2)
    double moveCost[8] = {1.0, 1.0, 1.0, 1.0, sqrt(2.0), sqrt(2.0), sqrt(2.0), sqrt(2.0)};

    bool foundPath = false;
    AstarNode* targetNode = nullptr;
    // 主循环
    while (!openList.empty()) {
        AstarNode* current = openList.top();
        openList.pop();

        if (current->pos == target) {
            targetNode = current;
            foundPath = true;
            break;
        }

        if (closedList[current->pos.y][current->pos.x]) {
            continue;
        }

        closedList[current->pos.y][current->pos.x] = true;

        for (int i = 0; i < 8; ++i) {
            Point neighborPos(current->pos.x + dx[i], current->pos.y + dy[i]);

            if (!isValid(neighborPos)) continue;
            
            if (closedList[neighborPos.y][neighborPos.x]) continue;

            double tentative_g = current->g + moveCost[i];

            if (tentative_g < min_g[neighborPos.y][neighborPos.x]) {
                min_g[neighborPos.y][neighborPos.x] = tentative_g;
                
                double h = calculate_h(neighborPos, target);
                AstarNode* neighborNode = new AstarNode(neighborPos, tentative_g, h, current);
                
                openList.push(neighborNode);
                allCreatedNodes.push_back(neighborNode); 
            }
        }
    }

    if (foundPath && targetNode != nullptr) {
        AstarNode* curr = targetNode;
        while (curr != nullptr) {
            pathlist.push_back(curr->pos);
            curr = curr->parent; 
        }
        // 因为是从终点往起点找的，需要把数组翻转过来
        std::reverse(pathlist.begin(), pathlist.end());
        ROS_INFO(">>> PATH FOUND!!!");
    } else {
        cout << "[Info] No viable path found." << endl;
    }

    for (AstarNode* node : allCreatedNodes) {
        delete node;
    }
    allCreatedNodes.clear();

    return foundPath;
}
