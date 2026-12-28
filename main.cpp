#include "GridMap.hpp"
#include "TrafficManager.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <vector>

void saveMapCsv(const GridMap& map, const std::string& filename) {
    std::ofstream out(filename);
    for (int r = 0; r < map.rows(); ++r) {
        for (int c = 0; c < map.cols(); ++c) {
            out << (map.isWalkable(r, c) ? 0 : 1);
            if (c + 1 < map.cols()) out << ',';
        }
        out << '\n';
    }
}

void savePathsCsv(const std::vector<std::vector<Point>>& paths, const std::string& filename) {
    std::ofstream out(filename);
    out << "robot_id,t,r,c\n";
    for (size_t id = 0; id < paths.size(); ++id) {
        for (size_t t = 0; t < paths[id].size(); ++t) {
            out << id << ',' << t << ',' << paths[id][t].r << ',' << paths[id][t].c << '\n';
        }
    }
}

int main() {
    GridMap warehouse(10, 10);

    // 물류 창고 선반(#) 배치
    for (int r = 1; r <= 7; ++r) {
        if (r != 4) {
            warehouse.setObstacle(r, 2);
            warehouse.setObstacle(r, 6);
        }
    }
    warehouse.setObstacle(2, 4);
    warehouse.setObstacle(3, 4);
    warehouse.setObstacle(6, 4);
    warehouse.setObstacle(7, 4);

    // 로봇 3대 시나리오
    Point startA{4, 0}, goalA{4, 9};  // A: 왼쪽 -> 오른쪽
    Point startB{4, 9}, goalB{4, 0};  // B: 오른쪽 -> 왼쪽 (A와 정면 마주침)
    Point startC{0, 5}, goalC{9, 3};  // C: 위 -> 아래 (교차로 통과)

    ReservationTable table;
    auto pathA = TimeSpaceAStar::findPath(warehouse, table, startA, goalA);
    table.reservePath(pathA);

    auto pathB = TimeSpaceAStar::findPath(warehouse, table, startB, goalB);
    table.reservePath(pathB);

    auto pathC = TimeSpaceAStar::findPath(warehouse, table, startC, goalC);
    table.reservePath(pathC);

    std::cout << "로봇 A 스텝: " << (pathA.size() - 1) << "칸\n";
    std::cout << "로봇 B 스텝: " << (pathB.size() - 1) << "칸\n";
    std::cout << "로봇 C 스텝: " << (pathC.size() - 1) << "칸\n";

    saveMapCsv(warehouse, "map.csv");
    savePathsCsv({pathA, pathB, pathC}, "paths.csv");
    std::cout << "map.csv, paths.csv 저장 완료!\n";

    return 0;
}
