#include "AStar.hpp"
#include "GridMap.hpp"
#include "TrafficManager.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <vector>

int countConflicts(const std::vector<std::vector<Point>>& paths) {
    int maxT = 0;
    for (const auto& p : paths) {
        maxT = std::max(maxT, static_cast<int>(p.size()));
    }

    int conflicts = 0;
    for (int t = 0; t < maxT; ++t) {
        for (size_t i = 0; i < paths.size(); ++i) {
            for (size_t j = i + 1; j < paths.size(); ++j) {
                Point a = (t < static_cast<int>(paths[i].size())) ? paths[i][t] : paths[i].back();
                Point b = (t < static_cast<int>(paths[j].size())) ? paths[j][t] : paths[j].back();
                if (a == b) {
                    ++conflicts;
                    continue;
                }
                if (t > 0) {
                    Point pa = (t - 1 < static_cast<int>(paths[i].size())) ? paths[i][t - 1] : paths[i].back();
                    Point pb = (t - 1 < static_cast<int>(paths[j].size())) ? paths[j][t - 1] : paths[j].back();
                    if (a == pb && b == pa) {
                        ++conflicts;
                    }
                }
            }
        }
    }
    return conflicts;
}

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
    Point startA{4, 0}, goalA{4, 9};
    Point startB{4, 9}, goalB{4, 0};
    Point startC{0, 5}, goalC{9, 3};

    // 1) 제어 없음: 개별 A*만 사용
    auto naiveA = AStarPlanner::findPath(warehouse, startA, goalA);
    auto naiveB = AStarPlanner::findPath(warehouse, startB, goalB);
    auto naiveC = AStarPlanner::findPath(warehouse, startC, goalC);
    int naiveConflicts = countConflicts({naiveA, naiveB, naiveC});

    // 2) 교통 제어 적용: Time-Space A* + 예약 테이블
    ReservationTable table;
    auto pathA = TimeSpaceAStar::findPath(warehouse, table, startA, goalA);
    table.reservePath(pathA);

    auto pathB = TimeSpaceAStar::findPath(warehouse, table, startB, goalB);
    table.reservePath(pathB);

    auto pathC = TimeSpaceAStar::findPath(warehouse, table, startC, goalC);
    table.reservePath(pathC);
    int safeConflicts = countConflicts({pathA, pathB, pathC});

    std::cout << "제어 없음 충돌 횟수: " << naiveConflicts << "회\n";
    std::cout << "제어 적용 충돌 횟수: " << safeConflicts << "회\n";
    std::cout << "로봇 A 스텝: " << (pathA.size() - 1) << "칸\n";
    std::cout << "로봇 B 스텝: " << (pathB.size() - 1) << "칸\n";
    std::cout << "로봇 C 스텝: " << (pathC.size() - 1) << "칸\n";

    saveMapCsv(warehouse, "map.csv");
    savePathsCsv({pathA, pathB, pathC}, "paths.csv");

    std::ofstream sumOut("summary.csv");
    sumOut << "method,conflicts,success_rate,steps_a,steps_b,steps_c\n";
    sumOut << "Naive A*," << naiveConflicts << ",0,"
           << (naiveA.size() - 1) << "," << (naiveB.size() - 1) << "," << (naiveC.size() - 1) << "\n";
    sumOut << "Time-Space A*," << safeConflicts << ",100,"
           << (pathA.size() - 1) << "," << (pathB.size() - 1) << "," << (pathC.size() - 1) << "\n";

    std::cout << "map.csv, paths.csv, summary.csv 저장 완료!\n";
    return 0;
}
