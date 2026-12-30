#include "GridMap.hpp"
#include "TrafficManager.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

void saveMatrixCsv(const std::vector<std::vector<int>>& mat, const std::string& filename) {
    std::ofstream out(filename);
    for (size_t r = 0; r < mat.size(); ++r) {
        for (size_t c = 0; c < mat[r].size(); ++c) {
            out << mat[r][c];
            if (c + 1 < mat[r].size()) out << ',';
        }
        out << '\n';
    }
}

int main(int argc, char* argv[]) {
    bool bottleneckMode = (argc > 1 && std::string(argv[1]) == "bottleneck");
    const int ROWS = 14, COLS = 14;
    GridMap warehouse(ROWS, COLS);

    std::vector<Point> starts, goals;

    if (bottleneckMode) {
        // 병목 실험 맵: 중앙 세로 벽(c=6)에 단 1칸짜리 문 (6, 6)만 열어둠!
        for (int r = 0; r < ROWS; ++r) {
            if (r != 6) {
                warehouse.setObstacle(r, 6);
            }
        }
        // 양쪽 선반 추가
        for (int r = 2; r <= 11; ++r) {
            if (r == 6 || r == 7) continue;
            warehouse.setObstacle(r, 3);
            warehouse.setObstacle(r, 10);
        }

        // 왼쪽 4대 -> 오른쪽, 오른쪽 4대 -> 왼쪽 (모두 (6,6) 1칸 문을 통과해야 함!)
        starts = {
            {6, 0}, {6, 13}, {5, 1}, {5, 12},
            {7, 1}, {7, 12}, {4, 0}, {8, 13}
        };
        goals = {
            {6, 13}, {6, 0}, {5, 12}, {5, 1},
            {7, 12}, {7, 1}, {8, 13}, {4, 0}
        };
    } else {
        // 개선 맵: 2차선 중앙 통로 및 우회로 확보
        for (int r = 2; r <= 11; ++r) {
            if (r == 6 || r == 7) continue;
            warehouse.setObstacle(r, 3);
            warehouse.setObstacle(r, 10);
            if (r != 4 && r != 9) {
                warehouse.setObstacle(r, 6);
                warehouse.setObstacle(r, 7);
            }
        }
        starts = {
            {6, 0}, {7, 13}, {0, 5}, {13, 8},
            {4, 0}, {9, 13}, {0, 8}, {13, 5}
        };
        goals = {
            {6, 13}, {7, 0}, {13, 5}, {0, 8},
            {4, 13}, {9, 0}, {13, 8}, {0, 5}
        };
    }

    ReservationTable table;
    std::vector<std::vector<Point>> paths(starts.size());
    int totalSteps = 0;
    int totalWaits = 0;

    std::vector<std::vector<int>> traffic(ROWS, std::vector<int>(COLS, 0));
    std::vector<std::vector<int>> waits(ROWS, std::vector<int>(COLS, 0));

    for (size_t i = 0; i < starts.size(); ++i) {
        paths[i] = TimeSpaceAStar::findPath(warehouse, table, starts[i], goals[i], 0, 120);
        if (paths[i].empty()) {
            std::cout << "로봇 " << i << " 경로 탐색 실패!\n";
            return 1;
        }
        table.reservePath(paths[i], 0, 120);

        int robotWaits = 0;
        for (size_t t = 0; t < paths[i].size(); ++t) {
            Point p = paths[i][t];
            traffic[p.r][p.c] += 1;
            if (t > 0 && p == paths[i][t - 1]) {
                waits[p.r][p.c] += 1;
                ++robotWaits;
            }
        }
        totalSteps += static_cast<int>(paths[i].size()) - 1;
        totalWaits += robotWaits;
        std::cout << "로봇 R" << i << ": " << (paths[i].size() - 1)
                  << "스텝 (대기 " << robotWaits << "회)\n";
    }

    std::cout << "\n=== 8대 관제 요약 (" << (bottleneckMode ? "1칸 병목 모드" : "2차선 원활 모드") << ") ===\n";
    std::cout << "성공률: 8/8 (100%)\n";
    std::cout << "총 이동 스텝 합계: " << totalSteps << "\n";
    std::cout << "총 대기(병목) 횟수: " << totalWaits << "회\n";

    for (int r = 0; r < ROWS; ++r) {
        for (int c = 0; c < COLS; ++c) {
            if (!warehouse.isWalkable(r, c)) {
                traffic[r][c] = -1;
                waits[r][c] = -1;
            }
        }
    }

    saveMatrixCsv(traffic, "traffic_map.csv");
    saveMatrixCsv(waits, "wait_map.csv");

    std::ofstream mapOut("map.csv");
    for (int r = 0; r < ROWS; ++r) {
        for (int c = 0; c < COLS; ++c) {
            mapOut << (warehouse.isWalkable(r, c) ? 0 : 1);
            if (c + 1 < COLS) mapOut << ',';
        }
        mapOut << '\n';
    }

    std::ofstream pathOut("paths.csv");
    pathOut << "robot_id,t,r,c\n";
    for (size_t id = 0; id < paths.size(); ++id) {
        for (size_t t = 0; t < paths[id].size(); ++t) {
            pathOut << id << ',' << t << ',' << paths[id][t].r << ',' << paths[id][t].c << '\n';
        }
    }

    std::ofstream("events.csv") << "t,r,c\n";
    std::ofstream("chargers.csv") << "r,c\n";
    std::ofstream("robot_status.csv") << "robot_id,t,battery,state\n";

    return 0;
}
