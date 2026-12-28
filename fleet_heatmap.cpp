#include "GridMap.hpp"
#include "TrafficManager.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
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

int main() {
    const int ROWS = 14, COLS = 14;
    GridMap warehouse(ROWS, COLS);

    // 14x14 물류 창고 선반(#) 배치 (중앙 교차로와 양쪽 통로)
    for (int r = 2; r <= 11; ++r) {
        if (r == 6 || r == 7) continue;  // 중앙 가로 통로
        warehouse.setObstacle(r, 3);
        warehouse.setObstacle(r, 10);
        if (r != 4 && r != 9) {
            warehouse.setObstacle(r, 6);
            warehouse.setObstacle(r, 7);
        }
    }

    // 로봇 8대의 출발지 -> 목적지 (교차로를 가로지르는 혼잡 시나리오)
    std::vector<Point> starts = {
        {6, 0}, {7, 13}, {0, 5}, {13, 8},
        {4, 0}, {9, 13}, {0, 8}, {13, 5}
    };
    std::vector<Point> goals = {
        {6, 13}, {7, 0}, {13, 5}, {0, 8},
        {4, 13}, {9, 0}, {13, 8}, {0, 5}
    };

    ReservationTable table;
    std::vector<std::vector<Point>> paths(starts.size());
    int totalSteps = 0;
    int totalWaits = 0;

    std::vector<std::vector<int>> traffic(ROWS, std::vector<int>(COLS, 0));
    std::vector<std::vector<int>> waits(ROWS, std::vector<int>(COLS, 0));

    for (size_t i = 0; i < starts.size(); ++i) {
        paths[i] = TimeSpaceAStar::findPath(warehouse, table, starts[i], goals[i], 0, 80);
        if (paths[i].empty()) {
            std::cout << "로봇 " << i << " 경로 탐색 실패!\n";
            return 1;
        }
        table.reservePath(paths[i], 0, 80);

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

    std::cout << "\n=== 8대 대규모 관제 요약 ===\n";
    std::cout << "성공률: 8/8 (100%)\n";
    std::cout << "총 이동 스텝 합계: " << totalSteps << "\n";
    std::cout << "총 대기(양보) 횟수: " << totalWaits << "회\n";

    // 선반 위치는 -1로 저장해 히트맵에서 구분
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
    std::cout << "traffic_map.csv, wait_map.csv 저장 완료!\n";
    return 0;
}
