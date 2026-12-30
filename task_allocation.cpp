#include "GridMap.hpp"
#include "TrafficManager.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

struct Task {
    int id;
    Point pick;
    Point drop;
    bool assigned = false;
    bool done = false;
};

struct Robot {
    int id;
    Point pos;
    bool busy = false;
    int currentTaskId = -1;
    std::vector<Point> fullPath;     // t=0부터 전체 이동 기록
    std::vector<Point> activeTail;   // 현재 작업의 남은 경로
    int tailStartTime = 0;
};

Point robotPosAt(const Robot& rb, int t) {
    if (rb.busy && t >= rb.tailStartTime) {
        int idx = t - rb.tailStartTime;
        if (idx < static_cast<int>(rb.activeTail.size())) {
            return rb.activeTail[idx];
        }
    }
    return rb.pos;
}

int main() {
    GridMap warehouse(10, 10);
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

    // 로봇 3대 초기 위치
    std::vector<Robot> robots = {
        {0, {0, 0}},
        {1, {4, 9}},
        {2, {9, 4}},
    };
    for (auto& rb : robots) {
        rb.fullPath.push_back(rb.pos);
    }

    // 물류 배달 주문 6건 (Pick -> Drop)
    std::vector<Task> tasks = {
        {1, {1, 1}, {8, 8}},
        {2, {2, 8}, {7, 1}},
        {3, {8, 3}, {1, 7}},
        {4, {4, 4}, {9, 9}},
        {5, {0, 8}, {6, 1}},
        {6, {9, 0}, {0, 4}},
    };

    const int MAX_SIM_TIME = 80;
    int completedTasks = 0;

    for (int t = 0; t < MAX_SIM_TIME; ++t) {
        // 1. 이번 스텝에 작업 완료한 로봇 확인
        for (auto& rb : robots) {
            if (rb.busy) {
                int endT = rb.tailStartTime + static_cast<int>(rb.activeTail.size()) - 1;
                if (t >= endT) {
                    rb.pos = rb.activeTail.back();
                    rb.busy = false;
                    tasks[rb.currentTaskId - 1].done = true;
                    ++completedTasks;
                    std::cout << "[t=" << t << "] 로봇 " << static_cast<char>('A' + rb.id)
                              << " -> 주문 #" << rb.currentTaskId << " 배달 완료!\n";
                    rb.currentTaskId = -1;
                }
            }
        }

        if (completedTasks == static_cast<int>(tasks.size())) {
            std::cout << "\n모든 주문(" << completedTasks << "/" << tasks.size()
                      << ") 처리 완료! 총 소요 시간: t=" << t << "\n";
            break;
        }

        // 2. 놀고 있는(IDLE) 로봇에게 가장 가까운 미배정 주문 할당
        while (true) {
            int bestRobot = -1;
            int bestTask = -1;
            int bestDist = 1e9;

            for (int rIdx = 0; rIdx < static_cast<int>(robots.size()); ++rIdx) {
                if (robots[rIdx].busy) continue;
                for (int tIdx = 0; tIdx < static_cast<int>(tasks.size()); ++tIdx) {
                    if (tasks[tIdx].assigned) continue;
                    int d = std::abs(robots[rIdx].pos.r - tasks[tIdx].pick.r) +
                            std::abs(robots[rIdx].pos.c - tasks[tIdx].pick.c);
                    if (d < bestDist) {
                        bestDist = d;
                        bestRobot = rIdx;
                        bestTask = tIdx;
                    }
                }
            }

            if (bestRobot == -1) break;

            // 다른 로봇들의 현재~미래 경로를 예약 테이블에 반영
            ReservationTable table;
            for (int other = 0; other < static_cast<int>(robots.size()); ++other) {
                if (other == bestRobot) continue;
                if (robots[other].busy) {
                    int offset = t - robots[other].tailStartTime;
                    std::vector<Point> rem(robots[other].activeTail.begin() + offset,
                                           robots[other].activeTail.end());
                    table.reservePath(rem, t, MAX_SIM_TIME);
                } else {
                    table.reservePath({robots[other].pos}, t, t + 2);
                }
            }

            // Pick까지 경로 + Pick에서 Drop까지 경로 이어붙이기
            auto leg1 = TimeSpaceAStar::findPath(
                warehouse, table, robots[bestRobot].pos, tasks[bestTask].pick, t, MAX_SIM_TIME);
            if (leg1.empty()) break;

            int tPick = t + static_cast<int>(leg1.size()) - 1;
            auto leg2 = TimeSpaceAStar::findPath(
                warehouse, table, tasks[bestTask].pick, tasks[bestTask].drop, tPick, MAX_SIM_TIME);
            if (leg2.empty()) break;

            std::vector<Point> combined = leg1;
            combined.insert(combined.end(), leg2.begin() + 1, leg2.end());

            robots[bestRobot].busy = true;
            robots[bestRobot].currentTaskId = tasks[bestTask].id;
            robots[bestRobot].activeTail = combined;
            robots[bestRobot].tailStartTime = t;
            tasks[bestTask].assigned = true;

            std::cout << "[t=" << t << "] 주문 #" << tasks[bestTask].id
                      << " (" << tasks[bestTask].pick.r << "," << tasks[bestTask].pick.c << ")->("
                      << tasks[bestTask].drop.r << "," << tasks[bestTask].drop.c << ") "
                      << "=> 로봇 " << static_cast<char>('A' + bestRobot) << " 배정!\n";
        }

        // 3. t -> t+1 한 스텝 전진 기록
        for (auto& rb : robots) {
            Point nextPos = robotPosAt(rb, t + 1);
            rb.pos = nextPos;
            rb.fullPath.push_back(nextPos);
        }
    }

    // 결과 CSV 저장 (visualize.py로 바로 확인 가능)
    std::ofstream mapOut("map.csv");
    for (int r = 0; r < warehouse.rows(); ++r) {
        for (int c = 0; c < warehouse.cols(); ++c) {
            mapOut << (warehouse.isWalkable(r, c) ? 0 : 1);
            if (c + 1 < warehouse.cols()) mapOut << ',';
        }
        mapOut << '\n';
    }

    std::ofstream pathOut("paths.csv");
    pathOut << "robot_id,t,r,c\n";
    for (const auto& rb : robots) {
        for (size_t t = 0; t < rb.fullPath.size(); ++t) {
            pathOut << rb.id << ',' << t << ',' << rb.fullPath[t].r << ',' << rb.fullPath[t].c << '\n';
        }
    }

    std::ofstream("events.csv") << "t,r,c\n";
    std::ofstream("chargers.csv") << "r,c\n";
    std::ofstream("robot_status.csv") << "robot_id,t,battery,state\n";

    return 0;
}
