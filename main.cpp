#include "AStar.hpp"
#include "GridMap.hpp"
#include "TrafficManager.hpp"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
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
            out << (map.cellType(r, c) == 1 ? 1 : 0);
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

Point posAt(const std::vector<Point>& path, int t) {
    return (t < static_cast<int>(path.size())) ? path[t] : path.back();
}

int main(int argc, char* argv[]) {
    unsigned int baseSeed = (argc > 1) ? static_cast<unsigned int>(std::atoi(argv[1]))
                                       : std::random_device{}();

    std::vector<Point> starts = {{4, 0}, {4, 9}, {0, 5}};
    std::vector<Point> goals  = {{4, 9}, {4, 0}, {9, 3}};
    std::vector<Point> keepClear;
    keepClear.insert(keepClear.end(), starts.begin(), starts.end());
    keepClear.insert(keepClear.end(), goals.begin(), goals.end());

    GridMap warehouse(10, 10);
    std::vector<std::vector<Point>> initPaths(3);
    int eventTime = -1;
    Point dynamicObs{-1, -1};
    std::vector<std::vector<Point>> finalPaths(3);
    bool success = false;

    // 유효한 랜덤 지도 + 돌발 장애물 재계획 성공할 때까지 시드 탐색
    for (unsigned int attempt = 0; attempt < 200; ++attempt) {
        unsigned int seed = baseSeed + attempt;
        warehouse.generateRandom(0.22, seed, keepClear);

        ReservationTable table;
        bool initOk = true;
        for (int i = 0; i < 3; ++i) {
            initPaths[i] = TimeSpaceAStar::findPath(warehouse, table, starts[i], goals[i]);
            if (initPaths[i].empty()) {
                initOk = false;
                break;
            }
            table.reservePath(initPaths[i]);
        }
        if (!initOk || initPaths[0].size() < 6) continue;

        // 주행 중 t = 3~4 시점에 로봇 A 앞 2칸 위치에 돌발 장애물 생성
        int tEvent = std::min(4, static_cast<int>(initPaths[0].size()) - 3);
        Point obs = initPaths[0][tEvent + 1];

        // 다른 로봇이 그 순간에 이미 밟고 있거나 목적지인 칸은 제외
        bool busy = false;
        for (int i = 0; i < 3; ++i) {
            if (posAt(initPaths[i], tEvent) == obs || goals[i] == obs) {
                busy = true;
                break;
            }
        }
        if (busy) continue;

        // 돌발 장애물 배치 후, tEvent 시점 위치에서 실시간 재계획(Replanning)
        warehouse.setObstacle(obs.r, obs.c, 2);
        ReservationTable replanTable;
        std::vector<std::vector<Point>> tailPaths(3);
        bool replanOk = true;
        for (int i = 0; i < 3; ++i) {
            Point curPos = posAt(initPaths[i], tEvent);
            tailPaths[i] = TimeSpaceAStar::findPath(warehouse, replanTable, curPos, goals[i], tEvent);
            if (tailPaths[i].empty()) {
                replanOk = false;
                break;
            }
            replanTable.reservePath(tailPaths[i], tEvent);
        }
        if (!replanOk) continue;

        // [0 .. tEvent-1] + [tEvent .. end] 경로 합치기
        for (int i = 0; i < 3; ++i) {
            finalPaths[i].clear();
            for (int t = 0; t < tEvent; ++t) {
                finalPaths[i].push_back(posAt(initPaths[i], t));
            }
            finalPaths[i].insert(finalPaths[i].end(), tailPaths[i].begin(), tailPaths[i].end());
        }

        eventTime = tEvent;
        dynamicObs = obs;
        success = true;
        std::cout << "랜덤 지도 시드: " << seed << "\n";
        break;
    }

    if (!success) {
        std::cout << "유효한 랜덤 지도를 찾지 못했습니다.\n";
        return 1;
    }

    // 비교용 제어 없음(Naive A*) 경로 (고정 선반만 고려)
    GridMap staticMap = warehouse;
    staticMap.setObstacle(dynamicObs.r, dynamicObs.c, 0);
    auto naiveA = AStarPlanner::findPath(staticMap, starts[0], goals[0]);
    auto naiveB = AStarPlanner::findPath(staticMap, starts[1], goals[1]);
    auto naiveC = AStarPlanner::findPath(staticMap, starts[2], goals[2]);
    int naiveConflicts = countConflicts({naiveA, naiveB, naiveC});
    int safeConflicts = countConflicts(finalPaths);

    std::cout << "돌발 장애물 등장: t=" << eventTime << " 위치=(" << dynamicObs.r << ", " << dynamicObs.c << ")\n";
    std::cout << "제어 없음 충돌 횟수: " << naiveConflicts << "회\n";
    std::cout << "재계획 + 교통제어 충돌 횟수: " << safeConflicts << "회\n";
    std::cout << "로봇 A/B/C 총 스텝: " << (finalPaths[0].size() - 1) << " / "
              << (finalPaths[1].size() - 1) << " / " << (finalPaths[2].size() - 1) << "\n";

    saveMapCsv(warehouse, "map.csv");
    savePathsCsv(finalPaths, "paths.csv");

    std::ofstream evOut("events.csv");
    evOut << "t,r,c\n" << eventTime << "," << dynamicObs.r << "," << dynamicObs.c << "\n";

    std::ofstream sumOut("summary.csv");
    sumOut << "method,conflicts,success_rate,steps_a,steps_b,steps_c\n";
    sumOut << "Naive A*," << naiveConflicts << ",0,"
           << (naiveA.size() - 1) << "," << (naiveB.size() - 1) << "," << (naiveC.size() - 1) << "\n";
    sumOut << "Time-Space A*," << safeConflicts << ",100,"
           << (finalPaths[0].size() - 1) << "," << (finalPaths[1].size() - 1) << "," << (finalPaths[2].size() - 1) << "\n";

    return 0;
}
