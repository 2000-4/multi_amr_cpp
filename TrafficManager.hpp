#pragma once

#include "GridMap.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <set>
#include <tuple>
#include <vector>

// 시간(t)과 위치(r, c)를 함께 기록하는 예약 테이블
class ReservationTable {
public:
    // (t, r, c) 칸이 이미 다른 로봇에게 예약되었는지 확인
    bool isReserved(int t, int r, int c) const {
        return cellReserved_.count({t, r, c}) > 0;
    }

    // t -> t+1 이동 시, 다른 로봇과 정면으로 자리를 맞바꾸는(스왑) 충돌인지 확인
    bool isEdgeConflict(int t, Point from, Point to) const {
        return edgeReserved_.count({t, to.r, to.c, from.r, from.c}) > 0;
    }

    // 로봇의 전체 경로를 시간대별로 예약 테이블에 등록
    void reservePath(const std::vector<Point>& path, int maxHoldTime = 30) {
        if (path.empty()) return;

        for (int t = 0; t < static_cast<int>(path.size()); ++t) {
            cellReserved_.insert({t, path[t].r, path[t].c});
            if (t + 1 < static_cast<int>(path.size())) {
                edgeReserved_.insert({t, path[t].r, path[t].c, path[t + 1].r, path[t + 1].c});
            }
        }
        // 목적지에 도착한 뒤에도 그 자리에 머무르므로 이후 시간도 점유 처리
        Point goal = path.back();
        for (int t = static_cast<int>(path.size()); t <= maxHoldTime; ++t) {
            cellReserved_.insert({t, goal.r, goal.c});
        }
    }

private:
    std::set<std::tuple<int, int, int>> cellReserved_;
    std::set<std::tuple<int, int, int, int, int>> edgeReserved_;
};

// 시간 축(t)을 포함한 A*: 다른 로봇의 예약 칸을 피하거나 제자리 대기(Wait)하며 길 찾기
class TimeSpaceAStar {
public:
    static std::vector<Point> findPath(
        const GridMap& map,
        const ReservationTable& table,
        Point start,
        Point goal,
        int maxTime = 40) {
        if (!map.isWalkable(start.r, start.c) || !map.isWalkable(goal.r, goal.c)) {
            return {};
        }

        struct State {
            int f;
            int g;
            int t;
            Point pos;
            bool operator>(const State& other) const {
                return f > other.f;
            }
        };

        std::priority_queue<State, std::vector<State>, std::greater<State>> open;
        std::set<std::tuple<int, int, int>> visited;  // (t, r, c)

        // parent[{t, r, c}] -> 이전 상태 (t-1, pr, pc)
        std::vector<std::vector<std::vector<Point>>> parent(
            maxTime + 1,
            std::vector<std::vector<Point>>(map.rows(), std::vector<Point>(map.cols(), {-1, -1})));

        open.push({heuristic(start, goal), 0, 0, start});

        // 0~3: 상하좌우 이동, 4: 제자리 대기(Wait)
        const int dr[5] = {-1, 1, 0, 0, 0};
        const int dc[5] = {0, 0, -1, 1, 0};

        while (!open.empty()) {
            State cur = open.top();
            open.pop();

            if (visited.count({cur.t, cur.pos.r, cur.pos.c})) {
                continue;
            }
            visited.insert({cur.t, cur.pos.r, cur.pos.c});

            if (cur.pos == goal) {
                return reconstruct(parent, start, goal, cur.t);
            }

            if (cur.t >= maxTime) {
                continue;
            }

            int nt = cur.t + 1;
            for (int d = 0; d < 5; ++d) {
                int nr = cur.pos.r + dr[d];
                int nc = cur.pos.c + dc[d];

                if (!map.isWalkable(nr, nc)) continue;
                if (table.isReserved(nt, nr, nc)) continue;
                if (table.isEdgeConflict(cur.t, cur.pos, {nr, nc})) continue;
                if (visited.count({nt, nr, nc})) continue;

                int ng = cur.g + 1;
                int nf = ng + heuristic({nr, nc}, goal);
                parent[nt][nr][nc] = cur.pos;
                open.push({nf, ng, nt, {nr, nc}});
            }
        }

        return {};
    }

private:
    static int heuristic(Point a, Point b) {
        return std::abs(a.r - b.r) + std::abs(a.c - b.c);
    }

    static std::vector<Point> reconstruct(
        const std::vector<std::vector<std::vector<Point>>>& parent,
        Point start,
        Point goal,
        int endTime) {
        std::vector<Point> path;
        Point cur = goal;
        for (int t = endTime; t > 0; --t) {
            path.push_back(cur);
            cur = parent[t][cur.r][cur.c];
        }
        path.push_back(start);
        std::reverse(path.begin(), path.end());
        return path;
    }
};
