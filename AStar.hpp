#pragma once

#include "GridMap.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

class AStarPlanner {
public:
    static std::vector<Point> findPath(const GridMap& map, Point start, Point goal) {
        if (!map.isWalkable(start.r, start.c) || !map.isWalkable(goal.r, goal.c)) {
            return {};
        }

        const int rows = map.rows();
        const int cols = map.cols();
        const int INF = 1e9;

        std::vector<std::vector<int>> gScore(rows, std::vector<int>(cols, INF));
        std::vector<std::vector<Point>> parent(rows, std::vector<Point>(cols, {-1, -1}));
        std::vector<std::vector<bool>> closed(rows, std::vector<bool>(cols, false));

        struct Node {
            int f;
            int g;
            Point pos;
            bool operator>(const Node& other) const {
                return f > other.f;
            }
        };

        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

        gScore[start.r][start.c] = 0;
        open.push({heuristic(start, goal), 0, start});

        // 상, 하, 좌, 우 (비용 10) + 대각선 4방향 (비용 14 ≈ 10 * √2)
        const int dr[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
        const int dc[8] = {0, 0, -1, 1, -1, 1, -1, 1};
        const int cost[8] = {10, 10, 10, 10, 14, 14, 14, 14};

        while (!open.empty()) {
            Node cur = open.top();
            open.pop();

            if (closed[cur.pos.r][cur.pos.c]) {
                continue;
            }
            closed[cur.pos.r][cur.pos.c] = true;

            if (cur.pos == goal) {
                return reconstructPath(parent, start, goal);
            }

            for (int d = 0; d < 8; ++d) {
                int nr = cur.pos.r + dr[d];
                int nc = cur.pos.c + dc[d];

                if (!map.isWalkable(nr, nc) || closed[nr][nc]) {
                    continue;
                }

                // 대각선 이동 시 양옆 모서리가 벽이면 코너에 걸리므로 통과 금지
                if (d >= 4) {
                    if (!map.isWalkable(nr, cur.pos.c) || !map.isWalkable(cur.pos.r, nc)) {
                        continue;
                    }
                }

                int tentativeG = cur.g + cost[d];
                if (tentativeG < gScore[nr][nc]) {
                    gScore[nr][nc] = tentativeG;
                    parent[nr][nc] = cur.pos;
                    int f = tentativeG + heuristic({nr, nc}, goal);
                    open.push({f, tentativeG, {nr, nc}});
                }
            }
        }

        return {};
    }

private:
    static int heuristic(Point a, Point b) {
        int dr = std::abs(a.r - b.r);
        int dc = std::abs(a.c - b.c);
        int straight = std::abs(dr - dc);
        int diag = std::min(dr, dc);
        return 10 * straight + 14 * diag;
    }

    static std::vector<Point> reconstructPath(
        const std::vector<std::vector<Point>>& parent, Point start, Point goal) {
        std::vector<Point> path;
        Point cur = goal;
        while (cur != start) {
            path.push_back(cur);
            cur = parent[cur.r][cur.c];
        }
        path.push_back(start);
        std::reverse(path.begin(), path.end());
        return path;
    }
};
