#pragma once

#include <iostream>
#include <random>
#include <vector>

struct Point {
    int r;
    int c;

    bool operator==(const Point& other) const {
        return r == other.r && c == other.c;
    }
    bool operator!=(const Point& other) const {
        return !(*this == other);
    }
};

class GridMap {
public:
    GridMap(int rows, int cols)
        : rows_(rows), cols_(cols), grid_(rows, std::vector<int>(cols, 0)) {}

    void setObstacle(int r, int c, int type = 1) {
        if (inBounds(r, c)) {
            grid_[r][c] = type;  // 1: 고정 선반, 2: 돌발 장애물
        }
    }

    // 랜덤 장애물 생성 (필수 좌표 keepClear는 비워둠)
    void generateRandom(double obstacleRatio, unsigned int seed, const std::vector<Point>& keepClear) {
        for (auto& row : grid_) {
            std::fill(row.begin(), row.end(), 0);
        }
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> dist(0.0, 1.0);

        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                bool protectedCell = false;
                for (const auto& p : keepClear) {
                    if (p.r == r && p.c == c) {
                        protectedCell = true;
                        break;
                    }
                }
                if (!protectedCell && dist(rng) < obstacleRatio) {
                    grid_[r][c] = 1;
                }
            }
        }
    }

    bool inBounds(int r, int c) const {
        return r >= 0 && r < rows_ && c >= 0 && c < cols_;
    }

    bool isWalkable(int r, int c) const {
        return inBounds(r, c) && grid_[r][c] == 0;
    }

    int cellType(int r, int c) const {
        return inBounds(r, c) ? grid_[r][c] : -1;
    }

    int rows() const { return rows_; }
    int cols() const { return cols_; }

    void printWithPath(Point start, Point goal, const std::vector<Point>& path) const {
        std::vector<std::vector<char>> view(rows_, std::vector<char>(cols_, '.'));
        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                if (grid_[r][c] == 1) {
                    view[r][c] = '#';
                } else if (grid_[r][c] == 2) {
                    view[r][c] = '!';
                }
            }
        }
        for (const auto& p : path) {
            view[p.r][p.c] = '*';
        }
        if (inBounds(start.r, start.c)) {
            view[start.r][start.c] = 'S';
        }
        if (inBounds(goal.r, goal.c)) {
            view[goal.r][goal.c] = 'G';
        }

        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                std::cout << view[r][c] << ' ';
            }
            std::cout << '\n';
        }
    }

private:
    int rows_;
    int cols_;
    std::vector<std::vector<int>> grid_;  // 0: 빈 공간, 1: 선반, 2: 돌발 장애물
};
