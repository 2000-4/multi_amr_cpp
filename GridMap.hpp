#pragma once

#include <iostream>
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

    void setObstacle(int r, int c) {
        if (inBounds(r, c)) {
            grid_[r][c] = 1;
        }
    }

    bool inBounds(int r, int c) const {
        return r >= 0 && r < rows_ && c >= 0 && c < cols_;
    }

    bool isWalkable(int r, int c) const {
        return inBounds(r, c) && grid_[r][c] == 0;
    }

    int rows() const { return rows_; }
    int cols() const { return cols_; }

    void printWithPath(Point start, Point goal, const std::vector<Point>& path) const {
        std::vector<std::vector<char>> view(rows_, std::vector<char>(cols_, '.'));
        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                if (grid_[r][c] == 1) {
                    view[r][c] = '#';
                }
            }
        }
        for (const auto& p : path) {
            view[p.r][p.c] = '*';
        }
        view[start.r][start.c] = 'S';
        view[goal.r][goal.c] = 'G';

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
    std::vector<std::vector<int>> grid_;  // 0: 빈 공간, 1: 장애물(선반)
};
