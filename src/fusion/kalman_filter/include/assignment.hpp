// 矩形匈牙利算法。每行对应一个身份槽，每列对应一条轨迹或一个空位。
#pragma once
#include <algorithm>
#include <limits>
#include <vector>

namespace et3_fusion {

// 调用方为每行提供一个可选空位，因此列数始终不少于行数。
inline std::vector<int> minimum_cost_assignment(const std::vector<std::vector<double>>& cost) {
    if (cost.empty()) return {};
    const int rows = cost.size(), cols = cost.front().size();
    std::vector<double> u(rows + 1), v(cols + 1);
    std::vector<int> owner(cols + 1), predecessor(cols + 1);
    for (int row = 1; row <= rows; ++row) {
        owner[0] = row;
        int current = 0;
        std::vector<double> slack(cols + 1, std::numeric_limits<double>::infinity());
        std::vector<bool> visited(cols + 1);
        do {
            visited[current] = true;
            const int i = owner[current];
            double delta = std::numeric_limits<double>::infinity();
            int next = 0;
            for (int j = 1; j <= cols; ++j) {
                if (visited[j]) continue;
                const double reduced = cost[i - 1][j - 1] - u[i] - v[j];
                if (reduced < slack[j]) {
                    slack[j] = reduced;
                    predecessor[j] = current;
                }
                if (slack[j] < delta) {
                    delta = slack[j];
                    next = j;
                }
            }
            for (int j = 0; j <= cols; ++j) {
                if (visited[j]) {
                    u[owner[j]] += delta;
                    v[j] -= delta;
                } else {
                    slack[j] -= delta;
                }
            }
            current = next;
        } while (owner[current] != 0);
        do {
            const int previous = predecessor[current];
            owner[current] = owner[previous];
            current = previous;
        } while (current != 0);
    }
    std::vector<int> result(rows, -1);
    for (int j = 1; j <= cols; ++j)
        if (owner[j]) result[owner[j] - 1] = j - 1;
    return result;
}

}  // namespace et3_fusion
