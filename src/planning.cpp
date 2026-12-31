#include "world.hpp"
#include <queue>
#include <tuple>
#include <unordered_map>

namespace trolley {
using Open =
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>>;

// 8-connected occupancy search for a single robot. Remove intermediate points
// only if line of sight is clear for the same inflated footprint.
Route gridPlan(Pose start, Pose goal, const Discs &obs, double margin) {
    constexpr double h = .125;
    constexpr int nx = width / h, ny = height / h;
    auto key = [](V p) { return int(std::lround(p.x / h)) + nx * int(std::lround(p.y / h)); };
    auto at = [](int i) -> V { return {(i % nx) * h, (i / nx) * h}; };
    auto clear = [&](V a, V b) {
        int n = 1 + int(dist(a, b) / .055);
        for (int i = 0; i <= n; ++i)
            if (gap(a + (b - a) * (double(i) / n), obs) < margin)
                return false;
        return true;
    };
    if (clear(start.p, goal.p))
        return {start, goal};
    int s = key(start.p), g = key(goal.p);
    std::vector<double> cost(nx * ny, 1e9);
    std::vector<int> parent(nx * ny, -1);
    std::vector<bool> closed(nx * ny, false);
    Open open;
    open.push({0, s});
    cost[s] = 0;
    while (!open.empty()) {
        int i = open.top().second;
        open.pop();
        if (i == g)
            break;
        if (closed[i])
            continue;
        closed[i] = true;
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                int j = i + dx + dy * nx;
                if (j < 0 || j >= nx * ny || closed[j])
                    continue;
                double c = cost[i] + h * (dx * dy == 0 ? 1. : std::sqrt(2.));
                if (c >= cost[j] || !clear(at(i), at(j)))
                    continue;
                cost[j] = c;
                parent[j] = i;
                open.push({c + dist(at(j), goal.p), j});
            }
    }
    if (parent[g] < 0 && s != g)
        throw std::runtime_error(
            "No grid route from " + std::to_string(start.p.x) + "," + std::to_string(start.p.y) + " to " +
            std::to_string(goal.p.x) + "," + std::to_string(goal.p.y) + " (clearance " +
            std::to_string(gap(start.p, obs)) + " / " + std::to_string(gap(goal.p, obs)) + ")");
    Route reverse{goal};
    for (int i = g; i != s; i = parent[i])
        reverse.push_back({at(i)});
    Route out{start};
    for (int i = int(reverse.size()) - 1; i >= 0;) {
        int j = 0;
        while (j < i && !clear(out.back().p, reverse[j].p))
            ++j;
        out.push_back(reverse[j]);
        i = j - 1;
    }
    for (size_t i = 1; i + 1 < out.size(); ++i)
        out[i].a = (out[i + 1].p - out[i].p).arg();
    return out;
}

Pose bicycle(Pose q, double front, double rear, double ds) {
    double l = std::tan(front), f = std::tan(rear), beta = std::atan((l + f) * .5);
    return {q.p + unit(q.a + beta) * ds, q.a + ds * std::cos(beta) * (l - f) / ell};
}

// Swept collision check along the *whole* virtual vehicle, including both end caps.
bool fits(Pose q, double radius) {
    V d = unit(q.a) * (ell / 16);
    V first = q.at(-ell / 2);
    for (auto b : layout) {
        if (std::abs(q.p.x - b.nearest(q.p).x) > ell / 2 + radius ||
            std::abs(q.p.y - b.nearest(q.p).y) > ell / 2 + radius)
            continue;
        for (int j = 0; j <= 16; ++j) {
            V p = first + d * j, delta = p - b.nearest(p);
            if (delta.dot(delta) < sq(radius))
                return false;
        }
    }
    return true;
}

Route hybridPlan(Pose start, Pose goal, int &expanded) {
    struct Node {
        Pose q;
        int parent;
        double cost;
        double front, rear;
    };
    auto key = [](Pose q) {
        int ix = std::lround(q.p.x / .25), iy = std::lround(q.p.y / .25);
        int ia = (int(std::lround(angle(q.a) / rad(15))) + 24) % 24;
        return (ix * 80 + iy) * 24 + ia;
    };
    std::unordered_map<int, double> best;
    std::vector<Node> nodes{{start, -1, 0., 0., 0.}};
    Open open;
    open.push({0, 0});
    best[key(start)] = 0;
    expanded = 0;
    constexpr double ds = .125;
    while (!open.empty() && expanded < 50000) {
        int i = open.top().second;
        open.pop();
        auto n = nodes[i];
        if (n.cost > best[key(n.q)] + 1e-8)
            continue;
        ++expanded;
        if (dist(n.q.p, goal.p) < .32 && std::abs(angle(n.q.a - goal.a)) < rad(8)) {
            std::vector<int> chain;
            for (; i > 0; i = nodes[i].parent)
                chain.push_back(i);
            Route path{start};
            for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
                auto m = nodes[*it];
                for (int j = 0; j < 6; ++j)
                    path.push_back(bicycle(path.back(), m.front, m.rear, ds));
            }
            // Short final primitive, retaining the terminal steer bounds.
            V d = goal.p - path.back().p;
            if (d.norm() > .01) {
                double beta = angle(d.arg() - path.back().a);
                if (std::abs(beta) > rad(30))
                    continue;
                double bias = std::tan(beta);
                double k = angle(goal.a - path.back().a) * ell / (2 * d.norm() * std::cos(beta));
                double room = std::tan(rad(32)) - std::abs(bias);
                k = std::clamp(k, -room, room);
                path.push_back(bicycle(path.back(), std::atan(bias + k), std::atan(bias - k), d.norm()));
                if (!fits(path.back(), .85))
                    continue;
            }
            return path;
        }
        for (int fi = -2; fi <= 2; ++fi)
            for (int ri = -2; ri <= 2; ++ri) {
                double front = rad(16 * fi), rear = rad(16 * ri);
                Pose q = n.q;
                bool valid = true;
                for (int j = 0; j < 6; ++j) {
                    q = bicycle(q, front, rear, ds);
                    if (!fits(q, .85)) {
                        valid = false;
                        break;
                    }
                }
                if (!valid)
                    continue;
                double c = n.cost + 6 * ds + .09 * std::abs(front) + .26 * std::abs(rear) +
                           .18 * (std::abs(front - n.front) + std::abs(rear - n.rear));
                int k = key(q);
                if (best.count(k) && c >= best[k])
                    continue;
                best[k] = c;
                double heur = dist(q.p, goal.p) + .62 * std::abs(angle(goal.a - q.a));
                open.push({c + 1.18 * heur, int(nodes.size())});
                nodes.push_back({q, i, c, front, rear});
            }
    }
    throw std::runtime_error("Hybrid A* found no route");
}

// Project onto the global path before advancing the terminal target by arc length.
Pose carrot(const Route &path, V p, double look, double &error) {
    size_t seg = 1;
    error = 1e8;
    V foot{};
    for (size_t i = 1; i < path.size(); ++i) {
        V a = path[i - 1].p, d = path[i].p - a;
        V f = a + d * std::clamp((p - a).dot(d) / std::max(1e-12, d.dot(d)), 0., 1.);
        if (dist(f, p) < error) {
            seg = i;
            foot = f;
            error = dist(f, p);
        }
    }
    for (; seg < path.size(); ++seg) {
        Pose a = path[seg - 1], b = path[seg];
        double n = dist(b.p, foot);
        if (n > look) {
            double t = (n - look) / dist(a.p, b.p);
            return {b.p + (a.p - b.p) * t, b.a + t * angle(a.a - b.a)};
        }
        look -= n;
        foot = b.p;
    }
    return path.back();
}

Mode behavior(Pose leader, const People &people, double speed) {
    bool side = false;
    for (Pose human : people) {
        V d = human.p - leader.p;
        if (d.norm() > 2.55)
            continue;
        // Paper polar convention: delta = pi points forward.
        double theta = std::abs(angle(d.arg() - leader.a));
        if (theta <= pi / 3)
            return speed > .003 ? Braking : Waiting;
        if (theta <= 2 * pi / 3)
            side = true;
    }
    return side ? Limited : Navigation;
}
} // namespace trolley
