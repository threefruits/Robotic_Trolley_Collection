#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace trolley {
constexpr double pi = 3.141592653589793, dt = .1;
constexpr int N = 20, capacity = 10;
constexpr double width = 34, height = 16, base = .33, person = .27, cartRadius = .32;
constexpr double pitch = (2.56 - 1.98) / 3; // measured stack lengths for 8 and 5
constexpr double body = 1.98 - 4 * pitch;
constexpr double coupling = .39, reach = coupling + body / 2;
constexpr double separation(int n) {
    return 2 * reach + (n - 1) * pitch;
}
constexpr double ell = separation(capacity);
constexpr double rad(double deg) {
    return deg * pi / 180;
}
inline double angle(double a) {
    return std::remainder(a, 2 * pi);
}
inline double sq(double v) {
    return v * v;
}
struct V {
    double x = 0, y = 0;
    V operator+(V b) const { return {x + b.x, y + b.y}; }
    V operator-(V b) const { return {x - b.x, y - b.y}; }
    V operator*(double s) const { return {x * s, y * s}; }
    double dot(V b) const { return x * b.x + y * b.y; }
    double norm() const { return std::hypot(x, y); }
    double arg() const { return std::atan2(y, x); }
};
inline V unit(double a) {
    return {std::cos(a), std::sin(a)};
}
inline double dist(V a, V b) {
    return (a - b).norm();
}
struct Pose {
    V p;
    double a = 0;
    V at(double dx) const { return p + unit(a) * dx; }
    Pose offset(double dx) const { return {at(dx), a}; }
};
struct Input {
    double v = 0, w = 0;
};
inline Pose step(Pose q, Input u) {
    return {q.at(u.v * dt), q.a + dt * u.w};
}
struct Box {
    double x, y, w, h;
    int kind; // 0 wall, 1 seats, 2 planter, 3 pier, 4 service counter
    V nearest(V p) const { return {std::clamp(p.x, x, x + w), std::clamp(p.y, y, y + h)}; }
};
struct Disc {
    V p;
    double r;
};
using Route = std::vector<Pose>;
using Discs = std::vector<Disc>;

inline const Pose leaderStart{{16.2, 8}, 0}, followerStart{{11, 8}, pi}, destination{{30.8, 7.4}, 0};
inline const std::array<Pose, capacity> carts{{{{11.75, 3.0}, rad(68)},
                                               {{9.0, 13.0}, rad(-70)},
                                               {{6.25, 3.0}, rad(84)},
                                               {{14.5, 13.0}, rad(-78)},
                                               {{3.5, 3.0}, rad(65)},
                                               {{6.25, 13.0}, rad(-103)},
                                               {{14.5, 3.0}, rad(102)},
                                               {{3.5, 13.0}, rad(-67)},
                                               {{9.0, 3.0}, rad(75)},
                                               {{11.75, 13.0}, rad(-86)}}};
inline const std::vector<Box> layout = {{0, 0, width, .24, 0},        {0, height - .24, width, .24, 0},
                                        {0, 0, .24, height, 0},       {width - .24, 0, .24, height, 0},
                                        {3.1, 5.32, 2.5, .86, 1},     {5.65, 9.83, 3.15, .85, 1},
                                        {10.42, 5.05, .86, .86, 3},   {12.15, 10.08, 1.55, .83, 2},
                                        {16.9, .24, 1.1, 4.7, 4},     {16.9, 12.1, 1.1, 3.66, 4},
                                        {20, .24, 1.65, 8.97, 4},     {24.8, 10.73, 1.7, 5.03, 4},
                                        {22.48, 13.66, 1.34, .75, 2}, {26.05, 4.0, 2.95, 1.0, 1},
                                        {29.2, 11.95, 2.68, .95, 1},  {31.5, 3.24, 1.28, .96, 2},
                                        {22.8, 3.3, .9, .9, 3},       {29.4, 1.5, .9, .9, 3}};

inline Pose bay(int n) {
    return leaderStart.offset(-separation(n));
}
inline Pose stackCart(Pose l, int i, double axis) {
    return {l.p - unit(axis) * (reach + pitch * i), axis};
}
inline void addCart(Discs &d, Pose q) {
    for (double off : {-.30, 0., .30})
        d.push_back({q.at(off), cartRadius});
}
inline double wallGap(V p) {
    double d = 100;
    for (auto b : layout)
        d = std::min(d, dist(p, b.nearest(p)));
    return d;
}
inline double gap(V p, const Discs &obs) {
    double d = wallGap(p);
    for (auto o : obs)
        d = std::min(d, dist(p, o.p) - o.r);
    return d;
}
inline Discs parked(int n, bool loaded, bool inserting) {
    Discs out;
    for (int j = n + int(loaded); j < capacity; ++j)
        addCart(out, carts[j]);
    out.push_back({leaderStart.p, base});
    if (!inserting)
        for (int i = 0; i < n; ++i)
            addCart(out, stackCart(leaderStart, i, 0));
    return out;
}

struct Walker {
    V a, b;
    double speed, phase;
    Pose sample(double t) const {
        double len = dist(a, b), s = std::fmod(phase + t * speed, 2 * len);
        if (s < 0)
            s += 2 * len;
        V d = b - a;
        return {a + d * (std::min(s, 2 * len - s) / len), d.arg() + (s > len ? pi : 0)};
    }
};
inline const std::array<Walker, 7> lanes{{{{7.55, 4.28}, {7.55, 9.15}, .82, .55},
                                          {{1.85, 4.15}, {1.85, 11.9}, .68, 6.4},
                                          {{9.95, 9.68}, {11.48, 11.77}, .55, .37},
                                          {{18.85, 4.2}, {18.85, 13.9}, .83, 3.0},
                                          {{23.32, 6.35}, {23.32, 12.85}, .88, .4},
                                          {{27.99, 5.8}, {27.99, 12.32}, .79, 3.4},
                                          {{31.8, 10.85}, {28.9, 10.85}, .67, .3}}};
using People = std::array<Pose, lanes.size()>;

enum class Demo { Pipeline, Single, Together };
enum Stage { Approach, Dock, Grasp, Return, Insert, Release, Reverse, Transfer, Done };
inline const char *phases[] = {"Approach", "Dock",     "Grasp",     "Return",  "Nest",
                               "Release",  "Back out", "Transport", "Complete"};
enum Mode { Navigation, Limited, Braking, Waiting };
inline const char *modes[] = {"Navigation", "Limited navigation", "Deceleration", "Waiting"};

struct Frame {
    Pose l = leaderStart, f = followerStart, ref, target;
    Input ul, uf;
    People people;
    Stage stage = Approach;
    Mode mode = Navigation;
    bool loaded = false;
    int count = 0, path = -1;
    double t = 0, clearance = 100, humanGap = 100, fixedGap = 100, view = 0, slack = 0, cbf = 100;
    double track = 0, estimateError = 0;
    std::vector<V> prediction, leadPrediction;
};
struct Run {
    Demo demo = Demo::Pipeline;
    std::vector<Frame> frames;
    std::vector<Route> paths;
    int solves = 0, retries = 0, expanded = 0;
    double maxDock = 0, maxNest = 0, maxYaw = 0, minCbf = 1e9;
};

Pose survey(Pose robot, Pose cart, int sequence);
Pose scan(Pose robot, Pose cart);
Route gridPlan(Pose start, Pose goal, const Discs &obs, double margin);
Pose bicycle(Pose q, double left, double rear, double ds);
bool fits(Pose q, double radius);
Route hybridPlan(Pose start, Pose goal, int &expanded);
Pose carrot(const Route &, V p, double look, double &error);
Mode behavior(Pose leader, const People &people, double speed);
Run simulate(bool verbose = false, Demo demo = Demo::Pipeline);
void validate(const Run &run);
} // namespace trolley
