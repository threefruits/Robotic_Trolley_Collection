#include "world.hpp"
namespace trolley {
// Synthetic keypoint detector, then a planar pose solve using (1). Known
// heights and camera pitch allow each point to be unprojected independently.
Pose survey(Pose robot, Pose cart, int sequence) {
    struct Key {
        V xy;
        double z;
    };
    const std::array<Key, 6> model{{{{-.54, .26}, .91},
                                    {{-.54, -.26}, .91},
                                    {{-.43, .25}, .15},
                                    {{-.43, -.25}, .15},
                                    {{.51, .19}, .14},
                                    {{.51, -.19}, .14}}};
    // A panoramic survey has overlapping views every 30 degrees. Choose
    // the view containing the target and retain this observation on approach.
    double a = robot.a + rad(30) * std::round(angle((cart.p - robot.p).arg() - robot.a) / rad(30));
    V dir = unit(a), right = unit(a - pi / 2);
    std::array<V, 6> detected;
    V mean{}, mu{};
    constexpr double focal = 720., height = 1.3;
    for (int i = 0; i < 6; ++i) {
        V key = cart.at(model[i].xy.x) + unit(cart.a + pi / 2) * model[i].xy.y;
        V rel = key - robot.p;
        double z = dir.dot(rel);
        if (z <= 0)
            throw std::runtime_error("Point behind camera");
        double u = 640 + focal * right.dot(rel) / z;
        double v = 360 + focal * (height - model[i].z) / z;
        // Reproducible subpixel error without access to the true pose in
        // the inverse projection or subsequent least-squares fit.
        u += .75 * std::sin(2.73 * i + sequence);
        v += .37 * std::cos(1.76 * i + sequence);
        double depth = focal * (height - model[i].z) / (v - 360);
        detected[i] = robot.p + (dir + right * ((u - 640) / focal)) * depth;
        mu = mu + model[i].xy * (1. / 6);
        mean = mean + detected[i] * (1. / 6);
    }
    double c = 0, s = 0;
    for (int i = 0; i < 6; ++i) {
        V p = model[i].xy - mu, q = detected[i] - mean;
        c += p.dot(q);
        s += p.x * q.y - p.y * q.x;
    }
    double yaw = std::atan2(s, c);
    return {mean - unit(yaw) * mu.x - unit(yaw + pi / 2) * mu.y, yaw};
}

// Synthetic short-range scan of the rear face in 2D. Outliers represent
// clutter. Fit the dominant line and choose the normal pointing away from the sensor.
Pose scan(Pose robot, Pose cart) {
    std::array<V, 24> points;
    V tangent = unit(cart.a + pi / 2);
    for (int i = 0; i < 21; ++i)
        points[i] =
            cart.at(-body / 2 + .0015 * std::sin(3.1 * i + robot.p.x)) + tangent * ((i - 10) * .026);
    points[21] = cart.at(-.3);
    points[22] = cart.at(.4);
    points[23] = cart.p + tangent * .4;
    int best = 0;
    Pose fit{};
    for (int i = 0; i < 24; ++i)
        for (int j = i + 1; j < 24; ++j) {
            V d = points[i] - points[j];
            if (d.norm() < .22)
                continue;
            V normal = {-d.y / d.norm(), d.x / d.norm()};
            if (normal.dot(points[i] - robot.p) < 0)
                normal = normal * (-1);
            V sum{};
            int count = 0;
            for (V q : points)
                if (std::abs(normal.dot(q - points[i])) < .006) {
                    sum = sum + q;
                    ++count;
                }
            if (count > best) {
                best = count;
                fit = {sum * (1. / count) + normal * (body / 2), normal.arg()};
            }
        }
    if (best < 15)
        throw std::runtime_error("Backplane fit failed");
    return fit;
}

} // namespace trolley
