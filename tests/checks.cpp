#include "control.hpp"
#include "collect_constraints/collect_constraints.h"
#include "convoy_constraints/convoy_constraints.h"
#include "convoy_cost/convoy_cost.h"
#include "convoy_model/convoy_model.h"
#include <iostream>
using namespace trolley;
int main() {
    auto check = [](bool ok, const char *msg) {
        if (!ok)
            throw std::runtime_error(msg);
    };
    auto eq = [](double a, double b) { return std::abs(a - b) < 1e-8; };
    // Evaluate the generated C functions independently of the closed-loop test.
    // CasADi SX emits scalar temporaries for these functions, with no workspace.
    {
        double x[] = {3., 4., .1, 0., 0., .4, .2, .1, .24, -.1};
        double u[] = {.25, .05, .22, 0., .03}, length = 4.98;
        const double *in[] = {x, u, nullptr, &length, &length};
        double out[16] = {};
        double *y[] = {out};
        convoy_dyn_disc_phi_fun(in, y, nullptr, nullptr, nullptr);
        check(eq(out[0], 3. + dt * .25 * std::cos(.1)) && eq(out[1], 4. + dt * .25 * std::sin(.1)) &&
                  eq(out[2], .105) && eq(out[3], dt * .22 * std::cos(.4)) &&
                  eq(out[4], dt * .22 * std::sin(.4)) && eq(out[5], .4) && eq(out[6], .25) &&
                  eq(out[9], 0.),
              "transport (3)");
        convoy_cost_y_fun(in, y, nullptr, nullptr, nullptr);
        check(eq(out[0], 25. - length * length) && eq(out[1], .4 - std::atan2(4., 3.)) && eq(out[6], .03),
              "transport (5),(9)");
        convoy_cost_y_e_fun(in, y, nullptr, nullptr, nullptr);
        check(eq(out[0], 3.) && eq(out[1], 4.) && eq(out[2], 0.) && eq(out[3], 0.), "transport (7)");
        convoy_constr_h_0_fun(in, y, nullptr, nullptr, nullptr);
        check(eq(out[0], .01) && eq(out[1], .05) && eq(out[2], .05) && eq(out[3], -.05) &&
                  eq(out[4], -.02) && eq(out[5], .1),
              "transport (6d) and slew");
    }
    {
        double x[] = {0., 0., 0.}, u[] = {.4, .2, -.025};
        double p[COLLECT_NP] = {1., 0., 1., .32, 2., 0., .8, 0.};
        const double *in[] = {x, u, nullptr, p};
        double out[COLLECT_NH] = {};
        double *y[] = {out};
        collect_constr_h_0_fun(in, y, nullptr, nullptr, nullptr);
        check(eq(out[0], std::cos(.02) - std::cos(pi / 6) - .7 * (1. - std::cos(pi / 6)) + .025),
              "collection (4),(7f)");
        check(eq(out[1], sq(1.96) - sq(.8) - .68 * (4. - sq(.8))), "collection (3),(5)");
    }
    Pose a{{1, 2}, pi / 2}, b = step(a, {.6, -.2});
    check(eq(b.p.x, 1) && eq(b.p.y, 2.06) && eq(b.a, pi / 2 - .02), "Euler model");
    check(eq(separation(5) - 2 * coupling, 1.98) && eq(separation(8) - 2 * coupling, 2.56),
          "stack calibration");
    for (int i = 1; i <= capacity; ++i)
        check(dist(bay(i).at(reach), stackCart(leaderStart, i - 1, 0).p) < 1e-8, "nest geometry");
    auto g = bicycle({{0, 0}, 0}, rad(25), -rad(25), .125);
    check(eq(g.p.x, .125) && eq(g.p.y, 0) && eq(g.a, .25 * std::tan(rad(25)) / ell), "bicycle");
    check(!fits({{18.9, 8}, 0}, .4), "long footprint hits obstacle at head");
    People people;
    people.fill({{20, 20}, 0});
    Pose q{{0, 0}, 0};
    check(behavior(q, people, .4) == Navigation, "no pedestrians");
    people[0] = {{0, 2}, 0};
    check(behavior(q, people, .4) == Limited, "side");
    people[1] = {{1, 0}, 0};
    check(behavior(q, people, .4) == Braking && behavior(q, people, 0) == Waiting, "front priority");
    Filter ekf({{4, 0}, 0}, {{0, 0}, 0});
    ekf.predict({.5, 0}, {.5, 0});
    ekf.update(2, {{3.9, 0}, 0}, .001);
    check(ekf.l().p.x < 4.05 && ekf.f().p.x > .05 && eq(ekf.l().p.x + ekf.f().p.x, 4.1), "relative EKF");
    for (int i = 0; i < capacity; ++i) {
        Pose c = carts[i], est = survey(followerStart, c, i), lidar = scan(c.offset(-1.4), c);
        check(dist(c.p, est.p) < .15 && std::abs(angle(est.a - c.a)) < .16, "projection");
        check(dist(c.p, lidar.p) < .01 && std::abs(angle(lidar.a - c.a)) < .02, "scan");
    }
    // A nearby disk on the straight route should activate the CBF.
    Run run;
    Controller controller(run);
    Frame free;
    free.f = {{6, 8}, 0};
    free.ref = {{7.4, 8}, 0};
    free.people.fill({{24, 12}, 0});
    Frame blocked = free;
    controller.collect(free, {}, -.2, .75, 1.4, true);
    controller.collect(blocked, {{{6.71, 8}, .33}}, -.2, .75, 1.4, true);
    check(free.uf.v > .45 && blocked.uf.v < .1 && blocked.cbf >= -1e-6, "CBF intervention");
    std::cout << "All model checks passed\n";
}
