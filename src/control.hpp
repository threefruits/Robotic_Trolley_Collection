#pragma once
#include "world.hpp"
#include "acados_solver_collect.h"
#include "acados_solver_convoy.h"

namespace trolley {
class Controller {
    collect_solver_capsule *solo = collect_acados_create_capsule();
    convoy_solver_capsule *pair = convoy_acados_create_capsule();
    Run &result;

  public:
    explicit Controller(Run &);
    ~Controller();
    Controller(const Controller &) = delete;
    Controller &operator=(const Controller &) = delete;
    void collect(Frame &f, const Discs &obs, double lo, double hi, double wmax, bool start);
    void convoy(Frame &f, Pose l, Pose r, Input lastL, Input lastF, bool start);
};

class Filter {
    using Mat = std::array<std::array<double, 6>, 6>;
    Mat cov{};
    std::array<double, 6> x{};
    void measure(int axis, int sensor, double value, double sigma);

  public:
    Filter(Pose l, Pose f);
    Pose l() const { return {{x[0], x[1]}, x[2]}; }
    Pose f() const { return {{x[3], x[4]}, x[5]}; }
    void predict(Input ul, Input uf);
    void update(int sensor, Pose reading, double sigma);
};
} // namespace trolley
