#include "control.hpp"

namespace trolley {
static_assert(COLLECT_N == N && CONVOY_N == N && COLLECT_NH0 == 11 && CONVOY_NH0 == 6);
namespace {
template <class T> void bound(T *s, int k, const char *name, double *val) {
    ocp_nlp_constraints_model_set(s->nlp_config, s->nlp_dims, s->nlp_in, s->nlp_out, k, name, val);
}
template <class T> void fix(T *s, double *x, double *ref) {
    bound(s, 0, "lbx", x);
    bound(s, 0, "ubx", x);
    ocp_nlp_cost_model_set(s->nlp_config, s->nlp_dims, s->nlp_in, N, "yref", ref);
}
template <class T> void guess(T *s, int i, const char *key, double *val) {
    ocp_nlp_out_set(s->nlp_config, s->nlp_dims, s->nlp_out, s->nlp_in, i, key, val);
}
template <class T> void read(T *s, int i, const char *key, double *val) {
    ocp_nlp_out_get(s->nlp_config, s->nlp_dims, s->nlp_out, i, key, val);
}
struct Barrier {
    V p;
    double r, off, gap;
};
std::vector<Barrier> barriers(const Frame &f, const Discs &obs) {
    std::vector<Barrier> candidates;
    for (double off : {0., reach - .30, reach, reach + .30}) {
        if (off > 0 && !f.loaded)
            break;
        double rad = off == 0 ? base : cartRadius;
        V p = f.f.at(off);
        auto add = [&](V q, double r) {
            if (dist(q, p) < 3.6 + r)
                candidates.push_back({q, r + rad, off, dist(q, p) - rad - r});
        };
        for (auto box : layout)
            add(box.nearest(p), .05);
        for (auto o : obs)
            add(o.p, o.r + .028);
        for (auto h : f.people)
            add(h.p, person + .24);
    }
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Barrier &a, const Barrier &b) { return a.gap < b.gap; });
    candidates.resize((COLLECT_NP - 4) / 4, {{-10, -10}, 0, 0, 50});
    return candidates;
}
} // namespace

Controller::Controller(Run &run) : result(run) {
    if (collect_acados_create(solo) || convoy_acados_create(pair))
        throw std::runtime_error("acados initialization failed");
}
Controller::~Controller() {
    collect_acados_free(solo);
    collect_acados_free_capsule(solo);
    convoy_acados_free(pair);
    convoy_acados_free_capsule(pair);
}

void Controller::collect(Frame &f, const Discs &obs, double lo, double hi, double wmax, bool start) {
    auto s = solo;
    Pose q = f.f;
    const bool dock = f.stage == Dock;
    auto circles = barriers(f, obs);
    double lower[] = {lo, -wmax, dock ? -2. : 0.}, upper[] = {hi, wmax, 0.};
    double init[] = {q.p.x, q.p.y, q.a}, ref[] = {f.ref.p.x, f.ref.p.y, q.a + angle(f.ref.a - q.a)};
    constexpr double lambda = .32;
    double params[COLLECT_NP] = {f.target.p.x, f.target.p.y, double(dock), lambda};
    int j = 4;
    for (auto b : circles) {
        params[j++] = b.p.x;
        params[j++] = b.p.y;
        params[j++] = b.r;
        params[j++] = b.off;
    }
    fix(s, init, ref);
    for (int i = 0; i < N; ++i) {
        bound(s, i, "lbu", lower);
        bound(s, i, "ubu", upper);
        collect_acados_update_params(s, i, params, COLLECT_NP);
    }
    auto seed = [&]() {
        double zero[3] = {};
        for (int i = 0; i <= N; ++i) {
            guess(s, i, "x", init);
            if (i < N)
                guess(s, i, "u", zero);
        }
    };
    if (start)
        seed();
    else {
        // Warm start by shifting the last solution.
        double x[3], u[3];
        for (int i = 0; i < N; ++i) {
            read(s, i + 1, "x", x);
            guess(s, i, "x", x);
            if (i < N - 1) {
                read(s, i + 1, "u", u);
                guess(s, i, "u", u);
            }
        }
    }
    auto solve = [&](int passes) {
        for (int j = 0; j < passes; ++j) {
            ++result.solves;
            if (collect_acados_solve(s))
                return false;
        }
        return true;
    };
    if (!solve(start ? 4 : 1)) {
        ++result.retries;
        collect_acados_reset(s, 1, 0, 0, 0);
        seed();
        if (!solve(2))
            throw std::runtime_error("Infeasible collection QP at " + std::to_string(f.t) + " margin " +
                                     std::to_string(circles[0].gap));
    }
    double u[3];
    read(s, 0, "u", u);
    f.uf = {u[0], u[1]};
    f.slack = -u[2];
    // Verify the first nonlinear inequality on the actual Euler successor.
    auto margin = [&](Input cmd) {
        Pose next = step(q, cmd);
        double m = 100.;
        for (auto b : circles) {
            auto h = [&](Pose t) {
                V d = t.at(b.off) - b.p;
                return d.dot(d) - sq(b.r);
            };
            m = std::min(m, h(next) - (1. - lambda) * h(q));
        }
        return m;
    };
    f.cbf = margin(f.uf);
    if (f.cbf < -1e-5) {
        if (!solve(2))
            throw std::runtime_error("CBF refinement failed");
        read(s, 0, "u", u);
        f.uf = {u[0], u[1]};
        f.slack = -u[2];
        f.cbf = margin(f.uf);
    }
    result.minCbf = std::min(result.minCbf, f.cbf);
    for (int i = 2; i <= N; i += 2) {
        double x[3];
        read(s, i, "x", x);
        f.prediction.push_back({x[0], x[1]});
    }
}

void Controller::convoy(Frame &f, Pose l, Pose r, Input lastL, Input lastF, bool start) {
    auto s = pair;
    V p = f.ref.at(ell / 2), q = f.ref.at(-ell / 2);
    double end[] = {p.x, p.y, q.x, q.y};
    double init[] = {l.p.x, l.p.y, l.a, r.p.x, r.p.y, r.a, lastL.v, lastL.w, lastF.v, lastF.w};
    fix(s, init, end);
    const double scale = f.mode == Navigation ? 1. : f.mode == Limited ? .45 : 0.;
    double length = ell;
    for (int i = 0; i < N; ++i) {
        // Feasible, shrinking speed envelopes implement braking with slew limits.
        double stopSteps = std::max({1., std::abs(lastL.v) / .049, std::abs(lastF.v) / .059});
        double ratio = std::max(0., 1. - (i + 1) / stopSteps);
        double vl = std::max(.60 * scale, std::abs(lastL.v) * ratio);
        double vf = std::max(.70 * scale, std::abs(lastF.v) * ratio);
        double wl = std::max(scale > 0 ? .85 : 0., std::abs(lastL.w) - .139 * (i + 1));
        double wf = std::max(scale > 0 ? .85 : 0., std::abs(lastF.w) - .139 * (i + 1));
        double lo[] = {-vl, -wl, -vf, -wf, 0.}, hi[] = {vl, wl, vf, wf, 1.};
        bound(s, i, "lbu", lo);
        bound(s, i, "ubu", hi);
        convoy_acados_update_params(s, i, &length, 1);
        if (start) {
            double zero[5] = {};
            guess(s, i, "x", init);
            guess(s, i, "u", zero);
        } else {
            double x[10], u[5];
            read(s, i + 1, "x", x);
            guess(s, i, "x", x);
            if (i < N - 1) {
                read(s, i + 1, "u", u);
                guess(s, i, "u", u);
            }
        }
    }
    if (start)
        guess(s, N, "x", init);
    for (int j = 0; j < (start ? 5 : 2); ++j) {
        ++result.solves;
        int status = convoy_acados_solve(s);
        if (status)
            throw std::runtime_error("acados convoy status " + std::to_string(status) + " at " +
                                     std::to_string(f.t));
    }
    double u[5];
    read(s, 0, "u", u);
    f.ul = {u[0], u[1]};
    f.uf = {u[2], u[3]};
    f.slack = u[4];
    for (int k = 2; k <= N; k += 2) {
        double x[10];
        read(s, k, "x", x);
        f.leadPrediction.push_back({x[0], x[1]});
        f.prediction.push_back({x[3], x[4]});
    }
}

// EKF of (11). Diagonal sensor covariance allows a sequence of scalar
// corrections. Sensor 2 measures L-F, so it also couples the two covariances.
Filter::Filter(Pose l, Pose r) : x{l.p.x, l.p.y, l.a, r.p.x, r.p.y, r.a} {
    for (int i = 0; i < 6; ++i)
        cov[i][i] = 1e-4;
}
void Filter::predict(Input ul, Input uf) {
    Mat A{}, ap{}, next{};
    for (int i = 0; i < 6; ++i)
        A[i][i] = 1;
    int i = 0;
    for (Input u : {ul, uf}) {
        V dp = unit(x[i + 2]) * (u.v * dt);
        A[i][i + 2] = -dp.y;
        A[i + 1][i + 2] = dp.x;
        x[i] += dp.x;
        x[i + 1] += dp.y;
        x[i + 2] += dt * u.w;
        i += 3;
    }
    for (int j = 0; j < 6; ++j)
        for (int k = 0; k < 6; ++k)
            for (int h = 0; h < 6; ++h)
                ap[j][k] += A[j][h] * cov[h][k];
    for (int j = 0; j < 6; ++j)
        for (int k = 0; k < 6; ++k) {
            for (int h = 0; h < 6; ++h)
                next[j][k] += ap[j][h] * A[k][h];
            if (j == k)
                next[j][k] += 1e-6;
        }
    cov = next;
}
void Filter::measure(int axis, int sensor, double z, double sigma) {
    int a = axis, b = axis + 3;
    double l = sensor == 1 ? 0. : 1., r = sensor == 0 ? 0. : (sensor == 1 ? 1. : -1.);
    double residual = z - l * x[a] - r * x[b];
    if (axis == 2)
        residual = angle(residual);
    double ph[6];
    for (int i = 0; i < 6; ++i)
        ph[i] = cov[i][a] * l + cov[i][b] * r;
    double S = l * ph[a] + r * ph[b] + sigma * sigma;
    for (int i = 0; i < 6; ++i) {
        x[i] += ph[i] * residual / S;
        for (int j = 0; j < 6; ++j)
            cov[i][j] -= ph[i] * ph[j] / S;
    }
}
void Filter::update(int s, Pose z, double sigma) {
    measure(0, s, z.p.x, sigma);
    measure(1, s, z.p.y, sigma);
    measure(2, s, z.a, sigma);
}
} // namespace trolley
