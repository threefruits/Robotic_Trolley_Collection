#include "control.hpp"
#include <iostream>
#include <iomanip>
#include <random>

namespace trolley {
namespace {
Discs working(const Frame &f) {
    Discs d{{f.l.p, base}, {f.f.p, base}};
    double axis = f.stage >= Transfer ? (f.l.p - f.f.p).arg() : 0.;
    for (int j = 0; j < f.count; ++j)
        addCart(d, stackCart(f.l, j, axis));
    if (f.loaded)
        addCart(d, f.f.offset(reach));
    return d;
}
struct Crowd {
    std::array<double, lanes.size()> clock{};
    std::array<int, lanes.size()> sign;
    Crowd() { sign.fill(1); }
    People step(const Frame &f) {
        People poses;
        auto active = working(f);
        for (size_t i = 0; i < lanes.size(); ++i) {
            auto walk = lanes[i];
            auto clearance = [&](double t) {
                V p = walk.sample(t).p;
                double g = 100;
                for (auto d : active)
                    g = std::min(g, dist(p, d.p) - d.r - person);
                return g;
            };
            // Walkers turn back at a blocked aisle. Robots still have to
            // avoid the walkers and the loaded team yields to front crossings.
            double g = clearance(clock[i]);
            if (g < .52 && clearance(clock[i] + sign[i] * dt) < g)
                sign[i] *= -1;
            poses[i] = walk.sample(clock[i]);
            if (sign[i] < 0)
                poses[i].a += pi;
            clock[i] += sign[i] * dt;
        }
        return poses;
    }
};

void measure(Frame &f) {
    auto active = working(f);
    Discs idle;
    for (int i = f.count + int(f.loaded); i < capacity; ++i)
        addCart(idle, carts[i]);
    for (auto d : active) {
        f.fixedGap = std::min(f.fixedGap, gap(d.p, idle) - d.r);
        for (auto h : f.people)
            f.humanGap = std::min(f.humanGap, dist(d.p, h.p) - person - d.r);
    }
    // The gripper's target is contact geometry during insertion. The base
    // must still clear the existing stack and the other robot.
    if (f.stage < Transfer) {
        auto rest = parked(f.count, f.loaded, false);
        f.fixedGap = std::min(f.fixedGap, gap(f.f.p, rest) - base);
        if (f.loaded) {
            if (f.stage == Insert)
                rest = parked(f.count, true, true);
            for (double x : {reach - .30, reach, reach + .30})
                f.fixedGap = std::min(f.fixedGap, gap(f.f.at(x), rest) - cartRadius);
        }
    }
    f.clearance = std::min(f.fixedGap, f.humanGap);
    if (f.stage == Dock)
        f.view = angle((carts[f.count].p - f.f.p).arg() - f.f.a);
}

Pose waypoint(Frame &f, const Route &path) {
    Pose q = f.f, goal = path.back();
    double distance = dist(q.p, goal.p);
    Pose ref = carrot(path, q.p, f.loaded ? 1.25 : 1.48, f.track);
    if (distance < (f.loaded ? 1.27 : 1.53))
        return goal;
    ref.a = (ref.p - q.p).arg();
    return ref;
}
void inspect(const Frame &f) {
    std::cerr << std::fixed << std::setprecision(2) << f.t << " s  " << f.count << "  " << phases[f.stage]
              << "  F " << f.f.p.x << "," << f.f.p.y << "/" << angle(f.f.a) * 180 / pi << "  ref "
              << f.ref.p.x << "," << f.ref.p.y << "/" << angle(f.ref.a) * 180 / pi << "  v,w " << f.uf.v
              << "," << f.uf.w << "  gap " << f.clearance << "  cbf " << f.cbf;
    if (f.stage >= Transfer)
        std::cerr << "  L " << f.l.p.x << "," << f.l.p.y << "  " << angle(f.l.a) * 180 / pi << "  "
                  << f.ul.v << "," << f.ul.w << "  " << modes[f.mode] << "  spacing " << dist(f.l.p, f.f.p);
    std::cerr << "\n";
}
} // namespace

Run simulate(bool verbose, Demo demo) {
    Run run;
    run.demo = demo;
    Controller controller(run);
    // In the single-robot case the fixed receiver occupies the parked leader's footprint.
    // Standalone transport starts at nominal spacing with no prior collection history.
    int n = demo == Demo::Together ? capacity : 0;
    Pose l = leaderStart, r = n ? bay(n) : followerStart;
    Crowd crowd;
    auto tick = [&](Frame &frame) {
        measure(frame);
        if (verbose && (run.frames.empty() || frame.stage != run.frames.back().stage ||
                        frame.mode != run.frames.back().mode || run.frames.size() % 50 == 0))
            inspect(frame);
        if (!(frame.clearance >= -1e-6)) {
            inspect(frame);
            throw std::runtime_error("Collision");
        }
        r = step(r, frame.uf);
        l = step(l, frame.ul);
        run.frames.push_back(std::move(frame));
    };
    auto now = [&](Stage stage, bool loaded) {
        Frame f;
        f.t = run.frames.size() * dt;
        f.l = l;
        f.f = r;
        f.stage = stage;
        f.count = n;
        f.loaded = loaded;
        f.people = crowd.step(f);
        return f;
    };
    while (n < capacity) {
        Pose cart = carts[n];
        // The long-range pose estimate is cached while the trolley is out of view.
        Pose coarse = survey(r, cart, n);
        Pose entry = bay(n + 1).offset(-2.1), station = bay(n + 1);
        auto navigate = [&](Stage stage, Pose goal, bool loaded) {
            auto obs = parked(n, loaded, stage == Insert);
            Route path;
            if (stage == Approach)
                path = gridPlan(r, goal, obs, .52);
            else if (stage == Return)
                path = gridPlan(r, goal, obs, 1.10);
            else
                path = {r, goal};
            int id = run.paths.size();
            run.paths.push_back(path);
            for (int k = 0; k < 1100; ++k) {
                Frame f = now(stage, loaded);
                f.path = id;
                f.target = stage == Approach ? coarse
                           : stage == Dock   ? scan(r, cart)
                                             : station.offset(reach);
                if (stage == Dock)
                    goal = f.target.offset(-reach);
                bool far = stage == Approach || stage == Return;
                f.ref = far ? waypoint(f, path) : goal;
                double lo = -.25, hi = loaded ? .65 : .78, w = loaded ? 1.1 : 1.4;
                if (stage == Dock) {
                    lo = -.14;
                    hi = .26;
                    w = .6;
                }
                if (stage == Insert) {
                    lo = -.18;
                    hi = .38;
                    w = .6;
                }
                if (stage == Reverse) {
                    lo = -.32;
                    hi = 0.;
                    w = .35;
                }
                if (far && dist(r.p, goal.p) > (loaded ? 1.27 : 1.53) &&
                    std::abs(angle(f.ref.a - r.a)) > 1.35)
                    lo = hi = 0.;
                controller.collect(f, obs, lo, hi, w, k == 0);
                tick(f);
                Pose check = stage == Dock ? cart.offset(-reach) : goal;
                double e = dist(r.p, check.p), yaw = std::abs(angle(r.a - check.a));
                if (stage == Approach && e < .16 && yaw < .14)
                    return;
                if (stage == Return && e < .14 && yaw < .075)
                    return;
                if (stage == Reverse && e < .12)
                    return;
                if ((stage == Dock || stage == Insert) && e < .033 && yaw < .036) {
                    double contact = dist(r.at(reach), check.at(reach));
                    if (contact > .045)
                        continue;
                    double &peak = stage == Dock ? run.maxDock : run.maxNest;
                    peak = std::max(peak, contact);
                    run.maxYaw = std::max(run.maxYaw, yaw);
                    return;
                }
            }
            inspect(run.frames.back());
            throw std::runtime_error("Timed out in " + std::string(phases[stage]) + " for cart " +
                                     std::to_string(n + 1));
        };
        navigate(Approach, coarse.offset(-1.76), false);
        navigate(Dock, cart.offset(-reach), false);
        for (int k = 0; k < 7; ++k) {
            auto f = now(Grasp, true);
            f.target = cart;
            tick(f);
        }
        navigate(Return, entry, true);
        navigate(Insert, station, true);
        ++n;
        for (int k = 0; k < 7; ++k) {
            auto f = now(Release, false);
            f.target = station;
            tick(f);
        }
        if (n < capacity)
            navigate(Reverse, station.offset(-1.18), false);
        if (demo == Demo::Single) {
            auto stopped = now(Reverse, false);
            tick(stopped);
            return run;
        }
    }

    Pose origin{(l.p + r.p) * .5, (l.p - r.p).arg()};
    auto path = hybridPlan(origin, destination, run.expanded);
    int id = run.paths.size();
    run.paths.push_back(path);
    Filter ekf(l, r);
    Input lastL{}, lastF{};
    std::mt19937 rng(143);
    std::normal_distribution<double> normal;
    for (int k = 0; k < 1200; ++k) {
        Frame f = now(Transfer, false);
        f.path = id;
        auto update = [&](int j, Pose q, double s) {
            q.p = q.p + V{normal(rng), normal(rng)} * s;
            q.a += s * normal(rng);
            ekf.update(j, q, s);
        };
        if (k % 2 == 0)
            update(0, l, .008);
        if (k % 3 == 0)
            update(1, r, .008);
        update(2, {l.p - r.p, l.a - r.a}, .003);
        f.estimateError = std::max(dist(ekf.l().p, l.p), dist(ekf.f().p, r.p));
        double speed = std::max(std::abs(lastL.v), std::abs(lastF.v));
        f.mode = behavior(ekf.l(), f.people, speed);
        V center = (ekf.l().p + ekf.f().p) * .5;
        f.ref = carrot(path, center, f.mode == Limited ? .58 : 1.21, f.track);
        f.target = destination;
        if (dist(center, destination.p) < .22) {
            f.mode = speed < .003 ? Waiting : Braking;
            if (speed < .003) {
                f.stage = Done;
                tick(f);
                return run;
            }
        }
        controller.convoy(f, ekf.l(), ekf.f(), lastL, lastF, k == 0);
        lastL = f.ul;
        lastF = f.uf;
        ekf.predict(lastL, lastF);
        tick(f);
    }
    throw std::runtime_error("Transport timeout");
}

void validate(const Run &run) {
    auto require = [](bool ok, const std::string &msg) {
        if (!ok)
            throw std::runtime_error("Invariant failed: " + msg);
    };
    const bool single = run.demo == Demo::Single, together = run.demo == Demo::Together;
    require(!run.frames.empty() && run.frames.back().stage == (single ? Reverse : Done), "completion");
    std::vector<Stage> sequence, observed;
    const int initial = together ? capacity : 0, expected = single ? 1 : capacity;
    for (int i = initial; i < expected; ++i) {
        for (Stage s : {Approach, Dock, Grasp, Return, Insert, Release})
            sequence.push_back(s);
        if (i + 1 < capacity)
            sequence.push_back(Reverse);
    }
    if (!single)
        sequence.insert(sequence.end(), {Transfer, Done});
    int modesSeen = 0, count = initial;
    auto checkPose = [&](Pose p, Pose q) {
        require(dist(p.p, q.p) < 1e-8 && std::abs(angle(p.a - q.a)) < 1e-8, "unicycle step");
    };
    const Frame *prev = nullptr;
    checkPose(run.frames.front().l, leaderStart);
    checkPose(run.frames.front().f, together ? bay(capacity) : followerStart);
    for (const Frame &f : run.frames) {
        if (!prev || prev->stage != f.stage) {
            observed.push_back(f.stage);
            if (f.stage == Grasp) {
                require(dist(f.f.at(reach), carts.at(count).p) < .0451, "grasp error");
                require(std::abs(angle(f.f.a - carts.at(count).a)) < .0361, "grasp angle");
            }
            if (f.stage == Release) {
                require(dist(f.f.at(reach), bay(++count).at(reach)) < .0451, "insertion error");
                require(std::abs(angle(f.f.a)) < .0361, "insertion angle");
            }
        }
        require(f.count == count && f.count <= capacity, "one handoff per cycle");
        require(f.loaded == (f.stage == Grasp || f.stage == Return || f.stage == Insert), "payload state");
        require(f.clearance > 0, "collision at t=" + std::to_string(f.t));
        require(f.cbf >= -1e-5, "first-step obstacle CBF");
        for (size_t i = 0; i < lanes.size(); ++i) {
            require(wallGap(f.people[i].p) > person, "pedestrian vs layout");
            for (size_t j = 0; j < i; ++j)
                require(dist(f.people[i].p, f.people[j].p) > 2 * person, "pedestrian vs pedestrian");
            for (int j = count + f.loaded; j < capacity; ++j)
                for (double dx : {-.3, 0., .3})
                    require(dist(f.people[i].p, carts[j].at(dx)) > person + cartRadius,
                            "pedestrian vs parked cart");
        }
        if (f.stage == Dock) {
            require(std::abs(f.view) <= pi / 6, "field of view");
            auto h = [&](Pose p) { return std::cos((f.target.p - p.p).arg() - p.a) - std::cos(pi / 6); };
            require(h(step(f.f, f.uf)) - .7 * h(f.f) + f.slack >= -1e-5, "first-step view CBF");
        }
        if (f.stage < Transfer) {
            checkPose(f.l, leaderStart);
            require(std::abs(f.uf.v) <= .78001 && std::abs(f.uf.w) <= 1.40001, "single input bounds");
        } else {
            require(f.count == capacity, "departure before tenth trolley");
            if (f.stage == Transfer)
                modesSeen |= 1 << int(f.mode);
            require(std::abs(dist(f.l.p, f.f.p) - ell) < .06, "queue length");
            require(std::abs(f.ul.v) <= .60001 && std::abs(f.uf.v) <= .70001 &&
                        std::max(std::abs(f.ul.w), std::abs(f.uf.w)) <= .85001,
                    "pair input bounds");
            const Input lastL = prev ? prev->ul : Input{}, lastF = prev ? prev->uf : Input{};
            require(std::abs(f.ul.v - lastL.v) <= .05001 && std::abs(f.uf.v - lastF.v) <= .06001 &&
                        std::abs(f.ul.w - lastL.w) <= .14001 && std::abs(f.uf.w - lastF.w) <= .14001,
                    "input slew");
            if (f.mode == Waiting)
                require(std::abs(f.uf.v) + std::abs(f.ul.v) < .0001, "waiting");
            double axis = (f.l.p - f.f.p).arg();
            require(std::max(std::abs(angle(f.l.a - axis)), std::abs(angle(f.f.a - axis))) < rad(45),
                    "gripper angles");
        }
        if (prev) {
            checkPose(step(prev->l, prev->ul), f.l);
            checkPose(step(prev->f, prev->uf), f.f);
            // Independently inspect swept geometry every 2 cm or less of base travel.
            Frame mid = *prev;
            for (int j = 1; j <= 5; ++j) {
                double t = j * .2;
                mid.l = step(prev->l, {prev->ul.v * t, prev->ul.w * t});
                mid.f = step(prev->f, {prev->uf.v * t, prev->uf.w * t});
                for (size_t h = 0; h < lanes.size(); ++h) {
                    V d = f.people[h].p - prev->people[h].p;
                    require(d.norm() <= lanes[h].speed * dt + 1e-6, "pedestrian continuity");
                    mid.people[h].p = prev->people[h].p + d * t;
                }
                mid.humanGap = mid.fixedGap = 100;
                measure(mid);
                require(mid.clearance > 0, "inter-sample collision");
            }
        }
        prev = &f;
    }
    require(observed == sequence && count == expected, "mission state order");
    const Frame &end = run.frames.back();
    if (single) {
        require(dist(end.f.p, bay(1).offset(-1.18).p) < .12 && end.uf.v == 0 && end.uf.w == 0,
                "follower clear of receiver");
        return;
    }
    require(modesSeen == 15, "all transport modes");
    require(dist((end.l.p + end.f.p) * .5, destination.p) < .30, "goal region");
}
} // namespace trolley
