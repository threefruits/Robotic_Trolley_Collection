#include "world.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace fs = std::filesystem;
using namespace trolley;
namespace {
const char *demoName(Demo demo) {
    return demo == Demo::Single ? "single" : demo == Demo::Together ? "together" : "pipeline";
}

template <class Range, class F> void list(std::ostream &out, const Range &range, F write) {
    bool comma = false;
    out << "[";
    for (const auto &item : range) {
        if (comma)
            out << ",";
        write(item);
        comma = true;
    }
    out << "]";
}

// Keep replay data independent of the renderer and the source checkout.
void writeReplay(const fs::path &file, const Run &r) {
    std::ofstream o(file);
    o.exceptions(std::ios::badbit | std::ios::failbit);
    auto point = [&](V p) { o << '[' << p.x << ',' << p.y << ']'; };
    auto pose = [&](Pose q) { o << '[' << q.p.x << ',' << q.p.y << ',' << q.a << ']'; };
    o << std::fixed << std::setprecision(5) << std::boolalpha;
    o << R"({"demo":)" << std::quoted(demoName(r.demo)) << R"(,"dt":)" << dt << R"(,"pitch":)" << pitch
      << R"(,"reach":)" << reach << R"(,"goal":)";
    pose(destination);
    o << R"(,"boxes":)";
    list(o, layout,
         [&](Box b) { o << '[' << b.x << ',' << b.y << ',' << b.w << ',' << b.h << ',' << b.kind << ']'; });
    o << R"(,"carts":)";
    list(o, carts, pose);
    o << R"(,"paths":)";
    list(o, r.paths, [&](const Route &path) { list(o, path, pose); });
    o << R"(,"frames":)";
    list(o, r.frames, [&](const Frame &f) {
        o << '\n'
          << R"({"stage":)" << std::quoted(phases[f.stage]) << R"(,"mode":)" << std::quoted(modes[f.mode])
          << R"(,"count":)" << f.count << R"(,"loaded":)" << f.loaded << R"(,"path":)" << f.path;
        o << R"(,"leader":)";
        pose(f.l);
        o << R"(,"follower":)";
        pose(f.f);
        o << R"(,"people":)";
        list(o, f.people, pose);
        o << R"(,"followerPlan":)";
        list(o, f.prediction, point);
        o << R"(,"leaderPlan":)";
        list(o, f.leadPrediction, point);
        o << '}';
    });
    o << "}\n";
}

void csv(const fs::path &file, const Run &r) {
    std::ofstream o(file);
    o.exceptions(std::ios::badbit | std::ios::failbit);
    o << "t_s,stage,mode,stacked,carrying,xL,yL,yawL,xF,yF,yawF,vL,wL,vF,wF,ref_x,ref_y,ref_yaw,"
         "person_gap_m,fixed_gap_m,view_rad,min_cbf_m2,slack,spacing_error_m,phiL_rad,phiF_rad,cross_track_"
         "m,ekf_max_error_m";
    for (size_t j = 1; j <= lanes.size(); ++j)
        o << ",ped" << j << "_x,ped" << j << "_y";
    o << '\n' << std::fixed << std::setprecision(7);
    auto pose = [&](Pose p) { o << ',' << p.p.x << ',' << p.p.y << ',' << p.a; };
    for (const auto &f : r.frames) {
        o << f.t << ',' << (f.stage == Release && f.count == capacity ? "Couple" : phases[f.stage]) << ',';
        if (f.stage >= Transfer)
            o << modes[f.mode];
        o << ',' << f.count << ',' << f.loaded;
        pose(f.l);
        pose(f.f);
        o << ',' << f.ul.v << ',' << f.ul.w << ',' << f.uf.v << ',' << f.uf.w;
        if (f.path >= 0)
            pose(f.ref);
        else
            o << ",,,";
        o << ',' << f.humanGap << ',' << f.fixedGap << ',';
        if (f.stage == Dock)
            o << f.view;
        o << ',';
        if (f.stage < Transfer && f.path >= 0)
            o << f.cbf;
        o << ',';
        if (f.stage == Dock || f.stage == Transfer)
            o << f.slack;
        if (f.stage >= Transfer) {
            double a = (f.l.p - f.f.p).arg();
            o << ',' << dist(f.l.p, f.f.p) - ell << ',' << angle(f.l.a - a) << ',' << angle(f.f.a - a)
              << ',' << f.track << ',' << f.estimateError;
        } else
            o << ",,,,,";
        for (auto h : f.people)
            o << ',' << h.p.x << ',' << h.p.y;
        o << '\n';
    }
}
std::string metrics(const Run &run) {
    double human = 100, fixed = 100, view = 0, peak = 0, mean = 0, track = 0, bearing = 0, started = 0,
           wait = 0;
    int m = 0, stops = 0;
    bool waiting = false;
    for (auto &f : run.frames) {
        human = std::min(human, f.humanGap);
        fixed = std::min(fixed, f.fixedGap);
        view = std::max(view, std::abs(f.view));
        if (f.stage != Transfer)
            continue;
        double e = std::abs(dist(f.l.p, f.f.p) - ell);
        if (m++ == 0)
            started = f.t;
        peak = std::max(peak, e);
        mean += e;
        track += f.track;
        double axis = (f.l.p - f.f.p).arg();
        bearing = std::max({bearing, std::abs(angle(f.l.a - axis)), std::abs(angle(f.f.a - axis))});
        if (f.mode == Waiting) {
            wait += dt;
            if (!waiting)
                ++stops;
        }
        waiting = f.mode == Waiting;
    }
    const auto &end = run.frames.back();
    std::ostringstream o;
    o << std::fixed << std::setprecision(6) << "{\n  \"stacked\": " << end.count
      << ",\n  \"duration_s\": " << end.t;
    if (m)
        o << ",\n  \"transport_start_s\": " << started;
    o << ",\n  \"min_pedestrian_gap_m\": " << human << ",\n  \"min_fixed_gap_m\": " << fixed;
    if (run.demo != Demo::Together)
        o << ",\n  \"max_grasp_error_m\": " << run.maxDock
          << ",\n  \"max_insertion_error_m\": " << run.maxNest
          << ",\n  \"max_contact_yaw_deg\": " << run.maxYaw / rad(1)
          << ",\n  \"max_docking_view_deg\": " << view / rad(1)
          << ",\n  \"min_obstacle_cbf_m2\": " << run.minCbf;
    if (m)
        o << ",\n  \"nominal_separation_m\": " << ell << ",\n  \"mean_abs_spacing_error_m\": " << mean / m
          << ",\n  \"max_abs_spacing_error_m\": " << peak << ",\n  \"mean_cross_track_m\": " << track / m
          << ",\n  \"max_abs_bearing_deg\": " << bearing / rad(1) << ",\n  \"wait_events\": " << stops
          << ",\n  \"waiting_s\": " << wait
          << ",\n  \"goal_error_m\": " << dist((end.l.p + end.f.p) * .5, destination.p)
          << ",\n  \"hybrid_astar_expansions\": " << run.expanded;
    o << ",\n  \"acados_calls\": " << run.solves << ",\n  \"cold_retries\": " << run.retries << "\n}\n";
    return o.str();
}
} // namespace
int main(int argc, char **argv) {
    try {
        bool verbose = false, verify = false;
        fs::path out;
        Demo demo = Demo::Pipeline;
        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            if (a == "--trace")
                verbose = true;
            else if (a == "--verify")
                verify = true;
            else if (a == "--output" && i + 1 < argc)
                out = argv[++i];
            else if (a == "--demo" && i + 1 < argc) {
                std::string name = argv[++i];
                if (name == "single")
                    demo = Demo::Single;
                else if (name == "together")
                    demo = Demo::Together;
                else if (name == "pipeline")
                    demo = Demo::Pipeline;
                else
                    throw std::runtime_error("Unknown demo " + name);
            } else if (a == "--help") {
                std::cout
                    << "trolley [--demo single|together|pipeline] [--output DIR] [--trace] [--verify]\n";
                return 0;
            } else
                throw std::runtime_error("Unknown or incomplete option " + a);
        }
        if (out.empty()) {
            out = "output";
            if (demo != Demo::Pipeline)
                out /= demoName(demo);
        }
        auto r = simulate(verbose, demo);
        validate(r);
        std::string report = metrics(r);
        std::cout << report;
        if (!verify) {
            fs::create_directories(out);
            csv(out / "trajectory.csv", r);
            std::ofstream summary(out / "metrics.json");
            summary.exceptions(std::ios::badbit | std::ios::failbit);
            summary << report;
            writeReplay(out / "replay.json", r);
            std::cout << "Replay data saved to " << fs::absolute(out / "replay.json") << '\n';
        }
    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
