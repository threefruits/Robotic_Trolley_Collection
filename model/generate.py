"""Generate the two discrete acados OCPs. Only used at CMake configure time."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import casadi as ca
from acados_template import AcadosOcp, AcadosOcpSolver

DT, N = 0.1, 20
SLOTS = 10


def step(q, u):
    return q + DT * ca.vertcat(u[0]*ca.cos(q[2]), u[0]*ca.sin(q[2]), u[1])


def build(name, nx, bounds, params):
    ocp = AcadosOcp()
    m, c, opts = ocp.model, ocp.constraints, ocp.solver_options
    m.name = ocp.name = name
    m.x = ca.SX.sym('x', nx)
    m.u = ca.SX.sym('u', len(bounds))
    m.p = ca.SX.sym('p', params)
    ocp.parameter_values = np.zeros(params)
    c.x0 = np.zeros(nx)
    # Workspace X for the base centers. Local CBFs and/or inflated global
    # footprints provide the tighter internal clearances.
    robots = 1 if nx == 3 else 2
    c.idxbx = c.idxbx_e = np.array([3*j+i for j in range(robots) for i in (0, 1)])
    c.lbx = c.lbx_e = np.tile([.57, .57], robots)
    c.ubx = c.ubx_e = np.tile([33.43, 15.43], robots)
    c.idxbu = np.arange(len(bounds))
    c.lbu, c.ubu = np.array(bounds, dtype=float).T
    opts.N_horizon, opts.tf = N, N*DT
    opts.integrator_type = 'DISCRETE'
    opts.cost_scaling = np.ones(N+1)  # Discrete sums, no automatic factor of DT.
    opts.nlp_solver_type = 'SQP_RTI'
    opts.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    opts.qp_solver_cond_N = 5
    opts.qp_solver_iter_max = 70
    opts.hessian_approx = 'GAUSS_NEWTON'
    opts.levenberg_marquardt = .95 if name == "collect" else .01
    ocp.code_gen_options.code_export_directory = name
    ocp.code_gen_options.json_file = name+'.json'
    return ocp


def emit(ocp, stage, weights, end, terminal_weights, h, lb, ub):
    m, c, cost = ocp.model, ocp.constraints, ocp.cost
    cost.cost_type = cost.cost_type_e = 'NONLINEAR_LS'
    m.cost_y_expr, m.cost_y_expr_e = stage, end
    cost.W, cost.W_e = np.diag(weights), np.diag(terminal_weights)
    cost.yref, cost.yref_e = np.zeros(len(weights)), np.zeros(len(terminal_weights))
    m.con_h_expr = ca.vertcat(*h)
    c.lh, c.uh = np.array(lb, dtype=float), np.array(ub, dtype=float)
    m.con_h_expr_0 = m.con_h_expr
    c.lh_0, c.uh_0 = c.lh, c.uh
    AcadosOcpSolver.generate(ocp, verbose=False)


def collection():
    # Xiao et al. 2110.06648, (2)-(7). a=0 fixes delta=0 and drops the FoV row.
    ocp = build('collect', 3, [(-0.32, .78), (-1.4, 1.4), (-2., 0.)], 4+4*SLOTS)
    m = ocp.model
    x, u, p = m.x, m.u, m.p
    nxt = m.disc_dyn_expr = step(x, u)
    def forward(q):
        return ca.vertcat(ca.cos(q[2]), ca.sin(q[2]))

    def view(q):
        d = p[0:2] - q[0:2]
        return ca.dot(d, forward(q))/ca.sqrt(ca.sumsqr(d)+1e-12) - np.cos(np.pi/6)

    h = [p[2]*(view(nxt) - (1.-.3)*view(x)) - u[2] + (1.-p[2])]
    for i in range(SLOTS):
        j = 4+4*i
        def barrier(q):
            # Offset 0 for the base or a point on the carried trolley's axis.
            return ca.sumsqr(q[0:2] + p[j+3]*forward(q) - p[j:j+2]) - p[j+2]**2
        h.append(barrier(nxt) - (1.-p[3])*barrier(x))
    # acados uses 1/2 times the weighted squared norm.
    emit(ocp, u, [0.65, .21, 4000.], x, [170., 170., 24.],
         h, [0.]*len(h), [1e6]*len(h))


def transport():
    # Xia et al. 2303.06624, (1)-(9). Last four states store the previous
    # physical inputs for exact inter-stage slew bounds. u[4] is epsilon.
    ocp = build('convoy', 10, [(-.6,.6),(-.85,.85),(-.7,.7),(-.85,.85),(0.,1.)], 1)
    m = ocp.model
    x, u, length = m.x, m.u, m.p[0]
    m.disc_dyn_expr = ca.vertcat(step(x[:3], u[:2]), step(x[3:6], u[2:4]), u[:4])
    d = x[:2] - x[3:5]
    r2 = ca.sumsqr(d)
    r = ca.sqrt(r2+1e-16)
    phi = x[5] - ca.atan2(d[1], d[0])
    phi = ca.atan2(ca.sin(phi), ca.cos(phi))
    stage = ca.vertcat(r2-length**2, phi, u)
    end = ca.vertcat(x[:2], x[3:5])
    h = [u[4]-(r-length), u[4]+(r-length), u[:4]-x[6:]]
    inc = [.05, .14, .06, .14]
    # Factor of 2 because this paper uses ||x||_A^2 = x^T A x.
    emit(ocp, stage, 2*np.array([8., .085, .85, .48, .85, .48, 450.]),
         end, [220.]*4, h, [0.,0.]+[-v for v in inc], [1e6,1e6]+inc)


if __name__ == '__main__':
    # v0.6.2 launches the renderer without quoting its executable path.
    with TemporaryDirectory() as folder:
        renderer = Path(folder)/"t_renderer"
        renderer.symlink_to(Path(os.environ["ACADOS_SOURCE_DIR"])/"bin"/"t_renderer")
        os.environ["TERA_PATH"] = str(renderer)
        collection()
        transport()
