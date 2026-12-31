# From one trolley to ten

Two generated [acados](https://github.com/acados/acados/tree/v0.6.2) solvers share the same Euler plant and floor plan. The follower first runs the single-robot nonlinear model predictive controller (NMPC). After ten successful insertions, a single joint NMPC computes **both** velocity commands from separate pose estimates. The leader never moves during collection.

| Published formulation | Implementation |
|---|---|
| [Collection, Fig. 4 and Eqs. 1–7](https://arxiv.org/pdf/2110.06648#page=3) | [Synthetic observations](src/sensing.cpp), [collection OCP](model/generate.py), [C++ constraint updates](src/control.cpp) |
| [Joint transport, Eqs. 1–9](https://arxiv.org/pdf/2303.06624#page=4) | [Joint OCP](model/generate.py), [reference and input bounds](src/control.cpp) |
| [Joint transport, Eq. 10 and Fig. 5](https://arxiv.org/pdf/2303.06624#page=5) | [Hybrid A* and behavior selector](src/planning.cpp) |
| [Joint transport, Eq. 11](https://arxiv.org/pdf/2303.06624#page=5) | [Extended Kalman filter](src/control.cpp), [measurement schedules](src/sim.cpp) |
| Ten individual handoffs and automatic departure | [Mission logic and validation](src/sim.cpp), [geometry](src/world.hpp) |

Both paper implementations use IPOPT. Here CasADi generates discrete dynamics, nonlinear residuals, constraint functions and derivatives. acados uses SQP real-time iterations, a Gauss–Newton Hessian and partial condensing with HPIPM. At every step the controller fixes the measured initial state, updates parameters and bounds, shifts the previous solution, solves and applies only the first input. The C++ plant independently integrates that input. All plots and animations use these recorded states.

## 1. Follower collection

For a planar base pose $q=(x,y,\theta)$, let $e(\theta)=(\cos\theta,\sin\theta)$ and $p=(x,y)$. The differential-drive update with $u=(v,\omega)$ is

$$
p^+=p+\Delta t\,v e(\theta),\qquad \theta^+=\theta+\Delta t\,\omega .
$$

### Perception and staging

At the start of each pickup a synthetic panoramic observation projects six trolley keypoints through a pinhole camera using Eq. 1. Known keypoint heights and level camera geometry allow closed-form depth recovery from image rows. A least-squares planar rigid transform fits the six noisy observations. This pose is cached for approach. A global eight-neighbor A* search on a 0.125 m grid plans to a pose 1.76 m behind the trolley. Visibility pruning shortens the route. The local controller aims at the next point along it and then aligns to the estimated trolley heading.

The close-range observation consists of 21 noisy rear-face samples and three outliers. Pairwise consensus fitting with a 6 mm inlier threshold estimates a line in the floor plane. The centroid and oriented normal give a new target every 0.1 s. The desired base position lies one reach behind the estimated center. This is the planar analogue of the paper's backplane fit. The simulator assumes detection and identity association, and omits RGB inference, occlusion, full EPnP, point-cloud hardware and manipulator motor dynamics.

### Cost, barriers and field of view

The approach problem uses the paper's half-quadratic norm. Docking adds $w\delta_k^2$ at each shooting node.

$$
J=\tfrac12(q_N-q_g)^T P_f(q_N-q_g)+
\sum_{k=0}^{N-1}\left(\tfrac12 u_k^T Q_u u_k+w\delta_k^2\right).
$$

The obstacle barrier is $h_o=\|p-p_o\|^2-d_\mathrm{safe}^2$. The docking view barrier is $h_v=e(\theta)^T(p_t-p)/\|p_t-p\|-\cos\theta_\mathrm{max}$. At every input node, including node zero, the generated solver enforces

$$
h_o(q^+)-(1-\lambda)h_o(q)\geq0,\qquad
h_v(q^+)-(1-\mu)h_v(q)\geq\delta_k.
$$

The second row is active only for docking. With the right-hand-side sign in Eq. 7f, negative $\delta$ relaxes the inequality. Its upper bound is zero and its lower bound is −2. The CSV records $-\delta$ during docking. The heading target is unwrapped locally. The view calculation uses a small numerical guard on the distance.

At each solve, ten nearest footprint–obstacle pairs provide barrier rows. Each rectangle contributes its closest point, and people and parked trolleys contribute discs. The obstacle positions are refreshed at 10 Hz and held fixed over that solve. A loaded return uses additional points on the carried trolley. It reuses the approach OCP with a return route and a new speed bound. The source specifies the return stage without publishing an additional return OCP.

| Chosen collection setting | Value |
|---|---|
| $P_f$, $Q_u$, $w$ | diag(170, 170, 24), diag(0.65, 0.21), 2000 |
| $\lambda$, $\mu$, $\theta_\mathrm{max}$ | 0.32, 0.30, 30° |
| Forward speed caps for approach, dock, return, insert | 0.78, 0.26, 0.65, 0.38 m/s |
| Corresponding yaw-rate caps | 1.4, 0.6, 1.1, 0.6 rad/s |
| Robot, person, trolley-disc radii | 0.33, 0.27, 0.32 m |
| Additional margin for layout, parked discs, pedestrians | 0.05, 0.028, 0.24 m |

A discrete barrier row and the measured geometric gap describe different quantities. The former uses the current snapshot, an expanded radius and the predicted robot step. The latter uses moving walkers and the nominal physical radii. Neither establishes a guarantee for arbitrary pedestrians.

## 2. Insertion and handoff

[Section V-C of the transport paper](https://arxiv.org/pdf/2303.06624#page=7) reports stack lengths of 1.98 m with five trolleys and 2.56 m with eight. The paper leaves the count-to-separation mapping to calibration. This simulation assumes a constant nesting pitch and a 0.39 m end offset per robot.

$$
d=(2.56-1.98)/3,\quad L(n)=1.98+(n-5)d,\quad
\ell(n)=L(n)+2(0.39).
$$

The one-trolley reach is $a=L(1)/2+0.39$. For trolley $n$ the follower first returns to a staging point 2.1 m behind the insertion pose $p_L-\ell(n)e(\theta_L)$. It turns into line and advances. The captured trolley center follows $p_F+a e(\theta_F)$. Only during the insertion maneuver is intentional overlap with the nested stack allowed. The robot base must stay clear.

The contact guard checks base error below 33 mm, yaw error below 0.036 rad and center error at most 45 mm. The plant uses the simulated true contact geometry for this guard. When a grip or insertion is accepted, the contact model seats the trolley in its nominal rigid pose. The bases keep their integrated poses. There is a 0.7 s actuation interval. The first nine transfers end with release and withdrawal. On the tenth the payload becomes part of the stack and the rear coupling stays engaged.

The resulting ten-trolley body is **2.947 m** long, with **3.727 m** nominal base separation. The stack is rendered along the measured follower-to-leader axis, anchored at the leader. Small residual separation errors appear at the rear coupling. No force, wheel-slip or latch-strength model is implied.

## 3. Joint transport

The six physical states are $(x_L,y_L,\theta_L,x_F,y_F,\theta_F)$ and the four commands are $(v_L,\omega_L,v_F,\omega_F)$. Each base takes its own Euler step. Four extra bookkeeping states store the previous commands so acados can impose inter-stage bounds, including the first command relative to the last applied one. The fifth optimization input is the scalar slack $\epsilon$.

Let $r=\|p_L-p_F\|$, $\psi=\mathrm{atan2}(y_L-y_F,x_L-x_F)$ and $\phi_i=\mathrm{wrap}(\theta_i-\psi)$. The length inequality is $|r-\ell|\leq\epsilon$. It is implemented as two differentiable inequalities using the same nonnegative slack. For a reference waypoint $(p_d,\theta_d)$ the two targets are

$$
p^L_{\rm ref}=p_d+\tfrac{\ell}{2}e(\theta_d),\qquad
p^F_{\rm ref}=p_d-\tfrac{\ell}{2}e(\theta_d).
$$

The objective follows Eqs. 6–9 and uses $\|z\|_P^2=z^TPz$ here.

$$
J=\sum_{i=L,F}\|p_N^i-p^i_{\rm ref}\|^2_{P_T^i}
+\sum_{k=0}^{N-1}
\left[\lambda_r(r_k^2-\ell^2)^2+\lambda_\phi(\phi^F_k)^2+
u_k^TRu_k+w\epsilon_k^2\right].
$$

Only the follower bearing enters the running cost. Both bearings are monitored. The acados nonlinear least-squares weights include a factor of two for this convention. The discretized costs in both problems use unit stage scaling.

| Transport setting | Value and origin |
|---|---|
| Horizon, step, search grid | 20, 0.1 s, 0.25 m × 0.25 m × 15° from [Section V-A](https://arxiv.org/pdf/2303.06624#page=6) |
| Normal speed limits, leader and follower | 0.6 and 0.7 m/s from the narrow-space experiment |
| $P_T^L=P_T^F$, $R$ | Chosen as $110I_2$ and diag(0.85, 0.48, 0.85, 0.48) |
| $\lambda_r,\lambda_\phi,w$ | 8, 0.085, 450 |
| Absolute yaw rate and per-step increments | 0.85 rad/s, speed changes of 0.05 and 0.06 m/s, yaw-rate change of 0.14 rad/s |
| Lookahead in normal and limited modes | 1.21 and 0.58 m |

The virtual vehicle in Hybrid A* propagates its midpoint by Eq. 10. Each steer is sampled at −32°, −16°, 0°, 16°, 32°. With $s=v\Delta t$,

$$
\beta=\arctan((\tan\phi_L+\tan\phi_F)/2),\qquad
p^+=p+s e(\theta+\beta),\qquad
\theta^+=\theta+\frac{s\cos\beta}{\ell}(\tan\phi_L-\tan\phi_F).
$$

The search samples each 0.75 m primitive in six steps, testing 17 points along the axis with an inflated radius of 0.85 m. A short bounded-steer primitive closes the final position. The solver uses the closest point on the path and a forward arc-length lookahead. Both OCPs constrain the base centers to the room interior. Furniture avoidance during joint motion comes from the swept global route, with independent checks on the realized motion.

Seven simulated pedestrians walk along lanes and turn back at an endpoint or blocked passage. The team uses a 2.55 m detection radius around the leader. The paper uses a forward direction of $\pi$ in its polar convention. Equivalently, in coordinates centered on the forward axis, a pedestrian within ±60° triggers deceleration followed by waiting. A side detection out to ±120° reduces the speed caps to 45%. Front detections take priority. Braking bounds shrink both speeds together while respecting input slew. The same brake action stops the pair near the goal.

The extended Kalman filter predicts with the joint dynamics and updates using $H_L=[I,0]$, $H_F=[0,I]$ and $H_\Delta=[I,-I]$. Simulated absolute observations arrive every two and three ticks, with standard deviation 0.008 in metres and radians. The relative observation arrives every tick with standard deviation 0.003. The process covariance is $10^{-6}I$. The plant itself is deterministic. Measurement noise uses seed 143. The random-number library and solver can produce small platform-dependent differences.

## 4. Interpreting the results

The paper reports a planner running at about 30 Hz. This simulator applies one command every 0.1 simulated seconds for both problems. The run is computed offline. Video speed is independent of controller sampling. The controller uses one warm-started SQP iteration for collection and two for transport, with extra iterations on stage entry. A failed collection QP can be reset and solved again from zero controls. A second failure terminates the run. The first-step obstacle residual is checked against the nonlinear successor.

[Generated-function checks](tests/checks.cpp) evaluate solver expressions on known inputs and exercise a blocking obstacle. [Mission checks](src/sim.cpp) verify stage order, geometry, Euler integration, bounds, barrier residuals, observed modes, pedestrian continuity and final arrival. The simultaneous motion check uses 0.02 s subdivisions of each interval and nominal discs against rectangles, carts and people. The results apply to this layout and these discrete checks.

[The CSV](output/trajectory.csv) uses seconds, metres and radians. Each row stores the state before the command on that row. Blank fields are inapplicable. During docking, slack is the positive relaxation of the view barrier. During transport it is the estimated separation tolerance in metres. The signed spacing error uses the simulated true separation minus the nominal separation. The cross-track value uses the estimated midpoint projected onto the reference polyline. The minimum reported gaps use 10 Hz samples. [The plot](output/transport-traces.png) uses the joint segment only.

See [Setup and tests](RUNNING.md) for the three initial conditions, replay controls and reproduction commands. [Planning times on Apple M2](output/benchmark/README.md) reports the measured cost of each controller update.
