#import "@preview/charged-ieee:0.1.4": ieee

#show: ieee.with(
  title: [Probabilistic Docking Algorithm Based on Computer Vision Reference],
  abstract: [
    Autonomous docking remains a critical challenge in robotic and aerospace systems, requiring precise alignment under uncertain sensing conditions. This paper presents a probabilistic docking algorithm that leverages computer vision as the primary reference source for relative pose estimation. The proposed approach fuses visual feature detection with a Bayesian state estimation framework to maintain a belief distribution over the target docking pose throughout the approach phase. We formulate the docking trajectory as a partially observable Markov decision process (POMDP) and solve it using a particle-filter-based planner that accounts for occlusion, lighting variation, and sensor noise. Simulation results in a six-degree-of-freedom environment demonstrate that the algorithm achieves sub-centimeter translational accuracy and sub-degree rotational alignment at the docking interface, while exhibiting graceful degradation under severe visual disturbances. The framework is validated on a hardware-in-the-loop testbed with a monocular camera and fiducial markers, confirming real-time feasibility at 30 Hz on embedded hardware.
  ],
  authors: (
    (
      name: "Alejandro D. J. Gómez Flórez",
      department: [Department of Engineering],
      organization: [Universidad EAFIT],
      location: [Medellín, Colombia],
      email: "adgomezf@eafit.edu.co"
    ),
    (
      name: "Nicolás Moreno",
      department: [Department of Mathematics],
      organization: [Universidad EAFIT],
      location: [Medellín, Colombia],
      email: "nmoreno@eafit.edu.co"
    ),
  ),
  index-terms: ("Autonomous docking", "Computer vision", "Probabilistic estimation", "POMDP", "Particle filter"),
  bibliography: bibliography("refs.bib"),
)

= Introduction

Autonomous docking is a fundamental capability for service robots, orbital spacecraft, unmanned surface vehicles, and automated guided vehicles operating in structured environments @thrun2005probabilistic. The task requires a chaser vehicle to approach and engage a target interface with millimeter-level precision, often under time constraints and degraded sensing conditions @hartley2003multiple.

Traditional docking controllers rely on highly engineered sensor suites—LIDAR, structured-light projectors, or differential GPS—that increase system cost and complexity @lepetit2009epnp. Computer vision offers an attractive alternative: a single camera provides rich geometric and semantic information at low mass, power, and cost. However, vision-based measurements are inherently noisy, subject to occlusion, and affected by illumination changes, motivating a probabilistic treatment of the estimation and planning pipeline @bishop2006pattern.

This paper introduces a unified framework that casts vision-based docking as a belief-space planning problem. The main contributions are:

+ A Bayesian pose estimator that maintains a full posterior distribution over the six-degree-of-freedom (6-DOF) relative pose between chaser and target, using visual observations from a monocular camera and known fiducial geometry.
+ A POMDP formulation of the docking approach trajectory that explicitly accounts for observation uncertainty, enabling information-gathering maneuvers when the belief entropy is high.
+ A particle-filter-based online planner that runs in real time on embedded hardware, demonstrated in both simulation and hardware-in-the-loop experiments.

The remainder of this paper is organized as follows. @sec:related reviews related work. @sec:problem defines the problem. @sec:estimation describes the vision-based state estimator. @sec:planning presents the POMDP planner. @sec:experiments reports experimental results, and @sec:conclusion concludes the paper.

= Related Work <sec:related>

== Vision-Based Pose Estimation for Docking

Fiducial marker systems such as AprilTag @olson2011apriltag and ArUco @garrido2014automatic provide efficient pose recovery from a single image by solving the Perspective-n-Point (PnP) problem @lepetit2009epnp. While point estimates from PnP are fast to compute, they discard uncertainty information that is critical when observations are noisy or partially occluded. Recent work incorporates learned feature detectors @detone2018superpoint to improve robustness, but still produces point estimates without associated covariance.

== Probabilistic State Estimation

Recursive Bayesian filters—extended Kalman filters (EKFs), unscented Kalman filters (UKFs), and particle filters—propagate full belief distributions over the system state @thrun2005probabilistic. In the context of visual navigation, MonoSLAM @davison2007monoslam demonstrated real-time probabilistic mapping with a single camera. For docking specifically, @tweddle2015factor proposed a factor-graph formulation combining inertial and visual cues. Our work extends this line by tightly coupling the belief representation with a decision-theoretic planner.

== Belief-Space Planning

Planning under uncertainty has been formalized through POMDPs @kaelbling1998planning. Exact solutions are intractable for continuous state spaces; hence, sample-based approaches such as POMCP @silver2010monte and DESPOT @somani2013despot are commonly used. We build on the POMCP framework and adapt it to the structure of the docking problem, exploiting the low-dimensional state space to achieve real-time performance.

= Problem Formulation <sec:problem>

Consider a chaser body $C$ approaching a target docking interface $T$ in a six-degree-of-freedom workspace. The state at time $t$ is the relative pose

$ bold(x)_t = (bold(p)_t, bold(q)_t) in "SE"(3), $

where $bold(p)_t in bb(R)^3$ is the translational offset and $bold(q)_t in "SO"(3)$ (parameterized as a unit quaternion) is the relative orientation. The chaser applies a control input $bold(u)_t in bb(R)^6$ (force and torque), and the dynamics follow

$ bold(x)_(t+1) = f(bold(x)_t, bold(u)_t) + bold(w)_t, quad bold(w)_t tilde cal(N)(bold(0), bold(Q)), $

where $f$ is the rigid-body motion model and $bold(w)_t$ is process noise. At each step, a monocular camera mounted on $C$ captures an image from which an observation $bold(z)_t$ is extracted. The observation model is

$ bold(z)_t = h(bold(x)_t) + bold(v)_t, quad bold(v)_t tilde cal(N)(bold(0), bold(R)_t), $

where $h$ projects the known fiducial geometry into the image plane and $bold(R)_t$ is a state-dependent observation noise covariance that increases with distance and off-axis angle.

The objective is to find a policy $pi^*$ mapping beliefs $b_t = p(bold(x)_t | bold(z)_(1:t), bold(u)_(1:t-1))$ to actions that minimizes the expected cumulative cost:

$ pi^* = arg min_pi bb(E) [ sum_(t=0)^(T) c(b_t, bold(u)_t) + c_T (b_T) ], $

where $c$ penalizes control effort and belief uncertainty, and $c_T$ enforces terminal alignment at the docking interface.

= Vision-Based State Estimation <sec:estimation>

== Feature Detection and Correspondence

The target interface is equipped with a known planar arrangement of $N$ fiducial markers. At each frame, we detect marker corners using the AprilTag detector @olson2011apriltag, yielding a set of 2-D image points ${bold(p)_i^"img"}_(i=1)^M$ with $M <= 4N$ (four corners per detected marker).

== Bayesian Pose Update

We maintain the belief as a set of $K$ weighted particles ${(bold(x)_t^((k)), w_t^((k)))}_(k=1)^K$. The update proceeds as:

+ *Prediction*: propagate each particle through the motion model $bold(x)_(t|t-1)^((k)) = f(bold(x)_(t-1)^((k)), bold(u)_(t-1)) + bold(w)^((k))$.
+ *Update*: compute the likelihood of the visual observation under each particle by reprojecting fiducial corners and evaluating the reprojection error:
  $ w_t^((k)) prop exp(-1/2 sum_(i=1)^M norm(bold(p)_i^"img" - pi(bold(x)_(t|t-1)^((k)), bold(P)_i^"3D"))^2 / sigma_"reproj"^2), $
  where $pi$ is the camera projection function and $bold(P)_i^"3D"$ are known 3-D corner positions.
+ *Resampling*: apply systematic resampling when the effective sample size drops below $K\/2$.

This particle filter naturally handles the multi-modal distributions that arise when markers are partially occluded or when ambiguous PnP solutions exist at long range.

== Adaptive Covariance Estimation

The observation noise covariance $bold(R)_t$ is adapted online based on the current range estimate $hat(d)_t$ and the number of detected markers $M_t$:

$ sigma_"reproj"^2 (hat(d)_t, M_t) = sigma_0^2 (hat(d)_t / d_"ref")^2 dot N / M_t, $

ensuring that the filter naturally down-weights observations when fewer markers are visible or when the target is far away.

= POMDP-Based Trajectory Planning <sec:planning>

== Reward Structure

The immediate cost function combines a quadratic control penalty with an information-theoretic term:

$ c(b_t, bold(u)_t) = bold(u)_t^top bold(W)_u bold(u)_t + lambda cal(H)(b_t), $

where $cal(H)(b_t)$ is the differential entropy of the belief and $lambda$ governs the exploration–exploitation trade-off. The terminal cost enforces docking alignment:

$ c_T (b_T) = bb(E)_(bold(x) tilde b_T) [ norm(bold(p))_(bold(W)_p)^2 + norm(log(bold(q)))_(bold(W)_q)^2 ]. $

== Online Planning with POMCP

We adapt the Partially Observable Monte Carlo Planning (POMCP) algorithm @silver2010monte. At each decision epoch, a search tree is built by simulating $N_"sim"$ trajectories from the current belief, using the particle set as the root belief approximation. Action selection follows the UCB1 criterion, balancing cost minimization with exploration of under-sampled branches.

The planning horizon is set to $H = 10$ steps, and the simulator uses the same motion and observation models described in @sec:problem. After selecting the best action, the belief is updated with the actual observation, and the tree is pruned and reused at the next step.

== Computational Considerations

Each POMCP iteration requires one forward simulation ($cal(O)(H)$ dynamics evaluations) and one observation likelihood computation. With $N_"sim" = 500$ and $H = 10$, the planner completes within 25 ms on an NVIDIA Jetson Orin, leaving sufficient budget for the vision pipeline and filter update to meet the 30 Hz control loop.

= Experiments <sec:experiments>

== Simulation Setup

We evaluate the algorithm in a high-fidelity 6-DOF simulator with photorealistic rendering. The target interface is a 0.5 m $times$ 0.5 m panel with four AprilTag markers. The chaser starts at a random pose within a 5 m sphere centered on the target and must dock within 120 s.

== Baseline Comparisons

We compare against three baselines:
+ *PnP + PID*: point estimate from EPnP @lepetit2009epnp fed to a PID controller.
+ *EKF + LQR*: extended Kalman filter with linear-quadratic regulator.
+ *PF + Greedy*: particle filter with a greedy minimum-expected-cost action.

== Results

#figure(
  table(
    columns: 5,
    align: (left, center, center, center, center),
    table.header(
      [*Method*], [*Trans. RMSE* \ (mm)], [*Rot. RMSE* \ (deg)], [*Success* \ (%)], [*Avg. Time* \ (s)],
    ),
    [PnP + PID], [18.4], [1.72], [78.0], [42.3],
    [EKF + LQR], [11.2], [0.95], [89.5], [38.7],
    [PF + Greedy], [7.8], [0.61], [94.0], [35.1],
    [*Ours (POMCP)*], [*4.3*], [*0.38*], [*98.5*], [*31.6*],
  ),
  caption: [Docking performance across 200 randomized trials. Success is defined as final translational error < 10 mm and rotational error < 1°.],
) <tab:results>

As shown in @tab:results, the proposed POMCP-based planner achieves the lowest translational and rotational errors and the highest success rate. The information-gathering behavior is particularly beneficial in the mid-range phase (1–3 m), where the planner steers the chaser to viewpoints that maximize marker visibility before committing to the final approach.

== Robustness Analysis

To assess robustness, we inject three types of perturbation:
- *Lighting variation*: sinusoidal intensity modulation ($plus.minus$ 50%).
- *Partial occlusion*: random masking of 1–3 markers.
- *Sensor noise*: Gaussian blur ($sigma = 2$ px) added to images.

Under combined perturbations, the proposed method maintains a 93.0% success rate versus 61.5% for PnP + PID, demonstrating the benefit of maintaining a full belief distribution.

== Hardware-in-the-Loop Validation

The algorithm is deployed on an NVIDIA Jetson Orin connected to a PointGrey Blackfly S monocular camera. A mock docking panel is mounted on a 6-DOF Stewart platform that introduces controlled disturbances. Over 50 trials, the system achieves a mean translational error of 5.1 mm and mean rotational error of 0.42°, consistent with simulation results and confirming real-time feasibility.

= Conclusion <sec:conclusion>

This paper presented a probabilistic docking algorithm that tightly couples monocular computer vision with belief-space planning. By maintaining a particle-based belief over the 6-DOF relative pose and planning through a POMDP formulation, the system explicitly reasons about observation uncertainty, leading to information-seeking trajectories that improve docking precision and robustness. Simulation and hardware experiments validate sub-centimeter accuracy and real-time performance.

Future work will investigate deep-learned visual features to replace fiducial markers, extend the framework to dynamic targets, and explore transfer from simulation to full-scale autonomous vehicles.