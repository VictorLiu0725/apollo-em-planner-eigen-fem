# Standalone Apollo EM Planner (SL Path + ST Speed) & FEM Reference-Line Smoother — Technical Manual

> This manual corresponds directly to the four engineering modules in `Apollo_EMPlanner_FEM_Smoother_EN/`, providing complete mathematical derivations for the full industrial autonomous-driving planning pipeline:
> **FEM Pos-Deviation Reference-Line Smoothing (QP & Zero-OSQP Eigen3 Sparse ADMM) → SL Path Dynamic Programming & Convex-Corridor Piecewise-Jerk QP → ST-Graph Speed Planning (DP + QP) → Multi-Reference-Line Decision Arbitration.**

---

## 1. Frontend Module: Apollo FEM Pos-Deviation Reference-Line Smoother

Corresponding source: `04_CPP_FEM_Pos_Deviation_Smoother/` (provides both the **zero-OSQP pure C++17 + Eigen3 sparse `SimplicialLDLT` ADMM solver** and the reference **OSQP-Eigen** implementation).

### 1.1 Objective Function & Explicit Sparse Matrix Assembly

Discrete reference waypoints $\{\mathbf{p}_i^{\text{ref}} = (x_i^{\text{ref}}, y_i^{\text{ref}})^\top\}_{i=0}^{N-1}$ exported from HD maps or global routing often contain sharp polyline kinks and discretization noise. Projecting directly onto a raw polyline causes severe curvature $\kappa$ discontinuities in the Frenet frame.

Apollo resolves this via the **Finite-Element-Method (FEM) Position-Deviation Smoother**. Stacking the optimization variables into $\mathbf{z} = [x_0, y_0, x_1, y_1, \dots, x_{N-1}, y_{N-1}]^\top \in \mathbb{R}^{2N}$, we minimize:

$$
\min_{\mathbf{z}} \;
\underbrace{w_{\text{smooth}} \sum_{i=1}^{N-2} \|\mathbf{p}_{i-1} - 2\mathbf{p}_i + \mathbf{p}_{i+1}\|_2^2}_{J_{\text{smooth}}\;(\text{discrete 2nd-derivative / curvature proxy})}
+ \underbrace{w_{\text{len}} \sum_{i=0}^{N-2} \|\mathbf{p}_{i+1} - \mathbf{p}_i\|_2^2}_{J_{\text{len}}\;(\text{uniform spacing \& compactness})}
+ \underbrace{w_{\text{ref}} \sum_{i=0}^{N-1} \|\mathbf{p}_i - \mathbf{p}_i^{\text{ref}}\|_2^2}_{J_{\text{ref}}\;(\text{fidelity to raw reference})}
$$

subject to per-point hard box deviation bounds and pinned endpoints:

$$
\mathbf{p}_i^{\text{ref}} - \boldsymbol{\Delta}_i \le \mathbf{p}_i \le \mathbf{p}_i^{\text{ref}} + \boldsymbol{\Delta}_i,
\qquad \mathbf{p}_0 = \mathbf{p}_0^{\text{ref}}, \quad \mathbf{p}_{N-1} = \mathbf{p}_{N-1}^{\text{ref}}.
$$

Define the block second-order difference matrix $D_2 \in \mathbb{R}^{2(N-2)\times 2N}$ and block first-order difference matrix $D_1 \in \mathbb{R}^{2(N-1)\times 2N}$:

$$
D_2 = \begin{bmatrix}
I_2 & -2I_2 & I_2 & 0 & \cdots \\
0 & I_2 & -2I_2 & I_2 & \cdots \\
\vdots & & \ddots & \ddots & \ddots
\end{bmatrix},
\qquad
D_1 = \begin{bmatrix}
-I_2 & I_2 & 0 & \cdots \\
0 & -I_2 & I_2 & \cdots \\
\vdots & & \ddots & \ddots
\end{bmatrix}.
$$

Expanding into standard quadratic-programming form $\min_{\mathbf{z}} \frac{1}{2}\mathbf{z}^\top H \mathbf{z} + \mathbf{q}^\top \mathbf{z}\;\text{s.t.}\;\mathbf{l} \le \mathbf{z} \le \mathbf{u}$ yields:

$$
H = 2\big(w_{\text{smooth}} D_2^\top D_2 + w_{\text{len}} D_1^\top D_1 + w_{\text{ref}} I_{2N}\big),
\qquad
\mathbf{q} = -2 w_{\text{ref}} \mathbf{z}^{\text{ref}}.
$$

Because $w_{\text{ref}} > 0$, $H$ is strictly symmetric positive definite (SPD) and banded (pentadiagonal per axis, decoupling $x$ and $y$ into two identical $N \times N$ banded systems when bounds are axis-aligned).

### 1.2 Zero-OSQP Pure Eigen3 Sparse ADMM Derivation

Introducing splitting variable $\mathbf{w} = \mathbf{z}$ decouples the smooth quadratic cost from the box constraint set $\mathcal{B} = [\mathbf{l}, \mathbf{u}]$. The scaled-dual augmented Lagrangian with penalty parameter $\rho > 0$ is:

$$
\mathcal{L}_\rho(\mathbf{z}, \mathbf{w}, \mathbf{y}) = \frac{1}{2}\mathbf{z}^\top H \mathbf{z} + \mathbf{q}^\top \mathbf{z} + \mathbb{I}_{\mathcal{B}}(\mathbf{w}) + \frac{\rho}{2}\|\mathbf{z} - \mathbf{w} + \mathbf{y}\|_2^2.
$$

Each over-relaxed ADMM iteration consists of three closed-form operations:

1. **$\mathbf{z}$-update (cached sparse Cholesky solve):**
   $$(H + \rho I)\mathbf{z}^{k+1} = -\mathbf{q} + \rho(\mathbf{w}^k - \mathbf{y}^k).$$
   Because $H + \rho I$ is constant across all iterations, we factorize it **once** using `Eigen::SimplicialLDLT`. Every iteration then requires only an $O(N)$ forward/backward substitution.
2. **$\mathbf{w}$-update (elementwise box projection with over-relaxation $\alpha = 1.6$):**
   $$\mathbf{w}^{k+1} = \operatorname{clip}\!\big(\alpha \mathbf{z}^{k+1} + (1-\alpha)\mathbf{w}^k + \mathbf{y}^k,\; \mathbf{l},\; \mathbf{u}\big).$$
3. **Dual update:**
   $$\mathbf{y}^{k+1} = \mathbf{y}^k + \big(\alpha \mathbf{z}^{k+1} + (1-\alpha)\mathbf{w}^k\big) - \mathbf{w}^{k+1}.$$

Termination checks both primal and dual infinity norms: $\|\mathbf{z}^{k+1} - \mathbf{w}^{k+1}\|_\infty \le \epsilon$ and $\rho\|\mathbf{w}^{k+1} - \mathbf{w}^k\|_\infty \le \epsilon$. On Linux x86_64 (`-O3`), the pure Eigen3 solver converges in **`~0.31 ms`** on the 99-point 90° L-corner (`-82.3%` peak `|κ|`) and **`~0.26–0.28 ms`** on the 120-point noisy urban S-bend (`-89.8%` peak `|κ|`), averaging **`0.29 ms` (>3,400 Hz)** with zero external QP libraries.

---

## 2. Core EM Planner Idea: Path–Speed Decoupling

Solving a 3D spatiotemporal trajectory $(x(t), y(t))$ directly amid static and dynamic obstacles is strongly non-convex. Apollo's EM (Expectation-Maximization) Planner decomposes the problem into two tractable alternating subproblems in the Frenet frame:

1. **Path Planning in SL Space:** Hold time implicit and compute a smooth, collision-free geometric path $l(s)$ using **SL Dynamic Programming (DP)** for non-convex topological decisions (nudge left vs. nudge right), followed by **Piecewise-Jerk Quadratic Programming (QP)** inside the resulting convex corridor.
2. **Speed Planning in ST Space:** Fix the planned geometric path $l(s)$, project dynamic obstacles over horizon $[0, T]$ onto the **Station–Time (S–T) graph** as forbidden polygons, and compute a comfortable, kinematically feasible longitudinal speed profile $s(t)$ via **ST-Graph DP + Speed QP**.

---

## 3. SL-Graph Path Planning (DP Topology + Convex-Corridor QP)

Corresponding source: `01_MATLAB_EMPlanner_Full_OOP/PathPlanner.m`, `02_MATLAB_EMPlanner_Classic_Path/SubFunctions/qp_path.m`, `03_CPP_EMPlanner_OSQP/`.

### 3.1 SL Dynamic Programming & Quintic Polynomial Edges

The Frenet $(s, l)$ plane is discretized into $M$ longitudinal layers (spacing $\Delta s_{\text{dp}}$) with $K$ lateral candidate nodes $l_{i,j}$ per layer. Adjacent nodes $(s_i, l_{i,j}) \to (s_{i+1}, l_{i+1,m})$ are connected by a quintic polynomial in arc length $s$ (with boundary derivatives $l'=l''=0$ at intermediate nodes):

$$
l(s) = c_0 + c_1 s + c_2 s^2 + c_3 s^3 + c_4 s^4 + c_5 s^5.
$$

Each edge cost sums smoothness, reference-line attraction, and obstacle repulsion across $Q$ interior samples:

$$
C_{\text{edge}} =
\sum_{q=1}^{Q} \Big[
w_{\text{dl}}(l'_q)^2 + w_{\text{ddl}}(l''_q)^2 + w_{\text{dddl}}(l'''_q)^2
+ w_{\text{ref}} l_q^2
+ \sum_{\text{obs}} \Phi_{\text{obs}}(d_q)
\Big],
$$

where the piecewise repulsion potential $\Phi_{\text{obs}}(d)$ assigns a prohibitive collision penalty inside $d < d_{\text{col}}$, decays inversely across the buffer band $[d_{\text{col}}, d_{\text{safe}}]$, and vanishes for $d > d_{\text{safe}}$. Bellman recursion:

$$
V(i+1, m) = \min_{j \in \{1,\dots,K\}} \Big\{ V(i, j) + C_{\text{edge}}\big((i,j) \to (i+1,m)\big) \Big\}.
$$

Backtracking yields the globally optimal homotopy (left vs. right bypass for every obstacle).

### 3.2 Convex Safe Corridor Extraction

Given the DP guide path $l_{\text{dp}}(s)$, each obstacle's Frenet bounding box $[s_{\min}, s_{\max}] \times [l_{\text{low}}, l_{\text{high}}]$ carves a convex lateral interval $[l_{\min}(s_k), l_{\max}(s_k)]$ at every dense station $s_k$:
- If $l_{\text{dp}}(s_k) > l_{\text{obs}}$ (pass on the left), raise the lower bound:
  $$l_{\min}(s_k) \leftarrow \max\!\big(l_{\min}(s_k),\; l_{\text{high}} + \tfrac{W_{\text{veh}}}{2} + d_{\text{margin}}\big).$$
- If $l_{\text{dp}}(s_k) \le l_{\text{obs}}$ (pass on the right), lower the upper bound:
  $$l_{\max}(s_k) \leftarrow \min\!\big(l_{\max}(s_k),\; l_{\text{low}} - \tfrac{W_{\text{veh}}}{2} - d_{\text{margin}}\big).$$

### 3.3 Piecewise-Jerk Path QP

Stack the per-station lateral state $\mathbf{x}_k = [l_k,\; l'_k,\; l''_k]^\top$ into $\mathbf{X} \in \mathbb{R}^{3N}$ with piecewise-constant lateral jerk $l'''_k = (l''_{k+1} - l''_k)/\Delta s$:

1. **Quadratic Cost:**
   $$
   J_{\text{path}} = \sum_{k=0}^{N-1} \Big( w_l l_k^2 + w_{dl}(l'_k)^2 + w_{ddl}(l''_k)^2 + w_{\text{center}}\big(l_k - l_{\text{center},k}\big)^2 \Big) + \sum_{k=0}^{N-2} w_{dddl}\left(\frac{l''_{k+1} - l''_k}{\Delta s}\right)^2,
   $$
   where $l_{\text{center},k} = \frac{1}{2}(l_{\min,k} + l_{\max,k})$ keeps the vehicle centered inside tight obstacle corridors, plus terminal costs on $(l_{N-1}, l'_{N-1}, l''_{N-1})$.
2. **Exact Piecewise-Linear-$l''$ Continuity Equalities ($2(N-1)$ rows):**
   $$
   \begin{aligned}
   l_{k+1} &= l_k + l'_k \Delta s + \frac{1}{3} l''_k \Delta s^2 + \frac{1}{6} l''_{k+1} \Delta s^2, \\
   l'_{k+1} &= l'_k + \frac{1}{2} l''_k \Delta s + \frac{1}{2} l''_{k+1} \Delta s.
   \end{aligned}
   $$
3. **Footprint & Kinematic Bounds:**
   - Initial-state equality lock $(l_0, l'_0, l''_0) = (l_{\text{init}}, l'_{\text{init}}, l''_{\text{init}})$;
   - 4-corner vehicle footprint linearized constraints at front overhang $+d_1$ and rear overhang $-d_2$:
     $$l_{\min}(s_{\text{front}}) + \tfrac{w}{2} \le l_k + d_1 l'_k \le l_{\max}(s_{\text{front}}) - \tfrac{w}{2}, \qquad l_{\min}(s_{\text{rear}}) + \tfrac{w}{2} \le l_k - d_2 l'_k \le l_{\max}(s_{\text{rear}}) - \tfrac{w}{2};$$
   - Derivative limits $|l'_k| \le l'_{\max}$, $|l''_k| \le l''_{\max}$, and step-change bounds on $\Delta l', \Delta l''$.

In `03_CPP_EMPlanner_OSQP`, OSQP-Eigen solves both the 181-pt reference smoother and 60-pt path QP in closed loop at **`1.07 ms/cycle` (~934 Hz)** across 378 planning cycles (`1,889.6 m`).

---

## 4. ST-Graph Speed Planning (DP + Speed QP)

Corresponding source: `01_MATLAB_EMPlanner_Full_OOP/SpeedPlanner.m`.

Once the geometric path $l(s)$ is fixed, each relevant dynamic obstacle (screened via range + Time-to-Collision) is propagated across prediction steps $t_j = j\Delta t$. Whenever an obstacle's rotated 4-corner footprint overlaps the ego lane corridor laterally, its station span $[s_{\text{in}}(t_j), s_{\text{out}}(t_j)]$ forms a forbidden polygon in the S–T plane.

1. **Vectorized ST-Graph Dynamic Programming:** Evaluates discrete transitions $(t_i, s_m) \to (t_{i+1}, s_n)$ under velocity, acceleration, and jerk bounds $(v \in [0, v_{\max}],\; a \in [a_{\min}, a_{\max}],\; j \in [j_{\min}, j_{\max}])$ while respecting the S–T forbidden boundary according to the active maneuver (`FOLLOW` below the polygon vs. `OVERTAKE` clear of the corridor):
   $$
   C_{\text{st}} = w_j \left|\frac{j}{j_{\min}}\right| + w_a \left|\frac{a}{a_{\min}}\right| + w_{v} \frac{|v_{\max} - v|}{v_{\max}} + w_{\text{pos}} \frac{|s_{\text{guide}} - s|}{60}.
   $$
2. **Curvature-Capped Speed QP:** Extracts convex bounds $[s_{\text{lb}}, s_{\text{ub}}]$ and lateral-acceleration speed caps $v_{\max}(s) = \sqrt{a_{\text{lat,max}} / (|\kappa(s)| + \epsilon)}$, then solves a smooth jerk-minimizing speed QP over $[s_k, v_k, a_k]^\top$ and densifies the profile via shape-preserving cubic interpolation (`pchip`).

---

## 5. Multi-Reference-Line Arbitration & Hysteresis

Corresponding source: `01_MATLAB_EMPlanner_Full_OOP/EMPlanner.m`.

In multi-lane traffic, `EMPlanner` evaluates three parallel maneuver hypotheses every cycle:
- `LANE_KEEP`
- `LANE_CHANGE_LEFT`
- `LANE_CHANGE_RIGHT`

Each candidate constructs its own offset reference line, executes full SL Path QP + ST Speed DP/QP, and scores a composite trajectory cost:

$$
J_{\text{total}} = J_{\text{safety}} + J_{\text{efficiency}} + J_{\text{comfort}} + J_{\text{maneuver}} + \mathbb{I}(\text{maneuver} \neq \text{prev})\, J_{\text{hysteresis}}.
$$

The decision-change hysteresis penalty suppresses steering oscillation when two adjacent lanes have nearly equal cost. If all hypotheses fail simultaneously, an automatic `EMERGENCY_STOP` braking fallback guarantees safe termination.

---

## 6. Module-to-Theory Cross-Reference

| Module / File | Theory Section | Highlights |
|---|---|---|
| `04_CPP_FEM_Pos_Deviation_Smoother/src/fem_smoother_eigen.cpp` | Section 1 (FEM Smoother) | **Zero-OSQP** pure C++17 + Eigen3 banded `SimplicialLDLT` ADMM (`0.29 ms` avg, `-82.3%` / `-89.8%` peak `|κ|`) |
| `04_CPP_FEM_Pos_Deviation_Smoother/src/main_osqp.cc` | Section 1 (FEM Smoother) | Reference OSQP-Eigen FEM smoother (zero Python/OpenCV compile deps) |
| `03_CPP_EMPlanner_OSQP/` | Section 3 (SL DP + QP) | C++17 Frenet projection + 9×6 Quintic SL-DP + 60-pt OSQP-Eigen QP (`1.07 ms/cycle` closed-loop) |
| `01_MATLAB_EMPlanner_Full_OOP/PathPlanner.m` | Section 3 (SL Path) | Full OOP convex corridor extraction + `quadprog` piecewise-jerk QP |
| `01_MATLAB_EMPlanner_Full_OOP/SpeedPlanner.m` | Section 4 (ST Speed) | Dynamic obstacle S–T polygon projection + vectorized DP + curvature-capped speed QP |
| `01_MATLAB_EMPlanner_Full_OOP/EMPlanner.m` | Section 5 (Arbitration) | Multi-reference-line parallel planning + decision hysteresis + emergency-stop fallback |
| `02_MATLAB_EMPlanner_Classic_Path/` | Section 3 (Functional) | 13 cleanly separated Frenet, obstacle-filter, corridor & QP subfunctions |
