# Standalone Apollo EM Planner (SL+ST Closed-Loop) & 0.29 ms Zero-OSQP Eigen3 FEM Smoother

[![Full 4-Module Source on Gumroad](https://img.shields.io/badge/Gumroad-Full%204--Module%20Source%20%2434%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-22C55E?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Showcase & Benchmark Repository:** This public repository hosts the live demonstration media, GCC 11.4 `-O3` hardware benchmarks, and complete LaTeX technical manual. Full **4-Module Standalone C++17 + MATLAB** source code is available on [Gumroad (Launch price: $34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem).

![Apollo EM Planner & Zero-OSQP Eigen3 FEM Live Demo](docs/media/em_fem_demo.gif)

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Run Apollo's Classic Planning Stack Without CyberRT, Bazel, or 15 GB Docker Images

This standalone 4-module suite implements Apollo's complete **EM Planner (Frenet SL DP + Piecewise-Jerk Convex-Corridor QP + ST-Graph Speed Planning)** alongside a **Zero-OSQP Pure Eigen3 `SimplicialLDLT` over-relaxed ADMM FEM Position-Deviation Reference-Line Smoother** — ready to compile natively on Ubuntu or run in MATLAB.

---

## Verified Hardware Benchmarks (Linux x86_64, GCC 11.4 `-O3`)

| Module & Benchmark Case | Solver Stack | Measured Speed | Curvature / Accuracy Result |
|---|---|---:|---|
| **Zero-OSQP Eigen3 FEM — Case 1 (90° Sharp L-Corner, `N=99`, `±0.50 m`)** | Pure Eigen3 (`SimplicialLDLT` + ADMM) | **`0.31 ms`** (`81` iters) | Peak `\|κ\|` **`-82.3%`** (`6.93 -> 1.23 m⁻¹`), Max Dev `0.297 m` |
| **Zero-OSQP Eigen3 FEM — Case 2 (Noisy Urban S-Bend, `N=120`, `±0.40 m`)** | Pure Eigen3 (`SimplicialLDLT` + ADMM) | **`0.26–0.28 ms`** (`38–67` iters) | Peak `\|κ\|` **`-89.8%`** (`0.608 -> 0.062 m⁻¹`), RMS **`-88.8%`** |
| **Standalone C++17 EM Planner (`378` cycles, `1,889.6 m`)** | C++17 + OSQP-Eigen (`181-pt` FEM + `9×6` SL-DP + `60-pt` QP) | **`1.07 ms/cycle`** (`~934 Hz`) | Full closed-loop corridor avoidance, zero CyberRT/Bazel |
| **Full OOP Closed-Loop MATLAB EM Planner** | MATLAB OOP + `quadprog` (Optimization Toolbox) | Real-time 16:9 HUD | Multi-ref arbitration + 596-line ST-Graph Speed DP/QP |

### Architecture & Measured Benchmark Dashboard

![Apollo EM Planner & FEM Smoother Architecture & Benchmark](docs/media/03_Architecture_and_Benchmark_EN.png)

- **Full Technical Manual (FEM Hessian, ADMM, SL-DP/QP & ST-Graph):** [docs/Technical_Manual_Apollo_EMPlanner_and_FEM_Smoother.md](docs/Technical_Manual_Apollo_EMPlanner_and_FEM_Smoother.md)
- **Full 1080p MP4 Demo:** [docs/media/02_Demo_1080p_EMPlanner_FEM_EN.mp4](docs/media/02_Demo_1080p_EMPlanner_FEM_EN.mp4)

---

## Get the Complete 4-Module Standalone Package

👉 **[Download Standalone Apollo EM Planner + Zero-OSQP Eigen3 FEM ZIP (Launch price: $34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem)**

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy (`-225x` vs CILQR), >200 Hz 3-Lang | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **GameCILQR C++17 (6 Scenes)** | Continuous game-theoretic planner, `0.074–0.101 ms/step`, 60/60 Monte-Carlo 0 collisions | [GitHub Showcase](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **AL-SQP NMPC (Drone + Vehicle)** | Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **ROS-Free EUDM Behavioral Planner** | EPSILON-style 5-Layer DCP-Tree, `0.47–1.08 ms/step` C++17 + Python + MATLAB, 6 scenes | [GitHub Showcase](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **Anti-Carsickness Lattice Pro** | 3-tier 0-toolbox MATLAB multi-lane Lattice, `-61.6%` mean motion sickness at 70 km/h | [GitHub Showcase](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner) · [Source ($34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice) |
| **Apollo EM Planner + Eigen3 FEM** | Standalone SL+ST closed-loop + `0.29 ms` Zero-OSQP Eigen3 FEM smoother (`-89.8%` peak `\|kappa\|`) | [GitHub Showcase](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem) · [Source ($34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem) |

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
