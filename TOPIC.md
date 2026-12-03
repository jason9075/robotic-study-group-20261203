# Robotics Simulation: Fundamentals, Architecture & Engineering

**副標題：From Physics Engines to Simulation-Ready Assets**

以英文標題、英文技術術語為主，中文作為內容敘述及講者備註。

## Presentation Objective

透過 SO-101 機械手臂作為共同案例，介紹 Robotics Simulator 的基本原理、物理與渲染引擎的分工、跨引擎整合架構，以及實際開發過程中遇到的工程挑戰。

報告不以 Robot Learning 或 Reinforcement Learning 為主，而是聚焦於 **Simulation Engineering**。

## Table of Contents

| #   | Chapter                                      | 核心內容                                   |   時間 |
| --- | -------------------------------------------- | ------------------------------------------ | -----: |
| 01  | What is a Robotics Simulator?                | 模擬器的定義與組成                         |  3 min |
| 02  | Physics Engine vs. Rendering Engine          | 引擎職責與解耦架構                         |  4 min |
| 03  | Physics Engine Fundamentals                  | ODE、數值積分、碰撞、約束                  |  6 min |
| 04  | Rendering Engine Fundamentals                | Rendering Pipeline、wgpu、Vulkan           |  5 min |
| 05  | Simulation Loop & Physics Accuracy           | Timestep、穩定性、物理精度                 |  7 min |
| 06  | Simulation Platforms & Live Demos            | 五組 SO-101 Demo                           | 15 min |
| 07  | Engineering Challenges in Hybrid Simulation  | 跨引擎整合與世界一致性                     |  7 min |
| 08  | From Real Objects to Simulation-Ready Assets | Gaussian Splatting、Agent Harness、Blender |  8 min |
| 09  | Conclusion & Discussion                      | 工程取捨與經驗總結                         |  5 min |

暫以 60 分鐘、約 20–25 張投影片規劃。

---

# Part I — Fundamentals

## Chapter 1. What is a Robotics Simulator?

**Objective**

解釋 Robotics Simulator 不只是能讓機器人動起來的 3D Viewer，而是能模擬機器人、環境、控制器與感測器之間交互作用的系統。

**Key Topics**

- 建構數學模型
- Solver
- Visualization
- Trade-offs & Landscape

**Key Takeaway**

> A robotics simulator is an executable model of a robot interacting with its environment.

**References**

- Todorov, E., Erez, T., & Tassa, Y. (2012). _MuJoCo: A Physics Engine for Model-Based Control_. IROS 2012.  
  [IEEE Paper](https://ieeexplore.ieee.org/abstract/document/6386109/authors?utm_source=chatgpt.com)
- _RoboVerse: Towards a Unified Platform, Dataset and Benchmark for Scalable and Generalizable Robot Learning_. 2025.  
  [arXiv:2504.18904](https://arxiv.org/abs/2504.18904?utm_source=chatgpt.com)

---

## Chapter 2. Physics Engine vs. Rendering Engine

**Objective**

說明物理引擎與渲染引擎各自處理什麼問題，以及兩者為什麼可以獨立運作。

| Physics Engine          | Rendering Engine |
| ----------------------- | ---------------- |
| Mass & Inertia          | Mesh             |
| Gravity & Forces        | Material         |
| Velocity & Acceleration | Lighting         |
| Collision Detection     | Shadow           |
| Contact & Friction      | Texture          |
| Joint Constraints       | Camera           |
| Actuator Dynamics       | Image Generation |

**Suggested Visual**

```text
Robot Model
    │
    ├── Physical Representation
    │   ├── Mass
    │   ├── Inertia
    │   ├── Joint
    │   └── Collision Geometry
    │
    └── Visual Representation
        ├── Mesh
        ├── Texture
        ├── Material
        └── Lighting
```

使用 SO-101 的同一個 Link 作為例子，分別展示 Visual Mesh、Collision Mesh、Center of Mass 與 Joint Axis。

**Key Takeaway**

> Physics determines how the world behaves. Rendering determines how the world appears.

**References**

- MuJoCo: A Physics Engine for Model-Based Control, 2012.
- RoboVerse, 2025 — MetaSim Architecture.

---

## Chapter 3. Physics Engine Fundamentals

**Objective**

解釋物理引擎如何將數學上的物理定律轉換成電腦可以逐步執行的運算。

### 3.1 Ordinary Differential Equations (ODEs)

## Interactive Demo: Continuous Physics vs. Discrete Simulation

Create two side-by-side interactive physics simulations.

Both simulations must use:

- Identical initial conditions
- Identical gravity and mass
- Semi-implicit Euler integration
- Discrete collision detection
- Identical collision response
- Independent rendering and physics loops

The only initial difference is:

- Left: physics timestep = 0.001 seconds
- Right: physics timestep = 0.1 seconds

Visualize:

- Position
- Velocity vector
- Collision geometry
- Discrete trajectory samples
- Simulation time
- Physics step count
- Kinetic and potential energy

Interactive controls:

- Play / Pause
- Reset
- Single Step
- Adjustable timestep
- Toggle trajectory visualization

Implement the numerical integration directly.
Do not use a third-party physics engine for this demo.

Both simulations should render at 60 FPS independently
of their physics update frequencies.

Do not artificially introduce simulation errors.

### 3.2 From a Single Body to a Robot

從單一剛體延伸至多關節機械手臂。

\[
M(q)\ddot{q}+C(q,\dot{q})\dot{q}+g(q)
=\tau+J(q)^Tf_{\mathrm{ext}}
\]

簡單解釋各項的物理意義，不需要推導完整方程式。

### 3.3 Physics Engine Pipeline

```text
Current State
      ↓
Apply Forces & Control
      ↓
Collision Detection
      ↓
Contact & Constraint Solving
      ↓
Numerical Integration
      ↓
Next State
```

介紹 Rigid Body Dynamics、Collision Detection、Contact Solver、Friction、Joint Constraints、Actuator Modeling。

**Key Takeaway**

> A physics engine numerically evolves the state of a physical system over time.

**References**

- Todorov et al. (2012). _MuJoCo: A Physics Engine for Model-Based Control_.
- Erez, T., Tassa, Y., & Todorov, E. (2015). _Simulation Tools for Model-Based Robotics: Comparison of Bullet, Havok, MuJoCo, ODE and PhysX_. ICRA 2015.  
  [Paper](https://homes.cs.washington.edu/~todorov/papers/ErezICRA15.pdf?utm_source=chatgpt.com#page=1)

第二篇尤其適合用來介紹不同物理引擎的設計差異，但不應將 2015 年的效能測試直接視為現代引擎的效能排名。

---

## Chapter 4. Rendering Engine Fundamentals

**Objective**

解釋模擬器如何將 3D 世界轉換成 2D 影像，以及 Rendering Engine、Graphics API 與 GPU 之間的關係。

### 4.1 Rendering Architecture

```text
Robotics Simulator
        │
Rendering Engine
(Bevy /  Unreal / RTX)
        │
Graphics Abstraction (Optional)
(wgpu)
        │
Graphics API
(Vulkan / Metal / Direct3D / OpenGL)
        │
       GPU
```

### 4.2 Rendering Pipeline

```text
3D Geometry
      ↓
Model / View / Projection
      ↓
Vertex Processing
      ↓
Rasterization
      ↓
Fragment Shading
      ↓
Post-processing
      ↓
Camera Image
```

### 4.3 Rendering for Robotics

Robotics Renderer 不只是提供人類觀看的畫面，也可能負責產生機器人的 Observation。

例如 RGB、Depth、Segmentation、Surface Normal，以及相機內外參和影像雜訊模擬。

**Suggested Visual**

同一支 SO-101 分別呈現 Wireframe、Basic Shading、PBR、Ray Tracing 的效果，說明物理狀態不變，視覺呈現可以完全不同。

**Key Takeaway**

> A rendering engine transforms simulation state into visual observations.

**References**

- Kajiya, J. T. (1986). _The Rendering Equation_. SIGGRAPH 1986.  
  [Paper](https://doi.org/10.1145%2F15886.15902?utm_source=chatgpt.com)
- Kerbl, B., et al. (2023). _3D Gaussian Splatting for Real-Time Radiance Field Rendering_. ACM Transactions on Graphics.  
  [Paper & Project Page](https://repo-sam.inria.fr/fungraph/3d-gaussian-splatting/?utm_source=chatgpt.com)
- Khronos Group. _Vulkan Tutorial_.  
  [Official Documentation](https://docs.vulkan.org/tutorial/latest/?utm_source=chatgpt.com)
- wgpu.  
  [Official Repository](https://github.com/gfx-rs/wgpu?utm_source=chatgpt.com)

---

# Part II — Simulation Architecture

## Chapter 5. Simulation Loop, Timing & Execution Architecture

**Objective**

介紹模擬器的時間管理、物理與渲染的執行解耦，以及如何維持物理運算的穩定性與準確度。

### 5.1 Simulation Loop — Coupled vs. Decoupled

比較兩種不同的模擬器執行架構。

**Coupled Execution**

```text
Read Control Input
        ↓
   Physics Step
        ↓
  Update Sensors
        ↓
   Render Frame
        ↓
      Repeat
```

物理與渲染共用同一個執行迴圈，耗時的渲染可能阻塞物理運算。

**Decoupled Execution**

```text
       Physics Loop
            │
      State Snapshot
            │
     ┌──────┴──────┐
     ▼             ▼
 Rendering      Sensors
    Loop        Pipeline
```

物理引擎獨立推進模擬狀態，渲染器讀取已完成的狀態快照。

### 5.2 Timing & Multi-rate Simulation

物理、控制器、感測器與渲染器可以使用不同的更新頻率。

| Component        | Example Frequency |
| ---------------- | ----------------: |
| Physics          |          1,000 Hz |
| Robot Controller |            100 Hz |
| State Publishing |            100 Hz |
| Rendering        |             60 Hz |
| RGB Camera       |             30 Hz |

以上為示意設定，並非 SO-101 實際硬體規格。

區分兩個重要概念：

- **Fixed Timestep**：物理運算使用固定的時間步長，不受 Rendering FPS 影響。
- **Real-Time Factor (RTF)**：模擬時間與真實時間的推進比例。

\[
RTF=\frac{\Delta t_{simulation}}{\Delta t_{wall}}
\]

即使電腦無法維持即時模擬，也不應為了追趕真實時間而任意改變物理時間步長。

### 5.3 Software Engineering Patterns

介紹如何透過軟體架構避免渲染阻塞物理運算。

| Pattern                         | Purpose                             |
| ------------------------------- | ----------------------------------- |
| Multi-threading / Multi-process | 分離物理與渲染的執行環境            |
| Producer–Consumer               | Physics 生產狀態，Renderer 消費狀態 |
| Double / Triple Buffering       | 安全地交換完整的世界狀態            |
| Backpressure Management         | 避免慢速 Renderer 阻塞 Physics      |
| Interpolation                   | 平滑不同更新頻率下的畫面            |

對於互動式 Viewer，可以允許 Renderer 跳過過時的狀態，直接讀取最新的 Snapshot。

但對於需要精確 Observation–Action 對應的 Robot Learning，則可能需要採用 Lockstep Simulation。

### 5.4 Physics Accuracy & Validation

執行架構良好，不代表物理模擬一定準確。

| Concept                   | Description              |
| ------------------------- | ------------------------ |
| Fixed Timestep & Substeps | 控制數值積分誤差         |
| Numerical Integration     | 選擇適當的積分方法       |
| Solver Iterations         | 改善約束求解的收斂程度   |
| Numerical Stability       | 避免震盪與數值發散       |
| Determinism               | 驗證結果的可重現性       |
| System Identification     | 根據實機數據校正物理參數 |

以 SO-101 為例，可以透過 Joint Step Response、Trajectory Tracking Error、Actuator Latency 和 Gripper Friction 驗證模擬結果。

### 5.5 Interactive Demo — Rendering Bottleneck

使用兩個並排的物理碰撞動畫，展示不同的執行架構。

| Parameter          | Simulation A | Simulation B |
| ------------------ | ------------ | ------------ |
| Architecture       | Coupled      | Decoupled    |
| Physics Timestep   | 1 ms         | 1 ms         |
| Execution          | Sequential   | Concurrent   |
| State Transfer     | Direct       | Snapshot     |
| Rendering Workload | Adjustable   | Adjustable   |

提供 **Rendering Workload Slider**，模擬渲染耗時增加的情況。

即時顯示：

- Physics Steps/sec
- Rendering FPS
- Simulation Time
- Real-Time Factor

預期結果是 Coupled Architecture 的物理運算速度受到渲染影響，而 Decoupled Architecture 在運算資源充足的情況下，可以維持物理更新頻率。

兩者使用相同的 Fixed Timestep，以避免將執行效能問題與數值積分誤差混淆。

**Key Takeaways**

> Physics should advance according to simulation time, not rendering time.

> A slow renderer should reduce visual throughput, not change the laws of physics.

**References**

- Erez et al. (2015). _Simulation Tools for Model-Based Robotics: Comparison of Bullet, Havok, MuJoCo, ODE and PhysX._
- Glenn Fiedler (2004). _Fix Your Timestep!_
  https://gafferongames.com/post/fix_your_timestep/
- MuJoCo Documentation — Simulation.
  https://mujoco.readthedocs.io/en/stable/programming/simulation.html
- MuJoCo Documentation — Computation.
  https://mujoco.readthedocs.io/en/latest/computation/

---

## Chapter 6. Simulation Platforms & Live Demos

**Objective**

透過相同的 SO-101 機械手臂，展示不同模擬平台及 Physics–Rendering 組合，證明模擬器並非不可拆解的單一系統。

### 6.1 Five Live Demos

| Demo                | Physics      | Rendering         | Purpose                                              |
| ------------------- | ------------ | ----------------- | ---------------------------------------------------- |
| 01. MuJoCo Native   | MuJoCo 4.0.1 | Built-in Viewer   | Lightweight robotics simulation                      |
| 02. Gazebo Harmonic | DART         | Ogre2             | Native robotics simulation architecture              |
| 03. Gazebo + Unreal | DART         | Unreal Engine 5.8 | Hybrid rendering and asset correspondence challenges |
| 04. Isaac Sim       | PhysX (TGS)  | Omniverse RTX     | Integrated high-fidelity simulation platform         |
| 05. MuJoCo + Bevy   | MuJoCo 4.0.1 | Bevy 0.20.1       | Renderer replacement with unchanged physics          |

All five demonstrations use a physics timestep of **2 ms (500 Hz)**.

### 6.2 Same Physics, Different Renderers

展示兩組物理引擎不變、渲染引擎抽換的實際案例。

```text
MuJoCo Physics
    ├── Built-in Viewer     [Demo 01]
    └── Bevy Renderer       [Demo 05]

DART (Gazebo Harmonic)
    ├── Ogre2               [Demo 02]
    └── Unreal Engine       [Demo 03]

PhysX
    └── Omniverse RTX       [Demo 04]
```

其中 Demo 03 重用 Demo 02 的物理後端，Demo 05 重用 Demo 01 的物理後端。

Demo 順序從原生平台出發，經過 Hybrid（Gazebo + Unreal）與 Integrated（Isaac Sim）兩種架構的對比，最後以 MuJoCo + Bevy 收尾，銜接 Chapter 7 的 Rust + Vulkan 探索路線。Demo 05 開場時可重播 Demo 01 的畫面或並排影片，提醒觀眾兩者使用同一個 Physics Backend。

投影片中以名稱稱呼 Demo（例如「MuJoCo + Bevy」），Repo 資料夾編號（`01-mujoco/` 至 `05-isaac/`）維持不變。

透過相同的 SO-101 機械手臂，展示三種物理引擎與五種渲染方案。

### 6.3 Engineering Observations

- **Native Integration** — MuJoCo、Gazebo、Isaac Sim 的原生整合架構。
- **Hybrid Simulation** — Gazebo + Unreal，展示跨引擎狀態同步與資產對應問題。
- **Renderer Replacement** — MuJoCo + Bevy，展示物理與渲染解耦。

**Key Takeaway**

> Physics and rendering are independently replaceable components, but cross-engine integration introduces additional engineering challenges.

**References**

- Todorov et al. (2012). _MuJoCo: A Physics Engine for Model-Based Control_.
- Xiang, F., et al. (2020). _SAPIEN: A SimulAted Part-Based Interactive ENvironment_. CVPR 2020.  
  [Paper](https://openaccess.thecvf.com/content_CVPR_2020/html/Xiang_SAPIEN_A_SimulAted_Part-Based_Interactive_ENvironment_CVPR_2020_paper.html?utm_source=chatgpt.com)
- RoboVerse / MetaSim, 2025.
- Gazebo Physics and Rendering Plugin Architecture.  
  [Official Documentation](https://gazebosim.org/docs/dome/comparison/?utm_source=chatgpt.com)

---

# Part III — Engineering Challenges & Lessons Learned

## Chapter 7. Engineering Challenges in Hybrid Simulation

**Subtitle: Lessons from Building a Camera-based Vehicle Simulator**

**Objective**

以實際專案的架構演進為主軸，說明物理與渲染解耦後，資產對應、時間同步與狀態權威（State Authority）的工程成本，最後歸結到 Single Source of Truth。

專案背景只描述為「a camera-based vehicle perception project」，不展示原始載具與用途。投影片以 Clearpath Husky UGV 作為示意載具；所有實際事件與數字皆標註「from the original project」，不得當成 Husky 的量測結果。

### 7.1 The Journey

```text
Isaac Sim → Gazebo + Godot → Gazebo + Unreal → Custom Physics + Vulkan
```

| Stage                   | Accessibility | Visual Fidelity | Physical Consistency | Why We Moved On                          |
| ----------------------- | :-----------: | :-------------: | :------------------: | ---------------------------------------- |
| Isaac Sim               |       ✗       |        ✓        |          ✓           | 團隊成員的電腦無法執行                   |
| Gazebo + Godot          |       ✓       |        ✗        |          ✓           | 畫面品質不足以支撐視覺感知               |
| Gazebo + Unreal         |       ✓       |        ✓        |          ✗           | Unreal 資產沒有可供 Gazebo 使用的物理表示 |
| Custom Physics + Vulkan |       ✓       |        ✓        |          ✓           | 代價是極高的開發與維護成本               |

每一次架構轉換都只能同時滿足三個目標中的兩個；最後一步以工程成本換取三者兼顧。

### 7.2 The Breaking Point — Assets Without Physics

本章核心。以 Husky 示意：

```text
Unreal World (Visual)            Gazebo World (Physics)
  hills, rocks, trees              flat plane only
          │                                │
   Husky drives here   ──────▶   Husky floats / passes through rocks
```

地面車持續與地形接觸，Collision 與 Visual 不一致會立即暴露，比飛行載具更適合說明此問題。

當時面對的兩個選擇：

| Option                              | Cost                                   |
| ----------------------------------- | -------------------------------------- |
| 將 Unreal 幾何匯出為 Gazebo Collision | 多維護一條 Asset Pipeline              |
| 由 Unreal 擁有碰撞判定              | State Authority 拆分到兩個引擎         |

原專案實際採用後者：Gazebo 只保留載具物理與一小塊起始地面，目標物狀態與碰撞事件由 Unreal 擁有，並透過帶 session / epoch / sequence 的事件協定回傳。同一套程式因此同時存在兩種 Authority 模型（Godot 路徑仍由 Gazebo 擁有碰撞）。

### 7.3 What Else Broke

以下皆為原專案的實際事件，投影片以 Husky 圖示說明概念：

| Challenge                | What Happened (from the original project)                                                         |
| ------------------------ | ------------------------------------------------------------------------------------------------- |
| Temporal Synchronization | 舊影格與新姿態被配對使用；改為 pose-paired 原子發布後，同一 seed 由 3.205 m miss 變為 0.137 m hit |
| Silent Stale Renderer    | Renderer 畫面凍結但檔案持續更新，900 張訓練影像只有 33 張相異，導致三次 detector 重訓失敗         |
| Geometry Consistency     | 物理端碰撞體與畫面上的目標尺寸不符，物理接觸、畫面接觸與計分三者不一致                            |
| Coordinate Transformation | 同一份 ENU/FLU 真值需轉換為 Godot `(E, U, -N)` 公尺與 Unreal `(E, -N, U)` 公分                    |

### 7.4 Resolution — Single Source of Truth

最終的自建引擎將所有資料源自同一份場景描述：

```text
OpenUSD Stage (Authoring)
        │
   Runtime Scene
        │
   ┌────┴────┐
   ▼         ▼
Physics    GPU Scene
 World         │
   │        Renderer
Simulation
```

設計原則：

- 同一份資產同時產生 Collision 與 Visual，從架構上消除資產對應問題。
- Physics 擁有權威狀態；Renderer 只消費狀態，不推進物理。
- 使用明確的 Simulation Clock，物理時間不由 Rendering Frame 推導。
- 影像與產生它的姿態成對傳遞，避免時間錯位。

此段自然銜接 Chapter 8：Simulation-Ready Asset 必須同時具備 Visual 與 Physical 表示。

### 7.5 Reproduction — Husky A300 Asset Mismatch

已實作於 `husky-outdoor` 分支（commit `47f2ff5`，尚未合併至 `main`）。Clearpath Husky A300 在五組 Demo 中跑同一段軌跡；`HUSKY_FIELD=mismatch` 時，交通錐的 Collider 仍在車道旁，但所有 Renderer 把它畫在車道中央，Husky 因此直接穿過它。

兩種模式的 `run.csv` 在每個物理引擎中逐位元組相同，差異只存在於渲染端。這是在單一 Repo 內重現同類問題，不是原專案的畫面。

影片：`out/husky-field/comparison.mp4`（Aligned vs. Render offset）、`out/04-gazebo-unreal/husky-mismatch/husky.mp4`。

**Key Takeaway**

> Decoupling physics and rendering increases flexibility, but introduces consistency and synchronization challenges.

**Primary Reference**

- _RoboVerse: Towards a Unified Platform, Dataset and Benchmark for Scalable and Generalizable Robot Learning_. 2025.  
  [arXiv:2504.18904](https://arxiv.org/abs/2504.18904?utm_source=chatgpt.com)  
  特別參考 MetaSim Architecture 與 Hybrid Simulation 章節。
- MetaSim — Hybrid Rendering: MuJoCo Physics + Isaac Sim Renderer.  
  [Official Documentation](https://roboverse.wiki/metasim/features/hybrid_rendering?utm_source=chatgpt.com)

RoboVerse 是整場報告最值得引用的近期研究之一，因為它直接展示了跨模擬器抽象介面與物理、渲染混合搭配的架構。

---

## Chapter 8. From Real Objects to Simulation-Ready Assets

**Subtitle: A Case Study of Spoon Reconstruction**

**Objective**

分享如何將真實物體轉換成可用於機器人模擬的資產，以及視覺重建與物理建模之間的差異。

### 8.1 Initial Objective

將真實世界的湯匙重建到模擬器中，讓 SO-101 可以進行操作。

### 8.2 Attempt 1 — Gaussian Splatting

```text
Real Object
     ↓
Multi-view Image Capture
     ↓
Camera Pose Estimation
     ↓
Gaussian Splatting Optimization
     ↓
Reconstructed Object
```

解釋 3DGS 的基本概念，以及為什麼它適合 Novel View Synthesis。

接著展示實際掃描結果，說明未達到預期的原因。

可能的技術挑戰：

| Challenge           | Description                             |
| ------------------- | --------------------------------------- |
| Specular Reflection | 金屬表面反光                            |
| Thin Geometry       | 薄片結構難以重建                        |
| Textureless Surface | 缺乏穩定的視覺特徵                      |
| Geometry Extraction | Gaussian Representation 不直接等於 Mesh |
| Physical Properties | 無法直接取得質量、慣性及摩擦參數        |

上述是可能的技術原因，必須和實際掃描結果區分。

### 8.3 Attempt 2 — Agent-assisted Reconstruction

改用 Agent Harness 操作 Blender，以可迭代的方式重建資產。

```text
Reference Images / Measurements
                ↓
             AI Agent
                ↓
          Blender Python API
                ↓
          Generate Geometry
                ↓
          Render & Inspect
                ↓
          Refine Geometry
                │
                └── Repeat
```

介紹 Agent Harness 如何協調程式碼生成、Blender 操作、結果檢查與迭代修改。

這個流程是建議的架構示意，Agent 應根據你實際使用的 Harness 補上正確的工具與流程。

### 8.4 Simulation-Ready Asset

完整的模擬資產不只有視覺外觀。

| Visual Asset       | Physical Asset      |
| ------------------ | ------------------- |
| Visual Mesh        | Collision Mesh      |
| Material           | Mass                |
| Texture            | Center of Mass      |
| Surface Appearance | Inertia Tensor      |
| UV Mapping         | Friction            |
| Scale              | Physical Dimensions |

### 8.5 Lessons Learned

建議使用四張實際圖片並排：

```text
Real Object    Gaussian Splatting    Blender Model    In Simulator
    [A]                [B]                [C]              [D]
```

重點比較 Gaussian Splatting 與 Blender 重建的目的、限制，以及整合至物理引擎的難度。

**Key Takeaway**

> A visually realistic asset is not necessarily a simulation-ready asset.

**References**

- Kerbl, B., Kopanas, G., Leimkühler, T., & Drettakis, G. (2023). _3D Gaussian Splatting for Real-Time Radiance Field Rendering_. ACM Transactions on Graphics.  
  [arXiv:2308.04079](https://arxiv.org/abs/2308.04079?utm_source=chatgpt.com)
- Jiang, et al. (2024). _GaussianShader: 3D Gaussian Splatting with Shading Functions for Reflective Surfaces_. CVPR 2024.  
  [Paper](https://openaccess.thecvf.com/content/CVPR2024/html/Jiang_GaussianShader_3D_Gaussian_Splatting_with_Shading_Functions_for_Reflective_Surfaces_CVPR_2024_paper.html?utm_source=chatgpt.com)  
  這篇特別適合用來解釋反光材質對 Gaussian Splatting 的挑戰。
- Blender Python API.  
  [Official Documentation](https://docs.blender.org/api/current/?utm_source=chatgpt.com)

---

## Chapter 9. Conclusion & Discussion

總結整場報告的四個工程觀念。

| Principle              | Description                      |
| ---------------------- | -------------------------------- |
| Separation of Concerns | 物理與渲染具有不同職責           |
| Replaceable Backends   | 透過抽象介面建立可替換的模擬器   |
| Single Source of Truth | 維持跨引擎的世界狀態一致性       |
| Simulation Fidelity    | 物理、視覺及時間精度需要分別驗證 |

**Final Slide**

> Physics determines behavior.  
> Rendering determines appearance.  
> Architecture keeps them consistent.  
> Assets connect simulation to reality.

---

# Paper Reference List

建議簡報最後放置一至兩張 References Slide，不必每個章節都堆疊大量論文。

| ID  | Paper                                                                                                                                                                                                                                                                             | Venue / Year  | 用途                            |
| --- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------- | ------------------------------- |
| R1  | [MuJoCo: A Physics Engine for Model-Based Control](https://ieeexplore.ieee.org/abstract/document/6386109/authors?utm_source=chatgpt.com)                                                                                                                                          | IROS 2012     | 物理引擎基本原理                |
| R2  | [Simulation Tools for Model-Based Robotics: Comparison of Bullet, Havok, MuJoCo, ODE and PhysX](https://homes.cs.washington.edu/~todorov/papers/ErezICRA15.pdf?utm_source=chatgpt.com#page=1)                                                                                     | ICRA 2015     | 物理引擎比較                    |
| R3  | [The Rendering Equation](https://doi.org/10.1145%2F15886.15902?utm_source=chatgpt.com)                                                                                                                                                                                            | SIGGRAPH 1986 | 渲染理論                        |
| R4  | [SAPIEN: A SimulAted Part-Based Interactive ENvironment](https://openaccess.thecvf.com/content_CVPR_2020/html/Xiang_SAPIEN_A_SimulAted_Part-Based_Interactive_ENvironment_CVPR_2020_paper.html?utm_source=chatgpt.com)                                                            | CVPR 2020     | Robotics Manipulation Simulator |
| R5  | [RoboVerse: Towards a Unified Platform, Dataset and Benchmark for Scalable and Generalizable Robot Learning](https://arxiv.org/abs/2504.18904?utm_source=chatgpt.com)                                                                                                             | 2025          | Hybrid Simulation               |
| R6  | [3D Gaussian Splatting for Real-Time Radiance Field Rendering](https://arxiv.org/abs/2308.04079?utm_source=chatgpt.com)                                                                                                                                                           | SIGGRAPH 2023 | Gaussian Splatting              |
| R7  | [GaussianShader: 3D Gaussian Splatting with Shading Functions for Reflective Surfaces](https://openaccess.thecvf.com/content/CVPR2024/html/Jiang_GaussianShader_3D_Gaussian_Splatting_with_Shading_Functions_for_Reflective_Surfaces_CVPR_2024_paper.html?utm_source=chatgpt.com) | CVPR 2024     | 反光物體重建                    |

其中最建議優先閱讀的是 **R1、R2、R5、R6、R7**，與你的報告內容最直接相關。

# Instructions for Presentation Agent

以下可一併交給製作簡報的 Agent。

```markdown
# Presentation Requirements

Title:
Robotics Simulation: Fundamentals, Architecture & Engineering

Subtitle:
From Physics Engines to Simulation-Ready Assets

Audience:
Software engineers, robotics engineers, AI researchers,
and technically experienced developers.

Duration:
Approximately 60 minutes.

Language:
English slide titles and technical terminology.
Traditional Chinese speaker notes.

Visual Style:

- Technical engineering presentation.
- Clean, minimal, high-contrast layout.
- Prefer architecture diagrams over paragraphs.
- Prefer comparison tables over long bullet lists.
- Use consistent colors to represent physics, rendering,
  simulation state, and sensor data.

Content Requirements:

- Use the SO-101 robotic arm as a recurring example.
- Explain physics and rendering as independent components.
- Distinguish simulation platforms from engines and APIs.
- Include mathematical explanations, but avoid lengthy derivations.
- Include five cross-engine demonstrations.
- Emphasize hybrid simulation and state consistency.
- Include the spoon reconstruction engineering case study.
- Cite academic papers using reference IDs [R1]–[R7].
- Distinguish academic references from official documentation.

Constraints:

- Do not invent benchmark results or personal experiences.
- Do not present illustrative data as measured data.
- Do not fabricate project screenshots.
- Do not claim planned demos are already implemented.
- Do not turn the presentation into an RL tutorial.
- Reserve placeholders for actual demo recordings,
  screenshots, Gaussian Splatting results, and Blender assets.

Target:
20–25 slides, excluding reference slides.
```

整場報告的敘事主線可以濃縮為：

**Fundamentals → Architecture → Live Demonstrations → Engineering Challenges → Real-world Asset Reconstruction**

讓前半段建立理論基礎，中段透過 SO-101 Demo 驗證架構概念，最後回到你實際開發模擬器時遇到的問題。這樣比較像一場 Simulation Engineering 的技術分享，而不是各家模擬器的產品介紹。
