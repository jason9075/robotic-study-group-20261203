# Robotics Simulator: Physics & Rendering

2026-12-03 讀書會的 demo 專案。以 **SO-101 機械手臂**做同一個夾取任務，說明模擬器內部的兩個引擎：

- **物理引擎決定世界如何運動**：關節動力學、接觸、摩擦、夾不夾得住。
- **渲染引擎決定世界看起來如何**：光照、材質、相機影像。

重點不是逐一介紹各模擬器的功能，而是看這兩個引擎如何**拆分、組合、替換**。

## 五種組合

| # | 目錄 | 物理 | 渲染 | 角色 |
|---|---|---|---|---|
| 1 | `01-mujoco/` | MuJoCo | MuJoCo native | 原生組合 |
| 2 | `02-mujoco-bevy/` | MuJoCo | **Bevy** | 替換一：物理不變，換渲染 |
| 3 | `03-gazebo/` | DART（Gazebo Harmonic） | Ogre2 | 原生組合 |
| 4 | `04-gazebo-unreal/` | DART（Gazebo Harmonic） | **Unreal 5.8** | 替換二：物理不變，換渲染，並展示資產不對應 |
| 5 | `05-isaac/` | PhysX | RTX | 原生組合 |

## 兩引擎之間只交換「位姿」

替換組合（2、4）中，物理端每幀把每個 URDF link 的世界位姿以 UDP 送出（`link-pose-v1`，port 15700），
渲染端只負責把網格擺到該位置，**本身不含任何物理**。因為介面只有位姿，MuJoCo 也能驅動 Unreal、Gazebo 也能驅動 Bevy。

```
物理（MuJoCo / Gazebo）──UDP link-pose-v1──▶ 渲染（Bevy / Unreal）
       ▲ trajectory.yaml                         ▼ 畫面
       └──────── run.csv（量測值，用來比較物理差異）
```

## 資產對應問題（demo 4）

物理和渲染各自擁有一份場景，兩邊不一致時會發生什麼：

| 模式 | Gazebo（物理） | Unreal（渲染） | 看到的現象 |
|---|---|---|---|
| `matched` | 有方塊 | 有方塊 | 正常夾取 |
| `render-only` | 無 | 有 | 夾爪穿過方塊：看得到，摸不到 |
| `physics-only` | 有 | 無 | 夾爪在空中被擋住、舉起看不見的東西：摸得到，看不到 |

## 共同規格

所有 demo 遵守 [`common/SPEC.md`](common/SPEC.md)：同一個座標系、同一個場景（`common/scene.yaml`）、
同一條關節軌跡（`common/trajectory.yaml`），並輸出同格式的 `out/<demo>/run.csv`，
最後用 `tools/compare.py` 疊圖比較各物理引擎的差異。

## 執行

每個 demo 目錄都有自己的 `Justfile` 與 `README.md`，例如：

```bash
cd 01-mujoco && just --list
```

需求：Linux、NVIDIA GPU（Isaac / Unreal）、`uv`、`just`、Rust toolchain、Gazebo Harmonic、
Isaac Sim 6.0、Unreal Engine 5.8。

## 授權

本專案程式碼採 [MIT](LICENSE)。`assets/so101/` 的 SO-101 模型與網格來自
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)，採 Apache-2.0（見 `assets/so101/LICENSE`），
由其轉出的 MJCF / SDF / USD / FBX 等衍生檔同樣維持 Apache-2.0。
