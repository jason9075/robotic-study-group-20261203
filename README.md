# Robotics Simulator: Physics & Rendering

讀書會（2026-12-03）的 demo 專案。同一支 **SO-101 機械手臂**，在不同模擬器裡做**同一個夾取放置任務**，
用來說明每個模擬器裡其實有兩個引擎：

- **物理引擎決定世界怎麼動**：關節動力學、接觸、摩擦、夾爪到底夾不夾得住。
- **渲染引擎決定世界長什麼樣**：光影、材質、相機畫面。

重點不是介紹每套模擬器的功能，而是展示這兩個引擎如何被**拆開、組合、替換**。

## 五種組合

| # | 目錄 | 物理 | 渲染 | 角色 |
|---|---|---|---|---|
| 1 | `01-mujoco/` | MuJoCo 4.0.1（2 ms） | MuJoCo 內建 viewer | 原廠搭配 |
| 2 | `02-mujoco-bevy/` | MuJoCo（沿用 01） | **Bevy 0.20.1** | 換渲染 #1：物理不動，換一個渲染器 |
| 3 | `03-gazebo/` | DART（Gazebo Harmonic，2 ms） | Ogre2 | 原廠搭配 |
| 4 | `04-gazebo-unreal/` | DART（沿用 03） | **Unreal Engine 5.8** | 換渲染 #2，加上「資產對應」問題 |
| 5 | `05-isaac/` | PhysX（Isaac Sim 6.2.0-rc.14，2 ms，TGS） | RTX | 原廠搭配 |

每個目錄都有自己的 `Justfile` 和 `README.md`，詳細設定在 [`docs/`](docs/README.md)。

## 兩個引擎之間只傳「姿態」

在換渲染的組合（2、4）裡，物理端每一幀把每個 URDF link 的世界座標姿態用 UDP 送出去
（`link-pose-v1`，預設 `127.0.0.1:15700`）。渲染端只負責把 mesh 擺到那些姿態上，
**本身完全沒有物理**（沒有剛體、碰撞、重力、運動學）。

```
物理（MuJoCo / Gazebo-DART） ──UDP link-pose-v1──▶ 渲染（Bevy / Unreal）
      ▲ common/trajectory.yaml                         ▼ 畫面
      └──── out/<demo>/run.csv（量測到的狀態，用來比較物理引擎）
```

- 渲染端只需要 URDF + STL（`assets/so101/`），不需要物理模型。
- 物理端只需要碰撞幾何，STL 對它來說只是外觀（01/03/05 的碰撞都是夾爪上的方塊 pad）。
- 兩邊唯一的約定是 [`common/SPEC.md`](common/SPEC.md)：同一個世界座標系（Z 朝上、公尺、四元數 `[w,x,y,z]`）、
  同一個場景（`common/scene.yaml`）、同一條關節軌跡（`common/trajectory.yaml`）、同一種 log 格式（`run.csv`）。

## 兩個「換掉」的故事

**故事一：物理不變，換渲染（01 → 02）。**
同一個 MuJoCo 模擬，先用 MuJoCo 自己的 viewer 看，再把 viewer 關掉（`--no-render`），
改由一個用 Rust 寫、零物理的 Bevy 程式接收 `link-pose-v1` 畫出來。手臂動作一模一樣，只有光影、材質、桌子變了。
甚至可以完全不跑物理，直接重播錄好的 `common/recordings/so101_pick.jsonl`（`just bevy replay`）——
渲染器分不出來，因為它本來就只看姿態。

**故事二：渲染不變，換物理（04 的 Unreal 同時接 Gazebo 和 MuJoCo）。**
同一個 Unreal build，先接 Gazebo-DART（`just unreal scene=matched`），關掉後改接 MuJoCo（`just unreal mujoco`），
Unreal 一行都不用改，畫面上的 `source:` 從 `gazebo-dart` 變成 `mujoco`
（對照圖：`out/04-gazebo-unreal/same_renderer_two_physics.png`）。
反過來看三個原廠組合（01 / 03 / 05）：同一條軌跡、同一個方塊，三個物理引擎的結果幾乎一樣但不完全一樣，
差異都記在 `run.csv` 裡，用 `just compare` 疊圖：

| 引擎 | 方塊最終 xy 誤差 | 最高抬升 z | 手臂關節追蹤 RMS | 備註 |
|---|---|---|---|---|
| 01 MuJoCo | 0.0 mm | 0.068 m | 0.0076 rad | 軌跡就是在 MuJoCo 裡用 IK 做出來的 |
| 03 Gazebo-DART | 0.3 mm | 0.070 m | 0.00002 rad | velocity-command 伺服模式，幾乎是理想追蹤 |
| 04 DART→Unreal（matched） | 0.3 mm | 0.070 m | 0.00000 rad | 物理同 03，Unreal 不影響物理 |
| 05 Isaac-PhysX | 0.4 mm | 0.069 m | 0.0074 rad | PD 增益與 01 相同 |

（2026-11-29 重跑的數字，見 `out/compare/summary.md` 與 `out/compare/compare.png`。）
值得在現場講的細節：夾爪閉合角度 MuJoCo 約 0.19 rad、DART/PhysX 約 0.20 rad；
DART 沒有扭轉摩擦，所以 03 必須把夾爪 pad 改成平行，否則方塊在夾爪裡會轉 16–48 度（`just gazebo pads-original`）。

## 資產對應問題（demo 4）

物理和渲染各自擁有一份場景。兩邊不一致時會發生什麼事：

| 模式 | Gazebo（物理） | Unreal（渲染） | 看到什麼 | `run.csv` 裡的證據 |
|---|---|---|---|---|
| `matched` | 有方塊 | 有方塊 | 正常夾取放置 | 夾爪停在 ~0.20 rad，方塊抬到 0.070 m |
| `render-only` | — | 有方塊 | 夾爪直接穿過方塊：**看得到、摸不到** | 夾爪閉到 -0.150 rad（指令極限），cube 欄位全是 NaN |
| `physics-only` | 有方塊 | — | 夾爪被看不見的東西擋住、還把它搬走：**摸得到、看不到** | 與 matched 完全相同 |

```bash
just unreal scene=matched
just unreal scene=render-only
just unreal scene=physics-only
```

解法的三種策略（04 README 有細節）：把碰撞資訊複製到物理端、由渲染端擁有碰撞並回報（render-event / ground query）、
或刻意忽略（純視覺物件）。

## 怎麼跑

根目錄的 `Justfile` 只負責轉發到各 demo 自己的 `Justfile`：

```bash
just                         # 列出根目錄 recipe
just mujoco viewer           # 01：MuJoCo 物理 + MuJoCo viewer（加 --loop 請用 01 的 recipe）
just bevy live               # 02：MuJoCo 物理（無視窗）+ Bevy 視窗
just bevy replay             # 02：不跑物理，重播錄好的姿態給 Bevy
just gazebo run              # 03：DART 物理 + gz sim GUI（Ogre2），循環播放
just unreal scene=matched    # 04：Gazebo 無頭 + Unreal 視窗；scene=matched|render-only|physics-only
just unreal mujoco           # 04 加碼：同一個 Unreal 改由 MuJoCo 驅動
just isaac run               # 05：Isaac Sim 視窗（PhysX + RTX），循環播放
just isaac colliders         # 05：同上，並把夾爪碰撞方塊畫成藍色
just mujoco                  # 不帶 recipe：列出該 demo 的所有 recipe

just verify-all              # 依序跑每個 demo 的無頭驗證（GPU 重的不會同時跑），最後跑 compare
just compare                 # 疊圖 01/03/04-matched/05 的 run.csv -> out/compare/compare.png + summary.md
just stop                    # 收掉 demo 可能留下的程序
just notify "訊息"           # 發一行進度到 Discord（webhook 在 .env，不要印出來）
```

第一次使用：`just setup`（01 的 uv 環境、03 的 Gazebo 檢查、02 的 Bevy 編譯）。
04 的 Unreal 專案另外要 `just unreal setup`（第一次編譯與匯入 mesh 需要數分鐘）。

需求：Linux、NVIDIA GPU（本機 RTX 3080 Ti 12 GB）、`uv`、`just`、Rust、Gazebo Harmonic（gz-sim 8）、
Isaac Sim（`~/isaacsim`，實際為 6.2.0-rc.14）、Unreal Engine 5.8（`~/Downloads/UnrealEngine`）。

## 現場 demo 注意事項

**開場順序（建議）**

1. `just mujoco viewer` — 原廠組合，先讓大家看懂任務。
2. `just bevy live` — 同一份 MuJoCo 物理，換成 Bevy。接著 `just bevy replay` 說明「渲染器只看姿態」。
3. `just gazebo run` — 第二個物理引擎（DART）。
4. `just gazebo stop` 後再 `just unreal scene=matched` → `render-only` → `physics-only`。每次切換前先關掉上一個。
5. **關掉 Unreal（`just stop`）之後**才開 `just isaac run`。
6. 最後秀 `out/compare/compare.png`。

**VRAM / 資源**

- **Isaac Sim 和 Unreal 絕對不要同時開**（12 GB VRAM；Isaac 渲染時約 3.2 GB，Unreal 編輯器更多，兩者加上螢幕錄影很容易爆）。
- 同一時間只能有一個程序綁 UDP 15700。Bevy 和 Unreal 若要同時接收，請改 `--listen` / port。
- 03/04 的 Gazebo 都用 `GZ_PARTITION` 隔離（03 預設 `so101`、04 用 `so101_04`），但仍建議一次只跑一個。
- 冷啟動時間：Isaac Sim 第一次 1–2 分鐘（shader 編譯），之後約 10 秒；Unreal 約 25 秒（第一次約 90 秒）。
  **上台前先各開一次暖機。**
- 每段結束都 `just stop`，再用 `nvidia-smi` 確認 VRAM 回到 ~0.5 GB。

**事先錄好的備案**（`out/` 不進 git，上台前在本機重跑一次 `just verify-all` 就會重新產生）

| demo | 備案 |
|---|---|
| 01 | `out/01-mujoco/so101_pick.mp4`、`out/01-mujoco/0*.png` |
| 02 | `just bevy replay`（不需要物理，只要錄好的 `common/recordings/so101_pick.jsonl`）；截圖 `out/02-mujoco-bevy/*/shot_*.png` |
| 03 | `out/03-gazebo/so101_pick_gazebo.mp4`、`out/03-gazebo/0*.png` |
| 04 | 三種模式截圖 `out/04-gazebo-unreal/{matched,render-only,physics-only}_*.png`、`modes_grid.png`（沒有影片） |
| 05 | `out/05-isaac/so101_pick.mp4`、`out/05-isaac/0*.png` |
| 比較 | `out/compare/compare.png`、`out/compare/summary.md` |

## 授權

專案程式碼為 [MIT](LICENSE)。`assets/so101/` 的 SO-101 描述檔與 mesh 來自
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)（Apache-2.0，見 `assets/so101/LICENSE`）；
由它衍生的 MJCF / SDF / USD / FBX 仍為 Apache-2.0。
