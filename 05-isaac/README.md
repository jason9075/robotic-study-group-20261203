# 05-isaac：Isaac Sim 6，PhysX 管物理，RTX 管渲染

SO-101 做和其他 demo 一樣的 pick-and-place（`common/scene.yaml` + `common/trajectory.yaml`）。
Isaac Sim 把兩個引擎裝在同一個程式裡：**PhysX** 決定世界怎麼動，**RTX** 決定世界長什麼樣子。
它們共用同一個 USD stage，但 `run.py` 的主迴圈把兩邊分得很清楚：

```text
for 每個 2 ms：
    robot.set_dof_position_targets(trajectory(t))   # 控制：關節位置目標
    SimulationManager.step()                        # 物理：PhysX 走一步，不渲染
    每 10 ms 記一行 run.csv                           # 讀回量測到的關節角與方塊位姿
需要畫面時：
    RenderingManager.render()                       # 渲染：RTX 畫目前狀態，不推進物理
```

## 執行

需要 Isaac Sim 6.x，預設路徑是 `~/isaacsim`。裝在別處的話設定 `ISAACSIM_ROOT=/path/to/isaacsim`。
不需要 `uv`，所有 Python 都透過 `scripts/isaac-python.sh` 用 Isaac Sim 內建的 Python 執行。

| 指令 | 作用 |
|---|---|
| `just run` | 開視窗、即時、無限重播（現場 demo 用）。關掉視窗就結束 |
| `just colliders` | 同上，另外把夾爪的碰撞盒畫成藍色，用來說明「物理看到的形狀」和 STL 外觀不一樣 |
| `just once` | 開視窗跑一次，寫出 `run.csv` 和視窗截圖 `windowed_viewport_03_carry.png` |
| `just headless` | 不開視窗。輸出 `run.csv`、`result.json`、RTX 截圖（overview/closeup 各 7 張）、10 fps 影格和 mp4 |
| `just verify` | `headless` 跑完後依 scene.yaml 的標準檢查 PASS/FAIL |
| `just physics-only` | 只跑物理、完全不渲染，輸出的 CSV 和有渲染時逐位元組相同 |
| `just compare` | 用 `tools/compare.py` 疊圖比較 01-mujoco 和本 demo |
| `just import` | 重新把 URDF 匯入成 USD（`model/so101/`）。只有 URDF 改了才需要 |
| `just stop` | 確認沒有殘留的 Isaac 行程 |

輸出都在 `out/05-isaac/`（可用 `--out` 或 `$OUTPUT_DIR` 改）。
第一次啟動 Isaac Sim 會編譯 shader，可能要 1 到 2 分鐘，之後每次啟動大約 10 秒。

## 哪些是物理、哪些是渲染

| 部分 | 屬於 | 在哪裡 |
|---|---|---|
| URDF → USD（連桿、關節、質量、慣量、外觀 mesh） | 兩邊共用的資產 | `scripts/import_urdf.py` → `model/so101/`（Isaac URDF importer，連桿 prim 名稱就是 URDF 連桿名） |
| PhysicsScene：500 Hz（2 ms）、TGS solver、CPU PhysX、重力 -9.81 | 物理 | `run.py` `build_stage()` |
| 關節驅動：PhysX articulation drive（位置控制 PD）、力矩上限、armature | 物理 | `run.py` `JOINT_PARAMS` |
| 碰撞形狀：桌子（box）、方塊（box）、夾爪內側 4 個 box pad | 物理 | `run.py` `PADS_*` |
| 摩擦 1.0、restitution 0（PhysicsMaterial） | 物理 | `run.py` `physics_material()` |
| 燈光（Dome、Distant、Sphere）、ACES tonemap、顏色材質、相機 | 渲染 | `run.py` `build_stage()` / `main()` |
| 桌腳、地板、綠色目標框 | 只有渲染，沒有碰撞 | `run.py` |
| STL mesh 外觀 | 只有渲染 | 匯入的 USD（匯入器另外產生的 convex hull 碰撞體在執行時被停用） |

兩邊怎麼接起來：PhysX 每一步把剛體位姿寫進 **Fabric**（Omniverse 的執行期場景資料），RTX 從
Fabric 讀位姿來畫。USD 檔本身只是初始狀態，模擬過程中不會改它。

## 設計選擇（以及原因）

- **碰撞用 box，不用 STL**：PhysX 會把每個 STL 做成 convex hull。固定夾爪和手腕是同一個列印件，
  它的 hull 會把兩爪之間的空隙填滿，什麼都夾不起來。所以和 01-mujoco 一樣，匯入器產生的 mesh
  碰撞體全部停用（17 個），改在 `gripper_link` 和 `moving_jaw_so101_v1_link` 上各加一個內側 pad
  和一個指尖 box，尺寸和 01-mujoco 相同。用 `just colliders` 可以看到它們。
- **增益和 01-mujoco 相同（SI 單位）**：kp 120 到 150 Nm/rad、力矩上限 6 Nm。夾爪力矩上限 1.2 Nm，
  軌跡故意把夾爪命令到方塊「裡面」（-0.15 rad），讓力矩飽和後輕輕夾住。USD 的角度驅動以「度」
  為單位，所以 `run.py` 寫入時乘上 π/180。阻尼 = MuJoCo 的 kv 加上關節被動阻尼。
- **contact offset 2 mm、rest offset 0**：PhysX 預設的 contact offset 對 3 cm 方塊太大。
- **PhysX → Fabric，而不是 → USD**：每 2 ms 把位姿寫回 USD 會觸發大量 USD 變更通知，
  物理迴圈會比即時慢（15 s 的模擬要 20 s）。改走 Fabric 後只要 9 s，CSV 完全相同。
- **強制使用 PhysX**：Isaac Sim 6 也有 Newton 物理引擎，`run.py` 用啟動參數鎖定 PhysX，
  並在 log 印出實際使用的引擎。

## 結果（2026-11-29，Isaac Sim 6.2.0-rc.14）

`just verify`：PASS。方塊最後在 (0.20027, -0.09974, 0.01500) m，目標 (0.200, -0.100, 0.015)，
xy 誤差 0.38 mm，傾斜 0.0°，yaw +0.2°，最高抬到 z = 0.0687 m。

- 和 01-mujoco 比較（`out/05-isaac/compare_mujoco_vs_isaac.png`）：手臂關節角在整段軌跡最多差
  0.0036 rad，夾住時夾爪角 0.205 rad（MuJoCo 0.19）。PhysX 夾住時方塊被往夾爪方向拖約 4 mm、
  傾斜約 4°，抓穩後回正，放下時比 MuJoCo 高大約 1 mm 才鬆開。
- headless 有渲染、headless 不渲染、開視窗三種跑法的 `run.csv` 逐位元組相同（`cmp`），
  證明渲染不影響物理。
- 效能：只跑物理 15 s 模擬約 9 s 牆鐘時間。headless 加 RTX 截圖和 151 張影格約 22 s。
  開視窗時以即時速度跑（約 15.5 s）。GPU 記憶體大約 3.2 GB。
- `--loop` 重播：第 2 次的 xy 誤差 0.41 mm（重設關節和方塊時沒有重新載入 stage）。

## 檔案

```text
05-isaac/
  Justfile, README.md
  run.py                    # 建 stage、跑軌跡、寫 CSV、RTX 截圖（headless 或開視窗）
  scripts/isaac-python.sh   # 唯一的 Python 入口（ISAACSIM_ROOT，預設 ~/isaacsim）
  scripts/import_urdf.py    # URDF → USD（Isaac URDF importer）
  scripts/check_run.py      # run.csv PASS/FAIL
  model/so101/              # 匯入產生的 USD（已 commit，避免現場重新匯入）
```

## 已知限制

- 這台機器裝的是 Isaac Sim **6.2.0-rc.14**（release candidate），不是 6.0 正式版。用到的 API
  （`isaacsim.core.experimental.prims`、`SimulationManager`、`RenderingManager`、URDF importer 3.11）
  都是 6.x 的新 API，沒有用到 `omni.isaac.*`。
- 夾爪 pad 是 box，會比斜面造型的 STL 爪面凸出 1 到 2 mm，所以夾住時畫面上方塊和爪子之間有一點空隙
  （和 01-mujoco 一樣）。
- 開視窗模式的畫面是用程式截圖確認的（`windowed_viewport_03_carry.png`），沒有人實際盯著視窗看過。
- 沒有實作 `link-pose-v1` 串流，SPEC 也沒有要求 05 要做。
