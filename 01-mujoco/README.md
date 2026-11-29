# 01-mujoco — MuJoCo 物理 + MuJoCo 原生 viewer

SO-101 手臂做同一個 pick-and-place：從 `common/scene.yaml` 的起點夾起 3 cm 方塊、抬起、搬運、
放到目標、鬆開、回 home。這個 demo 的物理和渲染**都**是 MuJoCo，是整個系列的基準線；
同時它也產出所有其他 demo 依賴的共用檔案（scene / trajectory / 錄製 / 工具）。

## 哪部分是物理、哪部分是渲染

| 部分 | 檔案 | 負責什麼 |
|---|---|---|
| **物理模型** | `model/so101.xml`（由 `scripts/build_mjcf.py` 從 URDF 產生） | 剛體、質量/慣量、關節、位置致動器、碰撞幾何 |
| **物理場景** | `so101_mj/common.py::build_spec` | 加上桌面、方塊（質量/摩擦）、重力、2 ms 步長 |
| **物理迴圈** | `so101_mj/sim.py::Sim` | 每 2 ms `mj_step`；軌跡線性內插 → 致動器目標 |
| **渲染（視窗）** | `run.py --viewer` | MuJoCo 原生 viewer（OpenGL），只讀 `MjData` 畫出來 |
| **渲染（離屏）** | `run.py --headless` | `mujoco.Renderer`（EGL）存截圖 / 影格 / mp4 |
| **渲染（外部）** | `run.py --publish` | 每幀把各 link 的世界姿態用 `link-pose-v1` UDP 送出去，給 Bevy / Unreal 畫 |

連接方式：物理迴圈固定以模擬時間推進，掛上兩個「hook」——100 Hz 的 CSV 記錄，以及 60 Hz 的
「frame」消費者（viewer 同步、離屏截圖、UDP 發佈、JSONL 錄製）。渲染器從不改變物理狀態，
所以拿掉 viewer、換成離屏渲染或外部渲染器，物理結果完全一樣（CSV 逐位元相同）。

`link-pose-v1` 只送「每個 URDF link 的世界姿態 + 物件姿態」，渲染端只需要 URDF + STL，
完全不需要 MuJoCo 模型 —— 這就是物理和渲染之間的介面。

## 快速開始

```bash
cd 01-mujoco
just setup          # uv sync（mujoco 4.0.1、numpy…）
just verify         # 無頭跑一次 + 從 run.csv 檢查成功條件（PASS/FAIL）
just viewer         # 現場：MuJoCo 原生 viewer，即時、無限循環
just viewer-publish # 現場：viewer + link-pose-v1 → 127.0.0.1:15700
just publish        # 無視窗物理伺服器，只串流 link-pose-v1（畫面交給外部渲染器）
just replay         # 不跑物理，直接重播 common/recordings/so101_pick.jsonl
just compare        # 產生 out/01-mujoco/compare.png
```

`run.py` 參數：`--headless | --viewer`、`--publish [host:port]`、`--record file.jsonl`、`--loop`、
`--no-cube`（物理場景沒有方塊，夾爪會夾空）、`--frames <fps>`、`--no-render`、`--realtime`。

## 輸出（`out/01-mujoco/`，git-ignored）

- `run.csv` — 100 Hz，欄位完全依 SPEC；關節是**量測值**，不是目標值
- `result.json` — 最終方塊姿態與放置誤差
- `00_home_*.png` … `06_end_*.png` — 關鍵時刻截圖（overview / closeup 兩個相機）
- `frames/frame_*.png`（10 fps）與 `so101_pick.mp4`（有 ffmpeg 時）
- `compare.png` — `tools/compare.py` 的輸出

共用、有 commit 的產物：`common/scene.yaml`、`common/trajectory.yaml`、
`common/recordings/so101_pick.jsonl`（60 Hz、901 包、15 s）。

## 結果（MuJoCo 4.0.1，dt = 2 ms）

| 項目 | 數值 |
|---|---|
| 方塊起點 | (0.200, 0.100, 0.015) m |
| 放置目標 | (0.200, −0.100, 0.015) m |
| 方塊最終位置 | (0.20000, −0.09999, 0.01496) m |
| xy 誤差 | 0.01 mm（容許 10 mm）→ **PASS** |
| 最大抬升高度 | 方塊中心 z ≈ 0.068 m |
| 方塊最終 yaw / 傾斜 | −0.03° / 0.0° |
| 手臂追蹤 RMS 誤差 | ≈ 0.008 rad（夾爪除外，它被方塊擋住是刻意的） |

穩健度（用同一條軌跡，擾動場景）：方塊起點 y ±8 mm、x +8 mm / −5 mm、dt 1 ms、方塊質量 ×3、
摩擦 0.5 都仍然成功；x −8 mm 會失敗（固定夾爪壓到方塊頂上，見下面的夾爪說明）。

## 設計選擇（給其他 demo 參考）

**URDF → MJCF**：自己寫轉換器（`scripts/build_mjcf.py`），保留 URDF link 名稱當 body 名稱，
body frame = URDF link frame（慣量用 `<inertial>` 明確給，不會移動 frame），所以
`link-pose-v1` 直接讀 `xpos/xquat` 即可。STL 以相對路徑引用 `assets/so101/assets/`，不複製。

**碰撞幾何（夾爪）**：MuJoCo 對 mesh 用凸包碰撞；固定夾爪和手腕是同一個列印件，凸包會把兩爪
中間填滿，什麼都夾不起來。所以機器人**只有**基本幾何碰撞：兩爪內側各一個 box pad
（6 × 15 × 42 mm）加上指尖小 box（防止穿桌），所有 STL 都只做視覺。手臂其他 link 在這個任務
不會碰到東西，所以沒有碰撞（更快、沒有假的自碰撞）。pad 的位置是從 STL 截面量出來的。

**致動器 / 增益**（在 `build_mjcf.py` 的 `JOINT_PARAMS`，有註解）：MuJoCo `<position>`
致動器，kp 120–150（肩/肘）、80（腕）、50（roll），kv 1–5；armature 0.01–0.03 模擬 STS3215
減速後的轉子慣量並讓 2 ms 步長穩定；力矩上限 3–6 N·m。kp 偏高是為了讓開迴路的關節目標下
重力下垂 < 0.5°。夾爪力矩上限 1.2 N·m（指尖約 14 N）：軌跡把夾爪目標下到 −0.15 rad（穿過方塊），
伺服飽和後就是「夾緊」，量到的夾爪角約 0.19 rad。

**接觸**：elliptic friction cone、`impratio = 10`、pad 與方塊 `condim = 4`（含扭轉摩擦）——
夾持時方塊不滑、不轉。方塊 restitution 0 以臨界阻尼的 `solref` 表示。

**軌跡怎麼來的**（`scripts/author_trajectory.py`）：在 MuJoCo 裡做 damped-least-squares IK，
讓夾爪垂直朝下、夾合方向對齊世界 x 軸，求 hover / 中途 / 夾取 / 抬起 / 搬運 / 放下各姿態；
垂直移動多放一個中途 keyframe，讓關節線性內插時仍接近垂直。夾取點刻意讓方塊離固定爪 6 mm
（給其他引擎追蹤誤差的餘裕），合爪時由活動爪把方塊推向固定爪。接著真的模擬一次，把殘差
（< 1 mm）回饋到放置點再解一次 IK。總長 14 s（+1 s 靜置），速度慢到其他引擎跟得上。

**時間**：CSV 的 `t` 用整數步數 × dt，避免 `d.time` 浮點累積誤差，行與行剛好 0.01 s。
中途被中斷的 live 執行（關 viewer、Ctrl-C）不會覆蓋好的 `run.csv` / 錄製（先寫 `.partial`）。

## 檔案

```
01-mujoco/
  Justfile, README.md, pyproject.toml, uv.lock
  run.py                     主程式（headless / viewer / publish / record）
  model/so101.xml            產生的 MJCF（不要手改，改 build_mjcf.py 後 `just build-model`）
  so101_mj/common.py         路徑、場景建構、軌跡內插
  so101_mj/sim.py            物理迴圈、CSV、放置誤差
  so101_mj/linkpose.py       link-pose-v1 封包 + UDP
  so101_mj/ik.py             IK（只在編寫軌跡時用）
  scripts/build_mjcf.py      URDF → MJCF
  scripts/author_trajectory.py  產生 common/trajectory.yaml
  scripts/check_run.py       從 run.csv 判定成功
  scripts/udp_listen.py      測試用 link-pose-v1 接收器
```
