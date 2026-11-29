# 02-mujoco-bevy — MuJoCo 管物理，Bevy 管渲染

01 用 MuJoCo 自己的 viewer 看結果。02 的物理完全一樣（直接跑 01 的 `run.py`），但畫面改由
**Bevy 0.20.1（Rust、wgpu）** 來畫。兩邊只靠一條 UDP 串流 `link-pose-v1` 連接
（規格見 `common/SPEC.md`）。

```
 ┌──────────── 物理 (01-mujoco/run.py) ──────────┐   UDP 127.0.0.1:15700     ┌────────── 渲染 (02-mujoco-bevy) ─────────┐
 │ MuJoCo 4.0.1, 2 ms step, 位置致動器, 接觸/摩擦 │  link-pose-v1 JSON, 60 Hz │ URDF visual + STL mesh、材質、燈光、陰影 │
 │ 依 trajectory.yaml 追關節目標                  │ ───────────────────────▶  │ 軌道相機、overlay (source/seq/rate)       │
 │ 每幀輸出: 8 個 URDF link 的世界座標位姿 + cube │  {links:{...}, objects:{}} │ 零物理: 只把收到的位姿貼到 mesh 上         │
 └───────────────────────────────────────────────┘                            └──────────────────────────────────────────┘
          或者：tools/link_pose_replay.py 播放 common/recordings/so101_pick.jsonl（完全沒有物理在跑）
```

## 哪一部分是物理、哪一部分是渲染

| | 誰負責 | 在哪裡 |
|---|---|---|
| 重力、關節 PD 控制、夾爪與方塊的接觸/摩擦、方塊被夾起來 | **MuJoCo**（物理） | `01-mujoco/run.py`、`01-mujoco/model/so101.xml` |
| 每個 link 在世界中的位姿（位置 + 四元數） | 物理算出，經 UDP 送出 | `link-pose-v1` 封包 |
| 長什麼樣子：STL 網格、顏色、桌子、燈光、陰影、相機、文字 overlay | **Bevy**（渲染） | `02-mujoco-bevy/src/` |

Bevy 這一側**沒有任何物理**：沒有剛體、碰撞、關節、重力，連正向運動學都沒有。它只讀 URDF 的
`<visual>`（mesh 檔名 + visual origin + 材質顏色），每個 URDF link 建一個空的 entity，
把 mesh 以 visual origin 掛在下面；收到封包時把 link entity 的 Transform 直接設成封包裡的位姿。
所以：

- 換掉物理引擎（例如 Gazebo、Isaac）只要它送出同樣的 `link-pose-v1`，這個渲染器一行都不用改。
- 沒有封包時畫面就停住（overlay 顯示 `STALE`），手臂不會自己掉下來：因為重力在物理那邊。
- 物體依名稱比對：封包 `objects` 裡有 `cube`，而且 Bevy 自己的場景也有 `cube`，才會畫出來。
  01 用 `--no-cube` 跑的時候封包裡沒有 cube，Bevy 就把它藏起來（這是 SPEC 規定的行為，04 會拿來做「看得到摸不到」的展示）。
  場景裡不認得的物體只會記一行 log，不會畫。

畫面左上角的 overlay 就是在講這件事：`RENDERER Bevy - zero physics`、`PHYSICS source = mujoco`、
`seq`、`sim_time`、`rate`（每秒收到的封包數）、links 8/8、渲染 fps。

## 座標系

封包是 SPEC 世界座標（Z 朝上、公尺、四元數 `[w,x,y,z]`），Bevy 是 Y 朝上。這裡**不逐一轉換位姿**，
而是讓所有場景內容都掛在一個 `WorldZUp` 根 entity 下面，它繞 X 軸轉 -90°（Z→Y）。整個程式只有這一個地方改變座標慣例。
四元數只有一個轉換：`[w,x,y,z]` → `Quat::from_xyzw(x,y,z,w)`。

## 網格怎麼載入（STL）

Bevy 不支援 STL，所以 `src/stl.rs` 自己讀（binary + ASCII，約 80 行），**在啟動時**直接讀
`assets/so101/assets/*.stl`，沒有在 build 時轉 glTF。理由：URDF + STL 是唯一的真實來源，
不需要產生、也不需要 commit 任何衍生檔。法向量依三角形重算（flat shading，適合 3D 列印件）。
13 個不同的 STL（17 個 visual）在啟動時一次載完（實測連同 GPU 初始化不到 0.3 秒），同一個 STL 共用一份 GPU mesh。
URDF 用 `roxmltree` 解析（`src/urdf.rs`），只讀 visual，關節/慣量/碰撞全部忽略。

## 使用

```bash
cd 02-mujoco-bevy
just build          # 第一次會編譯 Bevy
just live           # 演講用：Bevy 視窗 + 01 的 MuJoCo 物理在背景串流（MuJoCo 不開視窗）
just live-both      # MuJoCo 原生 viewer 和 Bevy 視窗同時開：同一份物理、兩個渲染器
just replay         # Bevy 視窗 + 播放錄好的封包：完全沒有物理在跑，畫面一模一樣
just run            # 只開渲染器，等任何來源送封包（另一個終端機用 just feed-live / just feed-replay）
just verify         # 無頭驗證：replay 和 live 各跑一次，overview + closeup 兩個鏡頭，離屏截圖
```

視窗操作：左鍵拖曳旋轉、右鍵拖曳平移、滾輪縮放、`O` 自動環繞、`R` 回預設視角、`C` 特寫、
`P`/`F12` 截圖（存到 `out/02-mujoco-bevy/manual_*.png`）、`Esc` 離開。

渲染器參數（`just run --help`）：`--listen HOST:PORT`、`--offscreen`（不開視窗，渲染到 image）、
`--size WxH`、`--camera overview|closeup`、`--auto-orbit`、`--shot-at t1,t2,...`（串流的 sim_time
跨過這些時間點時截圖）、`--exit-when-done`、`--timeout S`、`--out DIR`。

## 無頭驗證與輸出

`scripts/shoot.sh` 用 `--offscreen` 啟動渲染器（停用 winit，相機輸出到 GPU image，用 Bevy 的
`Screenshot::image` 存檔，不需要 display），再接上 replay 或 live 的封包來源，
在 sim_time = 0.5, 3, 5, 6.5, 8, 10, 11.5, 13, 14.9 s 截圖，結束時寫 `stats.json`
（收到幾個封包、平均封包率、fps、看到哪些 link、截圖清單）。

```
out/02-mujoco-bevy/replay_overview/  shot_*.png  stats.json  renderer.log
out/02-mujoco-bevy/replay_closeup/
out/02-mujoco-bevy/live_overview/    (01 的 MuJoCo 即時物理)
out/02-mujoco-bevy/live_closeup/
out/02-mujoco-bevy/window_overview/  (just shots-window：真的開視窗，截視窗畫面)
out/02-mujoco-bevy/live_nocube/      (01 用 --no-cube 跑：封包沒有 cube，Bevy 就不畫)
```

## 已知限制

- 方塊大小取自封包的 `size`，沒有的話用 `scene.yaml` 的 0.03 m；顏色、桌子、目標標記都來自 `common/scene.yaml`。
  桌腳與地板只是裝飾。
- 01 的夾爪碰撞是比外型略大 1~2 mm 的方塊，所以特寫時夾住的方塊和夾爪 mesh 之間可能看到一點點縫，
  這是物理模型的特性，不是渲染器的問題。
- 封包率顯示的是渲染器實際收到的速率（過去 1 秒的封包數），封包內容只套用最新的一個。
