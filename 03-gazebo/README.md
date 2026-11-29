# 03-gazebo — Gazebo Harmonic：DART 物理 + Ogre2 渲染

SO-101 在 Gazebo Harmonic（gz-sim 8.15）裡做跟其他 demo 一樣的夾取放置任務：
同一份 URDF、同一個 `common/scene.yaml`、同一條 `common/trajectory.yaml`，log 也是同一種 `run.csv` 格式。
這個 demo 跟 01（MuJoCo）的差別只在「物理引擎」和「渲染器」。

## 哪些是物理、哪些是渲染

| | 物理（DART，在 gz-sim server 裡） | 渲染（Ogre2） |
|---|---|---|
| 看什麼 | `<collision>`、`<inertial>`、joint、`<surface>` 摩擦 | `<visual>`（URDF 的 STL mesh）、材質、燈光 |
| 手臂 | 只有夾爪有碰撞：每支 jaw 一塊內側 pad + 一塊指尖方塊（box），其他 link 只有質量沒有碰撞 | 原本的 STL mesh，完全沒改 |
| 誰在跑 | `gz sim -s`：Physics system（`gz-physics-dartsim-plugin`），2 ms 一步 | GUI 視窗（`gz sim` 的 3D View），或 server 裡的 camera sensor（離屏 EGL） |
| 輸出 | joint 角度、各 link／方塊的世界座標 pose | 畫面：GUI 或 `out/03-gazebo/*.png` |

兩邊透過 **ECM（Entity Component Manager）裡的 pose** 接起來：DART 每走一步就把 link pose 寫回 ECM，
SceneBroadcaster 把 pose 送給 GUI，Sensors system 用同一份 pose 去擺 Ogre2 場景再拍照。
渲染器從頭到尾看不到碰撞形狀，所以畫面上的夾爪 mesh 和實際在碰方塊的 box 不一樣，這是故意的（下面有說明）。

把 pose 送到外面也是一樣的道理：`pose_publisher.py` 讀 `/world/so101_pick/pose/info`，轉成 `link-pose-v1` 的 UDP 封包，
04 的 Unreal 收到之後只用 URDF 的 visual mesh 來畫，也就是**換掉渲染器、物理不動**。

```
common/trajectory.yaml ──► controller.py ──cmd_pos──► JointPositionController ─┐
                              ▲ (gz-transport)                                    │
                              │ joint_state / cube pose                           ▼
                         run.csv (100 Hz)                              DART（2 ms/step）
                                                                                  │ pose 寫回 ECM
                     ┌──────────────────────────────┬─────────────────────────────┤
                     ▼                              ▼                             ▼
             Ogre2 GUI（gz sim）          Ogre2 camera sensor（離屏）   pose/info ─► pose_publisher.py ─► UDP link-pose-v1 ─► 04 Unreal
                                              out/03-gazebo/*.png
```

## 快速開始

```bash
cd 03-gazebo
just setup        # 檢查 gz sim 8 跟 Python binding，並產生 model/world
just headless     # 無視窗驗證：run.csv、截圖、frames、mp4、result.json，最後印 PASS/FAIL
just run          # 講課用：開 gz sim GUI，軌跡一直循環播放
```

Python 用的是系統的 `python3`，Gazebo 的 Python binding（`gz.transport13`、`gz.msgs10`、`gz.sim8`）就裝在那裡，
另外只需要 PyYAML、NumPy、Pillow（Ubuntu 套件），所以不用建 venv，也沒有用 ROS。
所有程序共用 gz-transport 的 partition `$GZ_PARTITION`（預設 `so101`），不會跟機器上其他 Gazebo 互相干擾。

| recipe | 用途 |
|---|---|
| `just run [scene]` | GUI + 循環播放（講課用） |
| `just run-publish [scene] [addr]` | GUI + 同時送出 link-pose-v1 |
| `just headless [scene]` / `just verify` | 無視窗驗證，產出都放在 `out/03-gazebo/` |
| `just serve [scene] [addr]` | 完全沒有視窗，只跑物理並送出 link-pose-v1（給 04 用的物理端） |
| `just world [scene] [gui]` + `just control` + `just publish-poses [addr]` | 三個部分分開啟動（world 啟動時是暫停的，手臂停在 home） |
| `just scenes` | 三種 scene 模式各跑一次（headless） |
| `just pid` | 對照組：改用一般的力矩 PID（套 MuJoCo 的增益） |
| `just pads-original [gui]` | 對照組：用 01-mujoco 原本的 jaw pad，方塊會在夾爪裡晃 |
| `just compare` | 用 `tools/compare.py` 把 01 和 03 的 run.csv 疊在一起畫圖 |
| `just record` / `just listen` | 把 link-pose-v1 錄成 JSONL；收封包做 smoke test |
| `just stop` | 清掉殘留的 gz sim |

## scene 模式（給 04 用）

world 啟動時可以帶 `--scene matched|physics-only|render-only`（`just run <scene>`、`just serve <scene>`、`just world <scene>` 都可以）：

- `matched`、`physics-only`：Gazebo 裡**有**方塊。從 Gazebo 這邊看兩者完全一樣，差別只在 04 的 Unreal 有沒有畫方塊。
- `render-only`：Gazebo 裡**沒有**方塊，夾爪會直接閉合到 -0.15 rad，什麼都沒夾到。link-pose-v1 的 `objects` 是空的，`run.csv` 的 cube 欄位是 `nan`。

## 檔案

| 檔案 | 內容 |
|---|---|
| `scripts/build_world.py` | URDF 轉成 `models/so101/model.sdf`，`scene.yaml` 轉成 `worlds/so101_pick_<scene>.sdf`。增益、jaw pad、collision detector 的設定和註解都在這裡 |
| `models/so101/` | 產生出來的 SDF model；`meshes` 是指向 `assets/so101/assets` 的 symlink（STL 沒有複製一份） |
| `worlds/*.sdf` | 產生出來的 world：DART、2 ms、桌子、方塊、目標標記、兩台離屏相機、GUI 設定 |
| `scripts/gz_initial_state.py` | 在 server 裡跑的 Python system：iteration 0 時把關節設到軌跡的 home 姿勢 |
| `scripts/controller.py` | 播放軌跡、記錄 `run.csv`、存截圖跟 frames；可以順便發佈 link-pose-v1 |
| `scripts/pose_publisher.py` | Gazebo 轉 link-pose-v1 的 UDP bridge，可以單獨跑，也可以被 controller 匯入 |
| `scripts/launch_world.py` | 只啟動 world（帶 `--scene`、`--gui`） |
| `scripts/check_run.py` | 依 `run.csv` 判斷 PASS/FAIL，並算出追蹤誤差和方塊的擺動 |
| `scripts/udp_listen.py` | 收 link-pose-v1 封包的測試工具 |

## 物理設定

- **引擎**：world 的 `<physics type="dart">`，Physics system 明確指定 `gz-physics-dartsim-plugin`；步長 2 ms（`max_step_size` 0.002，real_time_factor 1），跟 SPEC 一致。
- **初始狀態**：SDF 在 gz-sim 8 沒有通用的「關節初始角度」欄位，所以用 `gz_initial_state.py`（透過 `gz-sim-python-system-loader`）在 iteration 0 把關節設成軌跡第一格。
- **關節控制**：每個關節一個 `JointPositionController`，開 `use_velocity_commands`。plugin 把位置誤差換算成速度命令，DART 用 SERVO actuator 去達成，力矩上限就是 SDF 的 `<effort>`（夾爪 1.2 N·m，肩和肘 6 N·m）。這種控制方式像真的伺服馬達：位置抓得很緊，但力量有上限。夾爪會被命令到 -0.15 rad（穿過方塊的位置），所以會用 1.2 N·m 去夾方塊，夾住時量到的角度約 0.2 rad，跟 MuJoCo 幾乎一樣。
- **碰撞**：只有 jaw 的 box 會碰撞，尺寸從 01-mujoco 複製過來。唯一的改動是**活動 jaw 的 pad 繞關節軸轉了 -0.2 rad**，讓它在夾住時（約 0.2 rad）跟固定 jaw 的 pad 平行（原因見下一節）。
- **摩擦**：方塊、桌子、pad 的 μ 都是 1.0（DART 對兩個表面取較小的值），restitution 0。
- **控制時序**：`controller.py` 每收到一則 `joint_state`（每個 physics step 一則）就送出下一步的目標，所以命令最多晚 1 到 2 步。軌跡時間就是 sim time（world 一開始是暫停的，由 controller 解除暫停）。

## 結果（headless，`just headless`）

詳細數字在 `out/03-gazebo/result.json`，`run.csv` 是 1501 行、100 Hz、0 到 15 s。

| 項目 | 03-gazebo（DART） | 01-mujoco（參考） |
|---|---|---|
| 方塊最後位置 | (0.1997, -0.1002, 0.0150) m | (0.2000, -0.1000, 0.0150) m |
| xy 誤差（容許 10 mm） | **0.34 mm → PASS** | 0.01 mm |
| 最高抬升 z | 0.070 m | 0.068 m |
| 搬運中方塊的旋轉（7.5–9 s） | 0.5–1.1° | 3.5–3.9° |
| 最後的傾斜／yaw | 0.0° / 0.0° | 0.0° / -0.03° |
| 夾住時的 gripper 角度 | 0.19–0.21 rad | 約 0.2 rad |
| 手臂關節追蹤誤差（最大） | ≤ 0.15°（servo 模式） | RMS 0.0076 rad |

- 產出：`out/03-gazebo/run.csv`、`result.json`、`00_home_*.png` 到 `08_end_*.png`（overview 和 closeup 兩台 Ogre2 離屏相機）、
  `frames/`（150 張，10 fps）、`so101_pick_gazebo.mp4`、`compare.png`（跟 01 疊圖），以及 `gui/`（GUI 模式的 run.csv 和 GUI 截圖）。
- **重現性**：headless、不開相機連跑 3 次，結果一模一樣（0.35 mm）。開相機的 headless 跟不開相機的 run.csv 最多差 0.012 rad，
  GUI 模式跟 headless 的 run.csv 在 6 位小數內完全相同。命令是透過 gz-transport 非同步送的，所以不保證每個 bit 都一樣。
- **三種 scene**：`matched`、`physics-only` 都 PASS（0.35 mm）。`render-only` 時 gripper 閉合到 -0.150 rad（穿過方塊原本的位置），cube 欄位是 nan。
- **方塊起點偏移**（同一條軌跡，`--cube-offset`）：y ±8 mm、x +8 mm、x -5 mm 都成功（y 偏移會整段帶到終點，誤差 7.8 mm 和 8.2 mm，仍在容許範圍內）。
  x -8 mm 失敗，因為固定 jaw 壓到方塊上面。這個範圍跟 01-mujoco 回報的一樣。
- **link-pose-v1**：模擬時間每秒約 55.6 包（SceneBroadcaster 的 pose/info），8 個 URDF link 加上 `cube`。
  跟 01 的錄檔 `common/recordings/so101_pick.jsonl` 在相同 sim time 比較，每個 link 的位置差最多 4.6 mm（wrist 以後），
  這也證明兩邊的 link frame 定義一致。錄檔在 `out/03-gazebo/so101_pick_gazebo.jsonl`（`just record`）。

## 試過的事（DART 跟 MuJoCo 不一樣的地方）

1. **關節控制：力矩 PID 和 servo 模式**（`just pid`）
   01-mujoco 的 position actuator 增益（kp 120–150、kd 4–5、力矩上限相同）直接搬到 `JointPositionController` 的力矩 PID 模式。
   結果不會爆，但手臂追蹤誤差到 3–7°，gripper 幾乎跟不上命令（誤差到 50°），方塊只被抬起約 4 mm 就掉了，**FAIL**（`out/03-gazebo/variants/pid.csv`）。
   MuJoCo 能用這組增益，是因為它有 armature（轉子慣量）和隱式積分的阻尼；DART 這邊的 PID 力矩是顯式算出來的。
   最後採用 `use_velocity_commands`（速度伺服加力矩上限），比較接近真實的 STS3215，也不用重新調一大組增益。
2. **方塊在夾爪裡像鐘擺一樣晃**（`just pads-original`，`--pad-twist 0`）
   直接用 01 的 jaw pad 時，雖然還是 PASS（1.0 mm），但搬運中方塊繞著夾持軸擺動 16–38°（另一次測試到 48°）；MuJoCo 只有約 4°。
   原因是兩片 pad 在 gripper = 0 時才平行，夾住時（約 0.2 rad）兩個面差了大約 11°，box-box 接觸每邊只剩約 1 個點。
   DART 沒有扭轉摩擦（MuJoCo 的 `condim=4` 有），所以沒有東西擋住這個轉動。
   把活動 jaw 的 pad 繞關節軸轉 -0.2 rad，讓它在夾住時跟固定 pad 平行，變成面對面接觸，擺動就降到 0.5–1.2°。
   這是 03 唯一跟 01 不同的碰撞幾何。
3. **DART 的 collision detector**（`--detector`，預設是 gz-physics 的 ode）
   用原本的 pad 各跑一次：ode 擺動 16–38°，bullet 3–4°，fcl 6–10°；指定 `dart` 跟 ode 的結果完全一樣。
   換成平行 pad 之後，ode 和 bullet 都是 0.35 mm、擺動 0.5–1.2°，fcl 是 0.30 mm、1.1–1.3°。所以預設不另外指定 detector。
4. **gripper 的最高速度**：夾爪 vmax 從 3 rad/s 降到 0.5 rad/s 時，方塊在抬起後掉落（閉合太慢，抬升開始時還沒夾緊），所以維持 3 rad/s。
5. **gz-sim 8.15 的 world reset**：呼叫 `/world/<w>/control` 的 `reset.all` 之後，PosePublisher 會被重建，`/model/cube/pose` 就不再發佈。
   所以循環模式不用 reset：手臂本來就會回到 home（軌跡最後一格），方塊用 `/world/<w>/set_pose` 放回起點，時間則從當下的 sim time 重新起算。
6. **一開始卡住約 3 秒**：GUI 模式下 server 回覆 unpause 的 control 請求要約 3 秒；Python binding 的阻塞式 `request` 會讓 subscriber callback 也停住，
   前 3 秒的命令因此全部掉了。現在 unpause 改用 `gz service` CLI 的子程序，不等它回覆。
   早期開相機的 headless 測試也受這個問題影響（RTF 0.82，結果有變動），修正之後 RTF 約 0.98，結果也穩定了。

## 已知問題

- 只有 jaw 有碰撞，其他 link（含 base）都不會碰到桌子或方塊。這個任務用不到，但手臂掃過桌面時不會被擋住。
- 碰撞的 box 跟畫面上的 jaw mesh 不完全重合：pad 比斜面多凸出約 1–2 mm，活動 jaw 的 pad 還多轉了 0.2 rad。所以夾住時畫面上看得到一點小縫，這是「物理用的形狀不等於渲染用的形狀」的例子。
- `use_velocity_commands` 是「完美」的速度伺服：只要沒碰到力矩上限，關節就完全照命令走（追蹤誤差 ≤ 0.15°）。這比真實的伺服理想，也比 MuJoCo 的 PD 更硬。
- 命令和 log 都走非同步的 gz-transport。每個 step 都會補送一次目標，log 也照 sim time 對齊，但不保證 bit-exact，負載很重時可能晚 1–2 步。
- 方塊 pose 每個 step 都有（PosePublisher），link-pose-v1 則來自 pose/info，模擬時間每秒約 55 包，不是剛好 60 Hz。暫停時也會繼續送同一個 sim time 的封包。
- GUI 模式會忽略 `--shots`（離屏相機加 GUI 放在同一個 server 會拖慢開頭），GUI 截圖請用 `--gui-shot T` 或 `just run-once`。
  GUI 的 Screenshot plugin 一定會存檔，但 service 不一定在 timeout 內回覆，所以 controller 用子程序送出請求、不等回覆。
- GUI 模式在 DISPLAY :0 上實際跑過（`out/03-gazebo/gui/`：截圖、run.csv、循環兩輪都成功），但沒有人在旁邊看過整段畫面。
- 世界是在暫停狀態下啟動的。GUI 裡也可以手動按 play，但那樣 controller 不會同步，請用 `just run`（或 `just world` + `just control`）。
