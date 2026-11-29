# Demo 04（Unreal 端）：Unreal Engine 5.8 只負責渲染

這個資料夾是 demo 04「Gazebo 算物理、Unreal 畫畫面」的 **Unreal 這一半**。
Unreal 在這裡 **不跑任何物理**：場景裡沒有 physics body，所有 collision 都關掉。它只做一件事：
從 UDP 收 `link-pose-v1` 封包，把每個 URDF link 擺到封包說的位置，然後用 Lumen 算光影畫出來。

```
 物理（Gazebo / DART，或任何 link-pose-v1 sender）           渲染（Unreal 5.8，這個資料夾）
 ┌──────────────────────────────┐   UDP 127.0.0.1:15700   ┌─────────────────────────────────────┐
 │ 關節 PD 控制、重力、接觸、夾取    │ ─────────────────────▶ │ AArmRenderBridge（每幀）               │
 │ 每幀算出每個 link 的世界座標     │   JSON link-pose-v1    │  1. 把 socket 讀乾淨，只留最新一包        │
 │ （右手系、Z 朝上、公尺、[w,x,y,z]）│   一包 = 一個完整狀態     │  2. SimArm::ToUnreal() 換座標系         │
 └──────────────────────────────┘                        │  3. 每個 link 一個 SceneComponent       │
                                                         │     底下掛 URDF <visual> 的 StaticMesh  │
                                                         │  4. objects 只畫「場景裡有同名 actor」的  │
                                                         └─────────────────────────────────────┘
```

## 哪一部分是物理、哪一部分是渲染

| | 誰負責 | 在哪裡 |
|---|---|---|
| 關節怎麼動、方塊會不會被夾起來、會不會掉 | 物理端（Gazebo，見 `../`；開發時用 MuJoCo 錄好的封包代替） | 不在這個資料夾 |
| 手臂長什麼樣子（mesh、顏色）、光影、相機、畫面上的字 | Unreal | `SimArm/` |
| 兩邊的接點 | `link-pose-v1`（`common/SPEC.md`）+ 同一份 URDF | `Source/SimArm/LinkPose.{h,cpp}` |

渲染端只需要 **URDF + mesh**，完全不需要物理模型：URDF 告訴它每個 link 要掛哪些 mesh、
mesh 相對 link 的 visual origin、顏色；封包告訴它每個 link 現在在哪。

## 座標轉換（簡報用）

物理端是右手系、Z 朝上、公尺、四元數 `[w, x, y, z]`；Unreal 是左手系、Z 朝上、公分。
兩者差一個 **Y 軸鏡射** `M = diag(1, -1, 1)` 加單位換算。整個專案只有一個函式做這件事：
`Source/SimArm/LinkPose.h` 的 `SimArm::ToUnreal()`。

```
位置      p_ue = 100 · M · p              = (100x, −100y, 100z)
旋轉      R_ue = M · R · M
四元數    q_ue = (w, −x, y, −z)           // FQuat(−x, y, −z, w)
```

為什麼四元數長這樣：繞軸 a 轉 θ，鏡射後變成繞 `M·a = (ax, −ay, az)` 轉 **−θ**（鏡射會翻轉旋轉方向），
所以 `(cos θ/2, sin θ/2 · a)` → `(w, −x, y, −z)`。
因為 `R ↦ M R M` 保持乘法，「先轉換再組合」和「先組合再轉換」結果一樣，
所以 URDF visual origin、mesh 頂點都走同一個函式，元件階層自然正確。
`just probe` 會用 1000 組隨機姿態數值驗證這件事（誤差 ~1e-13 cm）。

## 三種場景模式（`-SceneMode=`）

物理和渲染各自擁有一個場景；方塊在哪一邊存在，決定你看到什麼：

| 模式 | 物理端 | Unreal 端 | 看到的現象 |
|---|---|---|---|
| `matched` | 有方塊 | 有方塊，位置由封包驅動 | 正常夾取 |
| `render-only` | 沒方塊 | 自己放一顆靜止方塊在 `scene.yaml` 起點，忽略封包裡的方塊 | 夾爪穿過方塊合起來，什麼都沒夾起來：「看得到但摸不到」 |
| `physics-only` | 有方塊 | 場景裡沒有方塊（啟動時刪掉），封包裡的 `cube` 找不到 actor → 不畫 | 夾爪被看不見的東西擋住／抬起隱形物體：「摸得到但看不到」 |

物件比對規則：封包 `objects` 裡的名字 `cube` 只會套用到 tag 為 `linkpose:cube` 的 actor。
這是刻意的：渲染端只畫它自己場景裡有的東西。

## 怎麼跑

```bash
cd 04-gazebo-unreal/unreal
just setup            # = just build + just assets + just probe（全部只用 CPU，不開視窗）
just run              # 視窗模式（現場 demo），預設 matched、聽 udp:15700
just run render-only  # 或 physics-only；第二個參數 closeup 換近拍相機
just replay           # 另一個終端機：沒有 Gazebo 時，用 MuJoCo 錄好的封包當物理端
just shots matched    # 無視窗：-RenderOffscreen + 依 sim_time 截圖到 out/04-gazebo-unreal/unreal_matched/
```

| 步驟 | 指令 | 做什麼 |
|---|---|---|
| 編譯 | `just build` | `Build.sh SimArmEditor Linux Development`，log 在 `out/04-gazebo-unreal/build_editor.log` |
| Mesh 管線 | `just assets` | (1) `tools/stl_to_gltf.py`：STL → glTF（含 URDF 複本、scene.json、預期邊界）(2) `tools/ue_import_assets.py`：在 `-nullrhi` 的編輯器裡匯入成 StaticMesh、逐一比對邊界、建 `ArmStage` 關卡 |
| 邏輯檢查 | `just probe` / `just probe-live` | `-run=LinkPoseProbe` commandlet：座標轉換、URDF、17 個 mesh 載入、錄檔 901 包、即時 UDP「最新一包勝出」 |
| 渲染 | `just run` / `just shots` | `UnrealEditor -game`，視窗或 `-RenderOffscreen` |

`just assets` 產生的東西（`SimArm/Content/`、`SimArm/Robot/`）和 Binaries/Intermediate 都不進 git，
重跑一次就回來。

### Mesh 管線的軸向

STL（Z 朝上、公尺）寫成 glTF 時存成 `(x, z, −y)`（glTF 規定 Y 朝上），Unreal 的 glTF 匯入器
（Interchange `ConvertVec3`）再轉成 `100·(x, z, y)_gltf = 100·(x, −y, z)`，剛好等於 `ToUnreal` 對頂點的作用。
匯入腳本會拿每個 mesh 的實際 bounding box 和預期值比對，13 個 mesh 誤差都是 0.0000 cm。

## 啟動參數（`scripts/run_renderer.sh` 會幫你帶）

`-SceneMode=matched|render-only|physics-only`、`-PosePort=15700`、`-Camera=overview|closeup`、
`-ShotDir=DIR -ShotSimTimes=0.5,3,…`（sim_time 經過該值時截圖）、`-ShotAfter=秒`、`-QuitAfter=秒`、
`-QuitAfterShots`、`-StatusFile=PATH`（預設 `ShotDir/unreal_status.json`：收到幾包、哪些 link、哪些物件有畫/沒畫）。

畫面左上角的 overlay 顯示 `source / seq / sim_time`、封包速率、上一包多久以前、場景模式。

## 檔案

- `SimArm/SimArm.uproject`（EngineAssociation 5.8）
- `SimArm/Source/SimArm/LinkPose.{h,cpp}`：`ToUnreal()`、URDF 解析、封包解析、UDP 接收
- `SimArm/Source/SimArm/ArmRenderBridge.{h,cpp}`：每幀套用封包、場景模式、截圖、狀態檔
- `SimArm/Source/SimArm/SimArmGameMode.{h,cpp}`：沒有 pawn、overlay HUD
- `SimArm/Source/SimArm/LinkPoseProbeCommandlet.{h,cpp}`：CPU-only 檢查
- `tools/stl_to_gltf.py`、`tools/ue_import_assets.py`：mesh 管線
- `scripts/*.sh`：引擎路徑（`UE_ROOT`，預設 `~/Downloads/UnrealEngine`）、編譯、匯入、啟動

參考設計：`~/projects/uav-world` 的 `GazeboRenderBridge`（無人機版，協定帶不了手臂的 link，所以這裡另做最小的 link-pose-v1 版本）。

## 實機驗證後的修正（2026-11-29）

第一次真的開 GPU 跑時發現兩個 bug，已修：
- `-ShotSimTimes=2.6,5.7,...` 只吃到第一個值：`FParse::Value` 預設遇到逗號就停，改成 `bShouldStopOnSeparator=false`。
- `-QuitAfter` 提早觸發：原本用 `DeltaSeconds` 累加，第一幀的 delta 包含整個載入/shader 暖機的停頓；改用第一次 Tick 起算的牆鐘。

渲染、Lumen、截圖（`-RenderOffscreen` 下 `FScreenshotRequest` 正常寫 PNG）、視窗模式都已實測，結果見 `../README.md`。
