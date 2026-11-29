# Demo 04：Gazebo 算物理，Unreal 5.8 畫畫面

同一個 SO-101 夾方塊任務。**物理**交給 Gazebo Harmonic（DART，2 ms 一步，沿用 `03-gazebo`，
不開視窗），**渲染**交給 Unreal Engine 5.8（Lumen）。兩邊不共用任何程式或場景檔，中間只有一條
UDP 線：`link-pose-v1`（見 `common/SPEC.md`）。

```
 ┌──────────── 物理：Gazebo (gz sim -s --headless-rendering) ────────────┐
 │ 03-gazebo/scripts/controller.py                                       │
 │   trajectory.yaml → 每 2 ms 送關節目標 → DART 算重力、接觸、夾取           │
 │   run.csv（100 Hz，量測值）                                             │
 │ 03-gazebo/scripts/pose_publisher.py（controller --publish 內建）         │
 │   /world/so101_pick/pose/info → 每個 URDF link 的世界座標 + cube          │
 └───────────────────────────────┬───────────────────────────────────────┘
                                 │ UDP 127.0.0.1:15700, JSON, ~55 Hz
                                 │ {"schema":"link-pose-v1","source":"gazebo-dart",
                                 │  "links":{...8 個 URDF link...},"objects":{"cube":...}}
 ┌───────────────────────────────▼───────────────────────────────────────┐
 │ 渲染：Unreal 5.8 (unreal/SimArm, -game)                                │
 │   AArmRenderBridge：讀乾淨 socket，只用最新一包 → SimArm::ToUnreal()     │
 │   （右手系公尺 → 左手系公分）→ 擺 link 的 StaticMesh → Lumen 出圖          │
 │   不跑物理、沒有 collision；cube 只在「自己場景裡有 linkpose:cube」時才畫   │
 └───────────────────────────────────────────────────────────────────────┘
```

| | 誰負責 | 檔案 |
|---|---|---|
| 關節怎麼動、方塊會不會被夾住、會不會掉 | Gazebo / DART | `../03-gazebo/`（這個 demo 沒改它） |
| 手臂長相、光影、相機、畫面上的字 | Unreal | `unreal/SimArm/` |
| 接點 | `link-pose-v1` + 同一份 URDF/STL | `03-gazebo/scripts/pose_publisher.py` → `unreal/SimArm/Source/SimArm/LinkPose.{h,cpp}` |
| 把三個程序串起來 | 這個資料夾 | `scripts/run_demo.sh`、`Justfile` |

渲染端只需要 URDF + mesh（知道每個 link 掛哪些 mesh），完全不需要物理模型；
物理端也不知道有沒有人在看。所以換掉任何一邊都不用動另一邊（見最後的 MuJoCo 加分題）。

## 怎麼跑

```bash
cd 04-gazebo-unreal
just setup                       # 第一次：檢查 Gazebo、編 Unreal 專案、匯入 mesh（約 6 分鐘，CPU）
just run                         # 現場 demo：matched，Unreal 開視窗，Gazebo 無視窗循環播放
just run render-only             # 或 just run scene=render-only；第二個參數 closeup 換近拍相機
just run physics-only closeup
just verify matched              # 無視窗驗證：Unreal -RenderOffscreen + 跑一次 Gazebo，截圖 + run.csv
just verify-all                  # 三個模式 × (overview 5 張 + closeup 2 張) + summary.json，約 5 分鐘
just summary                     # 讀三份 run.csv 寫 out/04-gazebo-unreal/summary.json
just mujoco                      # 加分：同一個 Unreal 改吃 MuJoCo 的封包（視窗）
just mujoco-shots                # 加分：無視窗版
just stop                        # 清掉殘留的 Unreal / gz（只動 GZ_PARTITION=so101_04）
```

`just run` 的順序：先開 Unreal（冷啟動約 25 秒，log 出現 `ArmRenderBridge: mode=` 才算好），
再起 `gz sim` headless + controller（迴圈播放軌跡，`--publish` 內建 pose publisher）。關掉 Unreal 視窗就全部收掉。
Gazebo 用自己的 `GZ_PARTITION=so101_04`，不會跟 03 的 demo 打架。

`just verify` 一樣先開 Unreal（offscreen），等它好了再跑 **一次** Gazebo（15 s 模擬時間，RTF ≈ 0.98）。
Unreal 在封包 `sim_time` 經過 2.6 / 5.7 / 8.2 / 11.8 / 14.9 s 時截圖（5.7 s 剛夾住，8.2 s 夾著搬運中），
截完自己退出。

## 三種場景模式：資產對應（asset correspondence）問題

物理和渲染**各自擁有一個場景**。手臂兩邊都有（因為兩邊都從同一份 URDF 生出來），
但方塊、桌子這種「環境物件」要靠兩邊各自放。只要兩邊沒對齊，就會出現下面的現象：

| 模式 | Gazebo 場景 | Unreal 場景 | 畫面（Unreal） | `run.csv`（Gazebo 量到的） |
|---|---|---|---|---|
| `matched` | 有方塊 | 有方塊，位置跟封包走 | 正常夾起、搬過去、放下 | 夾爪停在 0.19–0.20 rad（被方塊撐住），方塊 z 升到 0.070 m，放置誤差 0.35 mm |
| `render-only` | **沒有**方塊 | 有方塊，靜止在起點（封包裡也沒有 cube） | 夾爪直接**穿過**方塊合起來，方塊留在原地：看得到摸不到 | 夾爪合到指令值 −0.150 rad（沒東西擋）；cube 欄位全是 `nan`（物理世界根本沒有方塊） |
| `physics-only` | 有方塊 | **沒有**方塊（啟動時刪掉，封包的 cube 找不到 actor 就不畫） | 夾爪停在半開、像捏著空氣被抬起來、放下：摸得到看不到 | 和 `matched` **一模一樣**（夾爪 0.19–0.20 rad、方塊 z 0.070 m、誤差 0.35 mm） |

從 CSV 看最有意思的一點：**`physics-only` 的 run.csv 和 `matched` 完全相同**。物理不知道、也不在乎
渲染端畫了什麼；「看不見」只發生在渲染端，任何物理 log 都抓不到。反過來 `render-only` 裡 Unreal 那顆方塊
**沒有出現在任何 log 裡**：它只存在於渲染端的場景，物理端的 CSV 只看得到「夾爪合到底」。
所以這類 bug 只能靠「看畫面 + 對 log」才抓得到，這正是為什麼要讓兩邊各自擁有場景的問題現形。

（`render-only` 的 CSV 是 Gazebo 的世界，裡面沒有方塊，所以 cube 欄位是 `nan`，不是「靜止在 0.015 m」。
靜止的方塊只在 Unreal 的畫面裡。）

### 解法有哪幾種（簡報素材）

1. **把碰撞複製進物理（duplicate collision into physics）**：渲染端場景裡每個要「摸得到」的東西，都在物理端
   放一個對應的 collision（通常是簡化幾何：box / convex hull）。本 demo 的 `matched` 就是這樣：
   `common/scene.yaml` 是唯一來源，03 的 `build_world.py` 生出 SDF、Unreal 的 `ue_import_assets.py` 生出關卡。
   好處是物理完全確定、可重播；代價是兩份場景要一起維護（同名、同位置、同尺寸），漏了就變成 render-only / physics-only。
   Isaac Sim / USD 的做法是同一個 prim 同時帶 visual 和 collision，把「兩份」收斂成一份檔案。
2. **渲染端擁有碰撞（renderer-owned collision）**：環境本來就在渲染引擎裡（例如 Unreal 的大地圖、地形），
   物理端需要時去問渲染端。`~/projects/uav-world` 的無人機專案就是這樣：Unreal 回傳 render-event /
   `ground_query`（往下打 ray 拿地面高度）給物理端，物理端不必有整張地圖的 mesh。適合大場景、只需要少量查詢
   （地面高度、ray cast）的情況；代價是物理依賴渲染端在線、延遲、不再可單獨重播。
3. **忽略（ignore）**：接受只有一邊有。純裝飾（樹、天空、遠景建築）只放在渲染端完全合理（就是 render-only，
   但沒人會去夾它）；debug 用的隱形 trigger / 安全區只放在物理端也合理（physics-only）。
   重點是要**刻意**決定，而不是不小心漏掉。

本 demo 的設計讓第 3 種「刻意」變得看得見：封包的 `objects` 是物理端知道的東西，渲染端只畫自己場景裡有同名
actor（tag `linkpose:<name>`）的東西，沒對到就寫進 `unreal_status.json` 的 `objects_not_drawn`。

## 驗證結果（2026-11-29，RTX 3080 Ti）

全部由 `just verify-all` 與 `just mujoco-shots` 產生，在 `out/04-gazebo-unreal/`：

- `matched_t08.20.png`、`render-only_t08.20.png`、`physics-only_t08.20.png`：夾著搬運中（overview 相機）；
  `*_closeup_t05.70.png`：剛合上夾爪的近拍（render-only 那張可以看到夾爪插進方塊裡）。每個模式另有 2.6 / 5.7 / 11.8 / 14.9 s。
- `modes_grid.png`：三個模式 × (近拍 5.7 s、遠景 8.2 s) 拼圖。
- `<mode>/run.csv`（SPEC 格式，1501 列）、`<mode>/summary.json`、`summary.json`：上表的數字。
- `<mode>/unreal_<camera>/unreal_status.json`：Unreal 收到幾包、看到哪些 link、cube 有沒有畫。
  render-only 的 `objects_drawn` 是空的（封包裡沒有 cube）、physics-only 的 `objects_not_drawn` 是 `["cube"]`。
- 視窗模式在 DISPLAY :0 跑過（`render-only/live/unreal_render-only_after35s.png`，第二圈 sim_time 20.7 s），
  結束時沒有殘留程序。

## 加分題：同一個 Unreal，換 MuJoCo 當物理

`just mujoco-shots`：Unreal 一行沒改，物理端換成 `01-mujoco/run.py --publish`。
`out/04-gazebo-unreal/mujoco_matched_t08.20.png`（封包 `source: mujoco`）和 `matched_t08.20.png`
（`source: gazebo-dart`）幾乎一樣；`same_renderer_two_physics.png` 左右並排。協定把物理和渲染解耦了。

## 已知限制

- Gazebo 的 pose 是 SceneBroadcaster 的 `pose/info`，約 55 Hz（不是剛好 60）。
- Unreal 截圖以「封包 sim_time 跨過指定值」觸發，畫面裡的 sim_time 會比指定值晚 ≤ 1 包（例如 8.210 s）。
- Unreal 只有 overview / closeup 兩支相機，視角和 Gazebo 的 Ogre2 相機不同（Unreal 從 +y 側看、Gazebo 從 −y 側看），
  所以和 `out/03-gazebo/*.png` 看起來左右相反；這是相機位置，不是鏡射（座標轉換由 `just -f unreal/Justfile probe` 驗證）。
- controller 會把 `gz sim` 的 log 寫在 `out/03-gazebo/gz_headless.log`（03 的程式決定的）。
- Unreal 端細節（mesh 管線、座標轉換、參數）見 `unreal/README.md`。
