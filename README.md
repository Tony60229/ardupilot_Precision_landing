# ArduPilot 視覺導引 Precision Landing（AprilTag + Gazebo Classic）

companion 程式辨識平台上的 AprilTag，以 MAVLink `LANDING_TARGET` 送給 ArduCopter，
由 AC_PrecLand（`PLND_TYPE=1`）在 LAND / RTL 時精準降落。架構參考 PX4 VTE 專案
（`~/work_space/vte_land`），並以 Gazebo 真值做多回合驗證。

```
ardupilot_Precision_landing/
├── ap_precland.py                 # companion 主程式（sim / real）
├── cam_test.py                    # USB 相機實測：延遲 / 漂移 / 內參 / 偵測 / 各階段耗時 / 完整流程
├── camera_profiles/               # USB 相機校正檔（解析度、內參、畸變）
├── plnd_batch.py                  # Gazebo + SITL 自動批次測試（真值比對）
├── plnd_analyze.py                # 離線分析：影像延遲 / PLND_LAG、PL 估測誤差、觸地穩定性
├── params/precland_mavlink.parm   # 飛控參數（已調校）
├── run_sim.sh                     # 啟動 Gazebo（WORLD= 可指定世界檔）
├── worlds/apriltag_landing.world  # 草地 + 降落平台 + iris_downcam
├── models/apriltag_landing_pad/   # 1.5x1.5x0.4 m 平台，頂面 tagCustom48h12 nested（ID 0/1/2）
├── models/iris_downcam/           # ArduPilot iris + 固定下視相機（H.264 → udp 5600）
└── logs/                          # 每幀 CSV / xlsx / raw npz、批次結果
```

## 1. 快速開始（模擬）

```bash
# 終端機 1：Gazebo
./run_sim.sh

# 終端機 2：SITL + MAVProxy（參數由 ap_precland 連上後自動檢查；PLND_TYPE 不對時會寫入並重開飛控一次）
cd ~/ardupilot/ArduCopter
../Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --console --map

# 終端機 3：companion（預設直連 SITL SERIAL1 = tcp:127.0.0.1:5762，與實機 companion 接飛控 TELEM 口相同）
cd ~/work_space/ardupilot_Precision_landing
python3 ap_precland.py --mode sim               # 只送目標：在 MAVProxy 起飛到平台上方後 `mode LAND`
python3 ap_precland.py --mode sim --sim-auto    # 全自動：起飛 → 飛到平台附近 → LAND → 量測誤差
```

**不要**讓 companion 經 MAVProxy 轉送（`--conn udpin:0.0.0.0:14550`）：MAVProxy 是 Python 轉送，
在 2 核 VM 上會增加 LANDING_TARGET 延遲 / 抖動（實測降落誤差 mean 20.5 → 52 mm，6 次中 1 次發散擺盪），
而且 MAVProxy 會把串流頻率重設為 4 Hz。直連 5762 不受影響，MAVProxy / QGC 照常用 14550。

**LAND 變成原地降落：** 代表飛控 `PLND_TYPE` 不是 1，LANDING_TARGET 會被忽略。`--add-param-file` 不會存進 EEPROM，
所以 `ap_precland.py --mode sim` 連上時會檢查：未解鎖就寫入參數檔並重開飛控一次（log 出現「飛控已重開」後再解鎖），已解鎖則只報錯。
請先開 companion 再解鎖。real 模式只報錯，不改飛控參數。

**SITL 開機後約 35~45 秒才能解鎖**：要等 `EKF3 IMU0 is using GPS`（ap_precland 會印出「飛控已可解鎖」提示）；
在此之前 arm 會被拒絕（`AHRS: waiting for home` / `Need Position Estimate`）。`takeoff` 只能在 GUIDED 模式使用，
STABILIZE 下解鎖後不推油門會自動上鎖。

手動流程（MAVProxy）：`mode guided` → `arm throttle` → `takeoff 6` → 飛到平台上方附近（平台在起飛點北方 5 m）
→ 出現 `PrecLand: Init Complete` 後 `mode LAND`。

批次測試（不需要先開模擬器；會自行啟動 / 關閉 gzserver 與 SITL）：
```bash
python3 plnd_batch.py --runs 20                                   # 使用 params/ 的參數
python3 plnd_batch.py --runs 5 --param PSC_NE_POS_P=1.0 --tag cmp # 臨時覆寫參數比較
```
每回合隨機：平台位置（±2 m）與方向、航點相對平台的誤差（≤1.5 m，模擬 GPS 導航誤差）、降落機頭方向。

## 2. 運作方式

1. **偵測**：`pupil-apriltags`（tagCustom48h12）。三個同中心 tag，取影像中最大的那個解 PnP，
   平移量 × 該 ID 的 tag_size（0.75 / 0.15 / 0.03 m）→ 相機到平台中心的 3D 向量。
   高空用 ID 0，接近時換 ID 1，最後換 ID 2（切換高度依解析度而定），觸地時仍可偵測。
   pupil-apriltags 對 48h12 固定用 2-bit 錯誤更正會吃 ~4.5 GB 記憶體，程式改成 1-bit（~150 MB，48h12 最小漢明距離 12，誤判風險極低）。
2. **送出**：`LANDING_TARGET`，`frame = MAV_FRAME_BODY_FRD`，`position_valid = 1`，x/y/z + distance。
   飛控直接用視覺距離，不需要測距儀，平台高度（0.4 m）不影響；`PLND_ALT_MIN/MAX = 0` 關閉高度範圍檢查。
   相機 → 機體：下視、影像上方 = 機頭，`body = (-y_cam, x_cam, z_cam)`（`AppConfig.cam_to_body` 可改）。
3. **舊影像保護**：由每個 RTP 封包的時間戳量測影像積壓（到達時間 − 拍攝時間，相對本次連線最小值），
   超過 `max_video_backlog_s`（0.15 s）就停止送 `LANDING_TARGET` 並警告。曾發生 x264 軟體編碼跟不上
   （720p30 + Gazebo 畫面 + 地圖，2 核 VM），影像積壓到 10 s，無人機依舊影像飛離 44 m；
   現改為 960x540 @20 Hz 並加上此保護。積壓值記錄在 CSV 的 `影像積壓_s`。
4. **飛控**：AC_PrecLand Kalman filter 估測目標相對位置，LAND 模式下水平追蹤目標、距目標 2 m 內減速。

## 3. 調校結果與原因（Gazebo 真值）

| 參數 | 預設 | 本專案 | 原因 |
|---|---|---|---|
| `PLND_TYPE` | 3（gazebo-iris.parm） | 1 | MAVLink companion |
| `PLND_LAG` | 0.02 | 0.05 | 真值估測：一般負載 ~35 ms、高負載 ~90 ms（影像 + 處理），取偏一般負載的值 |
| `PLND_OPTIONS` | 0 | 1 | Moving target：目標速度 = EKF 速度 + 視覺相對速度，抵銷 EKF 速度誤差 |
| `PSC_NE_POS_P` | 1.0 | 2.0 | 讓視覺位置誤差更快修正；3.0 開始出現擺盪 |
| `LAND_SPD_MS` | 0.5 | 0.3 | 最後下降更慢，有時間收斂；觸地 ~0.3 m/s |
| `PLND_XY_DIST_MAX` | 2.5 | 1.0 | 水平誤差 > 1 m 先不下降 |

**主要誤差來源不是視覺**：低空時視覺量測與飛控 PL 估測都在 1~2 cm 內；殘餘誤差來自 EKF 水平速度誤差
（姿態估測約 0.5~0.9° 誤差 → 0.1~0.16 m/s 速度偏差），預設位置增益下會造成約 10 cm 穩態偏移。
`PLND_OPTIONS=1` + `PSC_NE_POS_P=2` 後顯著改善。

各設定降落誤差（下方 5 回合者使用相同隨機種子 33）：

| 設定 | 回合 | mean | max |
|---|---|---|---|
| 只調 LAG 0.08（無 moving target、預設增益、LAND 0.5） | 3（種子 21） | 71 mm | 113 mm |
| Moving target + LAG 0.08 | 3（種子 21） | 22 mm | 35 mm |
| Moving target + LAG 0.08 | 5 | 53 mm | 76 mm |
| + LAND 0.3 m/s | 5 | 33 mm | 65 mm |
| + LAG 0.05 + `PSC_NE_POS_P=2.0`（採用） | 5 | **20.5 mm** | **33 mm** |
| 同上但關閉 moving target | 5 | 28 mm | 84 mm |
| `PSC_NE_POS_P=3.0` | 5 | 22.7 mm | 31 mm（傾角 3~4°、低空擺盪變大） |
| 採用設定，MAVProxy 執行中、companion 經 MAVProxy 轉送（udp 14550） | 5 | 52 mm | 78 mm（另一次手動測試發散擺盪） |
| 採用設定，MAVProxy 執行中、companion 直連 SERIAL1（tcp 5762，預設） | 5 | **24.0 mm** | **34.7 mm** |

以上比較都是舊相機（1280x720 @30 Hz）。目前相機設定的驗證結果在下方第一個表。

**目前設定驗證（960x540 @20 Hz，MAVProxy 執行中，companion 直連 5762）**

| 項目 | 一般：20 回合，6 m，偏移 ≤ 1.5 m | 高負載：8 回合，18 m，偏移 ≤ 5 m，+2 個 CPU 滿載行程 |
|---|---|---|
| 落在平台上 | **20 / 20** | **8 / 8** |
| 降落水平誤差 | median **23 mm**、mean 25.7 mm、p95 51 mm、max 58 mm | median 60 mm、mean 57 mm、p95 98 mm、max 104 mm |
| 分布 | < 2 cm：7；< 3 cm：14；< 5 cm：18 | < 2 cm：1；< 5 cm：3；< 10 cm：7 |
| 觸地速度（垂直 / 水平） | 0.29 / 0.02 m/s | 0.30 / 0.03 m/s |
| 最後 2 m 最大傾角 | 平均 1.1°，max 1.5° | 平均 5.7°，max 13° |
| 影像積壓 max | 0.05 s（未擋任何幀） | 0.48 s（平均每回合擋 27 幀） |
| 目標遺失 / 重試 | 0 / 0 | 0 / 0 |
| 視覺量測誤差（1 m 以下） | mean 9.7 mm | mean 10.8 mm |
| 建議 PLND_LAG | 0.035 s | 0.091 s |

資料：`logs/batch_20261104_163842_cam540_final20/`、`logs/batch_20261104_171120_cam540_stress8/`

**舊相機（1280x720 @30 Hz）驗證：20 回合（種子 2026，`logs/batch_20261104_131835_final20/`，無 MAVProxy）**

| 項目 | 結果 |
|---|---|
| 落在平台上 | **20 / 20** |
| 降落水平誤差 | median **27 mm**、mean 35.5 mm、p95 73 mm、max 127 mm |
| 分布 | < 20 mm：8；< 30 mm：11；< 50 mm：14；< 100 mm：19 |
| 觸地垂直速度 | 0.29 m/s（0.27~0.32） |
| 觸地水平速度 | 0.02 m/s（max 0.06） |
| 最後 2 m 最大傾角 | 1.4°（max 2.3°） |
| 觸地後滑移 | ~1 mm |
| 目標遺失 / 重試 | 1 次（觸地後）/ 0 |
| 視覺量測誤差（1 m 以下） | mean 11 mm |
| 飛控 PL 估測誤差 | 0~0.5 m：9 mm；0.5~1 m：8 mm；1~2 m：14 mm |
| 影像延遲（估測） | 34 ms → `PLND_LAG` 0.05 s |

**限制**：視覺量測與飛控估測都達公分級，但 ArduPilot LAND 的水平控制在最後 0.5 m 仍受 EKF 速度誤差影響，
目前設定一般條件 20 回合有 2 回合 > 5 cm（最大 58 mm），高負載 8 回合有 5 回合 > 5 cm（最大 104 mm）。
若要穩定 < 3 cm，下一步可考慮：
1. companion 接管最後 1 m（GUIDED + 視覺速度指令，對準後才下降，類似 PX4 offboard 做法）
2. 調 EKF（`EK3_VELNE_M_NSE` 等）降低速度偏差（需實機 GPS 條件驗證）
3. 加裝測距儀，讓 LAND 的高度判斷不依賴氣壓

## 4. 紀錄

`logs/plnd_YYYYmmdd_HHMMSS.csv`（每幀一列，時間同步於該影像的拍攝時間）：
影像 ID、偵測（使用 ID、像素、tag 邊長、相機座標）、送出的 LANDING_TARGET、量測目標相對 NED、
位置 / 目標位置、速度 / 目標速度、姿態 / 目標姿態 / 角速度、RC 通道、
（sim）真值位置 / 姿態 / 目標相對位置、量測水平 / 垂直誤差、EKF 位置誤差。
結束另存 `.xlsx` 與 `_raw.npz`（離線算延遲）。

批次每回合：`world.world gz.log sitl.log plnd.log result.json analysis.json logs/*.BIN`。
`analysis.json`：PL 估測誤差（依高度）、觸地垂直 / 水平速度、觸地後滑移、最後 2 m 最大傾角、1 m / 0.5 m 時的水平誤差。

## 5. 實機（USB 相機 UHD4K，Orin）

```bash
# 環境：Workspaces/.venv_auto_land（pupil-apriltags 在 aarch64 由原始碼編譯，需 cmake）
python3 ap_precland.py --mode real --tag-sizes 0:0.75,1:0.15,2:0.03 --cam-yaw 0
```

real 模式預設 USB 相機（`camera_profiles/uhd4k_1280x720.json`）與 `/dev/ttyACM0` 921600，只送 `LANDING_TARGET`，不解鎖、不切模式、不改飛控參數；由飛手切 LAND / RTL。
其他選項：`--cam-profile`、`--rtsp`（改用 RTSP）、`--conn`、`--sysid`（飛機 `SYSID_THISMAV` 不是 1 時）、`--nthreads`。

啟動時會檢查並在 log 警告：`PLND_TYPE`、`PLND_LAG` 與校正檔差超過 0.02 s、`PLND_CAM_POS` 全為 0、未指定 `--tag-sizes`。

**辨識畫面：** 加 `--preview` 開啟。十字線在主點（tag 中心壓在十字上 = x、y 為 0），並顯示 tag 框、偏移線、機頭方向、FWD / RIGHT / DOWN（m）、模式與送出狀態。
綠色 = 送出中，黃色 = 看到 tag 但沒送（影像太舊等），紅色 = 沒有 tag，`NO VIDEO` = 超過 1 s 沒有新影像。

- 關閉：按 `q`（只關視窗，導引繼續）；`kill -USR1 <pid>` 開 / 關（pid 印在 log）。結束程式用 Ctrl-C。穩定後不加 `--preview` 就不耗算力
- SSH 登入要看 Orin 的螢幕：先設 `DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority`。沒有 display 時只警告，不開視窗
- 視窗在獨立行程：OpenCV 的 Qt 後端連不上 display 會直接 abort 行程。實測視窗卡死、`kill -9`、壞 DISPLAY 時都維持 30 Hz 送出
- 成本（Orin 15W，3 輪 × 60 次交錯比較，視窗不入鏡）：e2e 中位 111.8–117.8 → 114.2–116.1 ms（無可量到差異），取得 → 送出中位 +2–3 ms、p95 +13 ms，預覽行程約 22% 單核。`PLND_LAG` 不用改
- 桌上測試時視窗不可蓋住螢幕上的 tag；視窗入鏡時畫面變複雜，e2e 中位會變 128–133 ms，這不代表實飛數值

companion 用飛機的 sysid（comp 191）。不可用 255：GCS 預設 sysid 是 255，飛控收到此 sysid 的 heartbeat 就當 GCS 還在線，GCS failsafe 不會觸發。

**首飛前一定要做：**

1. 在 GCS 載入 [params/precland_real_uhd4k.parm](params/precland_real_uhd4k.parm)，量好 `PLND_CAM_POS_X/Y/Z`，重開機
2. `--tag-sizes` 填**用尺量印出來的** tag 邊長（距離與水平位置都與它成正比）；ID 0/1/2 邊長比例為全圖寬的 0.5 / 0.1 / 0.02
3. 相機要鎖死（見下方漂移）；影像上方朝機頭，否則用 `--cam-yaw`（順時針 deg）
4. 不解鎖檢查方向：tag 放機頭前方 → log 的 x 為正；放右方 → y 為正。方向錯誤會讓飛機往反方向追
5. 換電腦或電源模式後重跑 `cam_test.py e2e`，依結果重設 `PLND_LAG`（本表數據為 Orin 15W、4 核）
6. 換解析度要重新校正：內參只對校正的解析度有效，`UsbCamera` 拿到不同解析度會拒絕使用

`PSC_NE_POS_P=2`、`PLND_OPTIONS=1` 是 SITL 調出來的，刻意沒放進實機參數檔，要在實機上逐步驗證。

### 相機實測（cam_test.py，相機固定對著螢幕）

相機：SunplusIT UHD4K，USB 2.0（480 Mbps）。電腦：Orin，nvpmodel 15W、4 核 1.42 GHz。螢幕 1920x1080 @59.93 Hz。結果在 `logs/camtest/`。
飛控是 `cam_test.py e2e` 內的假飛控（TCP），沒有接實體飛控。

| 項目 | 結果 |
|---|---|
| 幀率 | 640x480~1920x1080 MJPEG 全部 30.1 fps，掉幀 0 |
| 相機穩定度 | 112 s 內平移 0.2 px、旋轉 0.003°、縮放 0.03%（舊支架鬆動問題此機架未出現） |
| 螢幕 → 解出 ArUco（1280x720，3 輪 x 60 次） | 自動曝光中位 79~101 ms；曝光 10 ms 64~70 ms；5 ms 61~62 ms；2 ms 螢幕太暗解不出。解析度無一致差異 |
| 螢幕 → 飛控收到（自動曝光，3 輪 x 100 次） | 中位 112 ms（111~113），p95 132，max 142，29.5 Hz，100/100 |
| 同上，曝光 10 ms（3 輪） | 中位 110 ms（108~110）；影像較暗，AprilTag 12.8 → 19.5 ms，抵銷大部分曝光縮短的好處 |
| 同上，2 個 CPU 滿載 | 中位 126 ms，29.5 Hz，沒有丟幀（放寬送出限速前 2 輪為 132~137 ms、25 Hz，丟 14%） |
| 同上，4 個 CPU 滿載（放寬限速前，1 輪） | 中位 123 ms，28.7 Hz，處理 p95 44.5 ms（未超過影像年齡上限） |
| 各階段 | 驅動時間戳 → 取得 32 ms、MJPEG 解碼 6.4 ms、去畸變 3.1 ms、AprilTag 12~16 ms、取得 → 送出 23 ms |
| AprilTag 執行緒（decimate 2） | 1：22.7 ms；2：15.8；3：14.2；4：14.1。預設維持 2，多的核心留給其他程式 |
| 偵測（decimate 2） | ID0 邊長 18.6 px 以上 100%，12.4 px 仍可解；低於 `tag_min_px` 12 就不用。靜止抖動 0.02~0.05 px |
| 水平定位（已知位移，29 點） | 校正後 2.2 mm / 每 m 高，最大 3.7 mm；未校正 2.6 mm，最大 5.5 mm。此測試驗不到固定偏移（含主點） |
| 距離（螢幕上已知大小的 tag，尺量 355 mm） | 中央 ID0 354.6 mm、ID1 352.7 mm；畫面兩側 349~359 mm，與 1.65° 傾斜的幾何差一致 |
| 內參 | f 746（尺量定案），主點 (653.1, 370.2)，k1 0.075，RMS 0.164 px |

**`PLND_LAG` = 0.05 的由來：** 螢幕延遲無法單獨量（沒有光感測器），所以由下往上推算，再用 e2e 交叉檢查。

| 拍攝 → 飛控收到 | 戶外短曝光（約 1 ms，推估） | 室內自動曝光（約 33 ms） |
|---|---|---|
| 半個曝光時間 | 0.5 ms | 16.5 ms |
| 滾動快門：畫面中央讀出到幀結束（幀傳輸佔滿約 32 ms，取一半） | 16 ms | 16 ms |
| 取得 → 送出（解碼 + 去畸變 + AprilTag + MAVLink） | 23 ms | 23 ms |
| 合計 | **約 40 ms** | **約 56 ms** |

交叉檢查（曝光 10 ms）：拍攝 → 飛控收到 = e2e 109 ms − 螢幕延遲 − 幀相位 16.6 ms − 半個曝光 5 ms = 87 ms − 螢幕延遲。螢幕延遲用 27~42 ms（27 ms 由下方刷新率比較得到，面板處理 0~15 ms 是假設值），得 45~60 ms，與同條件由下往上推算的 51 ms 一致。
tag 不在畫面中央時，滾動快門會造成 ±16 ms 差異。飛控不看 `time_usec`，只用接收時間與 `PLND_LAG` 補償姿態；10 ms 誤差在 30°/s 下約 0.3°（1.7 cm / 每 m 高）。

**螢幕延遲會變動：** 同樣設定下 ArUco 延遲在不同時段會差約 20 ms（約一個刷新週期），程式剛開的視窗偏高，跑幾分鐘後下降，推測是桌面合成路徑；所以不同時段的 `latency` 數字不要直接比，要交錯比較。
刷新率 60 → 100 Hz 交錯 3 輪：曝光 10 ms 中位 81 → 70 ms，螢幕延遲約 1.6 個刷新週期（60 Hz 約 27 ms），另加未知的面板處理時間。

**自動曝光：** 室內看螢幕時已到約 33 ms 上限，動態模糊和延遲都較差；戶外會自動縮短。手動曝光固定亮度風險較高（5 ms 看螢幕時 margin 25.9 < 門檻 30，tag 全被拒絕），預設維持自動。

**內參：** f 由尺量定案，主點與畸變以此 f 用 96 個視角重新擬合（`refit`）。

| 方法 | f |
|---|---|
| 中央 tag：影像邊長 x 距離 355 mm / 實體邊長（`focal`，螢幕寬取自 EDID 598 mm） | 746.2 |
| 全畫面擬合：使相機到螢幕面距離 = 355 mm 的 f | 745.5 |
| 自由擬合（單一姿態，未採用，分不出的範圍約 735~1260） | 1040~1063 |

相機和螢幕同一姿態時所有點都在同一平面，單一姿態的 f 可差 25%，所以不用自由擬合的 f；`calib` 也不會覆寫 f 已定案的校正檔。f 和畸變係數要成對使用，換 f 要跑 `refit`。
距離量測誤差約 ±5 mm，f 不確定度約 1.5%，距離 Z 等比例。

**主點：** 固定 f 後為 (653.1, 370.2)，統計誤差 0.1 px，但與自由擬合的 649~650 差 3~4 px，系統誤差約 ±3 px（約 ±4 mm / 每 m 高，固定偏移）。
相機安裝角度造成的偏移性質相同且無法在桌上校正：1° 約 1.7 cm / 每 m 高，比主點誤差大得多。

**支架鬆動（舊機架）：** 曾在 1 小時內從約 1° 轉到約 16°。機上相機必須鎖死。

**影像保護：** 影像年齡（USB 積壓 + 處理時間）超過 0.15 s 就停止送 `LANDING_TARGET`。VM 上 4 個 CPU 滿載實測：處理延遲 194 ms，超過 150 ms 的 186 幀全部擋下，送出的沒有超過 160 ms。Orin 4 個 CPU 滿載沒有觸發。

**飛控驗證：** ArduCopter SITL 飛一趟（VM，`--mode real`，tag 在螢幕上，起飛 6 m → LAND）：`PL.Heal` 100%、`TAcq` 96%、離群值 0，觸地 0.30 m/s。SITL 的飛機不會讓畫面變化，只驗證資料路徑，不代表閉迴路精度。Orin 上尚未接實體飛控驗證，sysid 改為 1 後也還沒在真實 ArduCopter 上跑過。

**注意 `CAP_PROP_BUFFERSIZE`：** 設 1 會讓此相機幀率掉到 15 fps，`UsbCamera` 用預設緩衝加積壓偵測。

**偵測結果的限制：** 全部在室內、靜止、高對比螢幕上測得，沒有動態模糊、戶外強光、陰影或反光，實飛的最遠偵測距離一定較短。
理論高度上限（ID0 0.75 m、14.7 px）約 39 m 只是像素換算，不是可用距離。

## 6. 模擬環境備註

- 下視相機：960x540 @20 Hz、hfov 80°，fx = fy = 572.0，cx = 480，cy = 270；安裝於 base_link（IMU）下方 3 cm，
  `models/iris_downcam/model.sdf` 的 link pose 相對外層 iris_demo 原點（腳架底），所以 z = 0.165
- 影像串流用 PX4 編好的 `libgazebo_gst_camera_plugin.so`（`PX4_DIR` 可覆寫路徑）；
  此環境 OpenCV 未編 GStreamer，程式用 python-gi 接收
- 真值：Gazebo `gz model -p`（起始 / 落地）與 SITL `SIM_STATE`（飛行中）；Gazebo +X = 北、+Y = 西
- SITL 與 Gazebo lockstep，模擬時間會與實際時間漂移，因此程式所有時間戳都用 host 接收時間
# ardupilot_Precision_landing
