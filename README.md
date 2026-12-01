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

real 模式預設 USB 相機（`camera_profiles/uhd4k_1280x720.json`）與飛控 USB（`/dev/serial/by-id/usb-ArduPilot_*-if00`，找不到才用 `/dev/ttyACM*`，再沒有才用 GPIO UART `/dev/ttyAMA0`，見 5.3）921600，只送 `LANDING_TARGET`，不解鎖、不切模式、不改飛控參數；由飛手切 LAND / RTL。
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

## 5.1 Raspberry Pi 5

與 Orin 同一套程式，不需要改程式碼。專案放在 `~/Workspaces/ardupilot_Precision_landing`，venv 在 `~/Workspaces/.venv_auto_land`。

```bash
sudo apt install -y cmake build-essential python3-dev       # pupil-apriltags 要從原始碼編譯（約 35 s）
python3 -m venv ~/Workspaces/.venv_auto_land && . ~/Workspaces/.venv_auto_land/bin/activate
pip install -r requirements-pi5.txt
python3 ap_precland.py --mode real --tag-sizes <實量值> --preview      # 飛控 USB 自動尋找（by-id）
```

- 飛控接 GPIO UART 時改用 `--conn /dev/ttyAMA0 --baud 921600`，並先用 `raspi-config` 開 UART、關 serial console
- SSH 登入開預覽：`DISPLAY=:0`（桌面是 Wayland，經 Xwayland 顯示，不需要 XAUTHORITY）
- AprilTag 函式庫偶爾印 `Error, more than one new minima found`：姿態解算遇到兩個可能解，函式庫仍回傳其中一個；90 s 內約 60 次，偵測率不受影響，對距離精度的影響尚未量過

實測（Pi 5 16 GB，1280x720 實體 tag，假飛控，預設 decimate 2、2 執行緒）：

| 項目 | Pi 5 | Orin 15W |
|---|---|---|
| 相機 / USB 傳輸 / 解碼 | 30.0 fps / 32.2 ms / 6.5 ms | 30.1 fps / 32 ms / 6.4 ms |
| 去畸變 | 1.8 ms | 3.1 ms |
| AprilTag 1 / 2 / 3 / 4 執行緒 | 19.8 / 12.8 / 10.4 / 11.5 ms | 2 執行緒 12–16 ms |
| 取得 → 送出（90 s，2798 幀偵測 2794） | 中位 20.0、p95 22.2 ms，30.0 Hz，CPU 約 1 核 | 中位 23 ms |
| 開預覽 | 中位 20.8、p95 26.9 ms，29.9 Hz | |
| 另外 2 核滿載 | 中位 23.3、p95 31.7 ms，29.9 Hz | |
| 另外 3 核滿載 + 預覽（4 核全滿） | 中位 50.0、p95 79.6 ms，28.6 Hz | |

溫度 49–60 °C，`get_throttled=0x0`（沒有降頻）。算力足夠，維持預設設定；`PLND_LAG` 沿用 0.05（相機與處理時間和 Orin 相同或更短）。
機上若還有其他重負載程式，要讓本程式保有至少 1 個空閒核心。

**Pi 5 螢幕測試（相機距螢幕 361 mm，螢幕 59.9 Hz）：**

| 項目 | 結果 |
|---|---|
| 焦距 | f = 748.1（校正檔 746.0，差 0.3%，在 EDID 螢幕寬度誤差內）→ 沿用 `uhd4k_1280x720.json` |
| 螢幕 → 解出 ArUco，格式比較（3 輪 x 60） | MJPG 1280x720 中位 100–102 ms；MJPG 640x360 98–100 ms；YUYV 640x360 灰階 99–103 ms → 無差異，維持 MJPG 1280x720 |
| 同上，曝光比較（2 輪 x 60） | 自動 98–101 ms；10 ms（`--exposure 100`）82–83 ms；5 ms（`--exposure 50`）72–80 ms |
| 螢幕 → 飛控收到（假飛控，2 輪 x 60） | 自動曝光中位 108–109 ms；曝光 10 ms 95–100 ms；60/60，29.5–29.9 Hz |

- 相機最高 30 fps（所有解析度），USB 2.0。延遲主要在相機內部與 30 fps 傳輸，改灰階（YUYV）或降解析度都不會變快，只會損失精度
- 能降延遲的是曝光：短曝光同時減少動態模糊。太暗時 AprilTag 會因 margin 不足被拒絕，固定曝光要在現場光線下確認（見 `--exposure`）
- `PLND_LAG` 維持 0.05：Pi 比 Orin 快 4–13 ms，在推算誤差內。接上飛控後串列埠來回延遲另外量
- YUYV 支援：`cam_test.py --fourcc YUYV ...`（`UsbCamera(fourcc="YUYV")`），只有 640x360 / 640x480 有 30 fps

**Pi 5 + 飛控（AcctonGodwit GA1，ArduCopter 重刷後）：**

| 項目 | 結果 |
|---|---|
| 參數 / 健康 | `PLND_ENABLED=1`、`PLND_TYPE=1`、`PLND_LAG=0.05`、`PLND_CAM_POS=(0.2, 0, 0.04)`；vision position healthy（Bad Vision Position 消失） |
| Pi ↔ 飛控 USB 來回（TIMESYNC 200 次） | 中位 2.9 ms、max 5.8 ms（單程約 1.5 ms，不影響 `PLND_LAG`） |
| 飛控是否收到 | 飛控回報 `PrecLand: Target Found` / `Init Complete` |
| 螢幕 tag 實測距離 | z = 0.360 m（尺量 0.361 m），標準差 0.07 mm |
| 完整流程 5 分鐘（飛控接電源模組，USB 相機 + 真飛控 + 螢幕 tag） | 8940 幀全部偵測、全部送出（29.8 fps）；取得 → 送出中位 17.8 ms、p95 22.6 ms、max 26.6 ms；z = 0.361 m（標準差 0.18 mm）；每幀都有飛控姿態；飛控 0 次斷線、USB 0 次斷線、Pi 無降頻（throttled=0x0） |

**飛控斷線處理：** 序列埠斷線時 pymavlink 寫入不報錯，所以用 heartbeat 判斷：3 s 沒收到就印 ERROR（每 5 s 重複）、狀態列顯示「飛控斷線」、
預覽顯示 `FC LINK LOST`、不計入送出，並每 2 s 重新開啟序列埠。real 預設 `--conn auto` 用 `/dev/serial/by-id/usb-ArduPilot_*-if00`：
飛控重開時若舊的 `ttyACM0` 還開著，新裝置會變成 `ttyACM1/2`，固定寫 `/dev/ttyACM0` 會永遠連不回來。
實測（USB 取消授權 6 s）：3 s 後報錯，恢復後 1 s 內重新連上、重新要求資料串流。啟動時飛控還沒出現會等待 60 s，不會直接結束。

**Pi 5 供電：** 3 A 電源時 Pi 5 的 USB 合計只供 600 mA（`/proc/device-tree/chosen/power/max_current` = 3000）。
相機申報 500 mA，飛控主韌體加周邊會超過上限。實測：飛控只靠 USB 供電時，相機一開始串流飛控就斷電（開相機 → 1 s 內斷線，
關相機 2 s 後重新開機；不是每次都發生）。飛控要由電池 / 電源模組供電，USB 只當資料線；或改用 5 A 電源。啟動時偵測到飛控只靠 USB 供電會警告。
飛控改接電源模組後（`POWER_STATUS` BRICK_VALID），相機 + 飛控連跑 5 分鐘沒有任何斷線（見上表）。
飛控重開時會先以 bootloader（by-id 名稱含 `-BL_`）出現幾秒，auto 與 `fc_bridge.sh` 都會跳過它，等主韌體起來才連。

**網路數傳（地面站經 Pi 連飛控）：** 飛控 USB 有兩個序列埠，`ap_precland` 用 `if00`，[fc_bridge.sh](fc_bridge.sh) 用 MAVProxy 把 `if02` 轉到網路，
兩者互不干擾、不增加降落延遲（需 `pip install --user --break-system-packages MAVProxy`）。

```bash
./fc_bridge.sh                  # 地面站 TCP 連 <Pi IP>:5760（一次一個連線）
./fc_bridge.sh 192.168.0.202    # 另外主動送 UDP 到該電腦 :14550
```

實測（Orin 經區網當地面站）：0.5 s 連上；1147 筆參數 23 s 讀完；ATTITUDE 等串流 10 Hz；網路來回中位 6 ms、max 10–42 ms；
飛控重開後自動重新連上（飛控 USB 消失時 MAVProxy 不會自己結束，`fc_bridge.sh` 偵測到裝置消失就重啟它）。
同一條 USB 上的兩個序列埠互不影響；「數傳和降落其中一邊斷線」實測是飛控只靠 USB 供電、相機一開就斷電重開，兩邊同時斷。
斷電重開後飛控可能停在 bootloader（`GA1-BL`），要重新插拔，所以實測前飛控一定要接電源模組。數傳沒有驗證，同一網段的人都能控制飛控，只在自己的區網使用。

## 5.2 Pi MIPI 相機（IMX219，Camera Module v2 感測器）

`ap_precland.py` 新增 `PiCamera`（Picamera2）。沒接 USB 相機（UHD4K）、有 IMX219 時，real 模式**自動**使用
`camera_profiles/imx219_1280x960.json`，指令不用改；也可明確指定 `--cam-profile camera_profiles/imx219_1280x960.json`。

```bash
rpicam-hello -t 0                                                       # 先確認相機畫面
python3 ap_precland.py --mode real --tag-sizes <實量值> --preview         # 用系統 python3（Picamera2 只有 apt 套件）
python3 cam_test.py --camera picam --screen-mm 598 latency --fps 60 --sweep   # cam_test 所有指令前加 --camera picam
```

- Picamera2 只有系統套件（`python3-picamera2`，Pi OS 內建）。venv 要用就重建成 `python3 -m venv --system-site-packages`
- 感測器固定用 1640x1232（2x2 binning、全視角，最高 81 fps），ISP 縮到 1280x960，取 YUV420 的 Y 平面當灰階：**不用解碼**
- 輸出要維持 4:3；16:9 會被裁切、視角變小（`cam_test.py --camera picam` 的 `--size` 預設已改為 1280x960）
- `--exposure` 單位同 USB（100 µs，`50` = 5 ms）；手動曝光時增益仍自動調整。**實飛用預設的自動曝光**（見下方「自動曝光」）
- 輸出色彩空間用 sYCC（Y 全範圍 0~255）；Picamera2 video 預設 Rec709 只有 16~235，白色最高 235、過曝判斷會失效
- 強制 HDMI（`video=HDMI-A-1:...D`）後螢幕沒有 EDID 寬度，`cam_test.py` 要加 `--screen-mm 598`
- 校正需要 scipy：`python3 -m pip install --user --break-system-packages scipy`

**實測（Pi 5，相機距螢幕 336 mm，螢幕 59.9 Hz）：**

| 項目 | 結果 |
|---|---|
| 內參（1280x960） | **f = 1017**（實拍 nested tag 定案，見下方；舊值 1008 由螢幕 336 mm 推得），主點 (644.1, 493.9)，RMS 0.174 px，32 視角 |
| 視角 | 含畸變 水平 63.0°、垂直 49.3°、對角 74.9°（官方 62.2° x 48.8°，差約 1%）；純針孔換算 64.4° x 50.5° |
| 畸變 | 不校正 1.88 px RMS → 校正後 0.17 px（k1 0.241、k2 −0.678、k3 0.586） |
| 水平定位（grid，8 點在畫面內） | 1 m 高約 5.0 mm RMS（最大 6.4 mm），高度方向 0.22% |
| 螢幕 → 解出 ArUco，1280x960（各 60 次） | 30 fps：自動 65 ms、曝光 5 ms 54 ms；**60 fps：自動 55 ms、5 ms 44 ms、2 ms 43 ms**。解析度無差異（USB UHD4K 約 100 ms） |
| 各階段 | 感測器時間戳 → 取得 14.5 ms（含讀出約 11.5 ms）、解碼 0、去畸變 1.9 ms、AprilTag 2 / 3 執行緒 12.7 / 10.3 ms |
| 螢幕 → 飛控收到（假飛控，各 80 次） | 3 執行緒：曝光 5 ms **70.7 ms**、自動 77.8 ms；2 執行緒：74.5 / 84.3 ms（USB UHD4K 95~108 ms） |
| 完整程式 60 s（預設校正檔自動選用，假飛控） | 處理 46.9 fps、全部送出；取得 → 送出中位 26.6、p95 37.6 ms；z = 0.333 m（尺量 0.336）標準差 0.14 mm |
| CPU / 溫度 | 3 執行緒約 2.4 核（2 執行緒 2.1 核，但較慢）；62 °C，沒有降頻 |

**焦距定案（實拍 nested tag，2026-11-18）：** 相機朝下對三層 tag（ID 0/1/2 = 17.4 / 3.5 / 0.7 cm），尺量距離 104.7 cm。
ID0 影像邊長 169.2 px、傾斜 4.5°，240 幀反推 f = 1016.9（標準差 0.25 px）；以 f = 1017 重擬畸變後 ID0 解出 Z = 1.047 m，
重投影誤差 0.19 → 0.07 px。舊值 1008 算出 1.038 m（短 0.8%）。誤差來源主要是尺量：距離 ±5 mm、邊長 ±1 mm 各約 ±0.5% f。
官方 62.2° 是含畸變的實際視角，與實測 63.0° 相符；「f ≈ 1059」是用標稱 3.04 mm 焦距換算，實際鏡頭約 2.92 mm。
ID1 以 3.5 cm 算出 1.031 m（短 1.5%）：與 ID0 的像素邊長比 4.91 推得 ID1 實際約 3.54 cm，建議用游標卡尺重量 ID1、ID2。
ID2 在 1 m 只有約 7 px（低於 `tag_min_px` 12），約 0.6 m 以下才會用到。
複測：相機對準已知尺寸 tag、以尺量距離比對 CSV 的 z（z 與 f 成正比：f_新 = f × 尺量 / z）；換 f 要用 `refit` 重擬畸變。
影響範圍：水平位置 = tag 實際邊長 × 像素偏移 / tag 像素邊長，**與 f 無關**；只有算出的高度 Z 與 f 成正比（1% → 1 m 高差 1 cm）。

**自動曝光（實飛）：** 相機自己的 AE / AGC 一直開著（`--ae-mode short`：亮度不足時先加增益、曝光短拖影少；
60 fps 時曝光上限 16.6 ms），程式再依 **tag 本身的亮度** 調曝光補償（EV，−2 ~ +3），避免整體測光被周圍影響：

- 看到 tag（或 ID 正確但對比不足、margin < 30 而沒採用）：tag 範圍內白色 p95 ≥ 245（陽光直射白色平台、過曝）→ EV 降；< 150（平台在陰影）→ EV 升
- 沒看到 tag 但畫面中央 > 15% 飽和（還認不出的過曝平台）→ EV 降；1.5 s 沒看到 tag 且中央不飽和 → EV 慢慢回 0
- 每 0.3 s 最多調 1/3 EV，等 AE 收斂、不振盪。`--no-tag-ae` 關閉；每幀的 曝光_ms / 增益 / EV / tag 白黑亮度寫在 CSV

螢幕模擬光照（`cam_test.py --camera picam --screen-mm 598 ae --profile camera_profiles/imx219_1280x960.json`，
A 正常 / B 只有白色平台亮、周圍全黑 / C 平台在陰影（光量 1/6）、周圍全白，每段 8 s，順序 ABACABC）：

| | 陰影 C 的偵測率（2 s 後） | 總偵測率 |
|---|---|---|
| 只用相機 AE（`--no-tag-ae`） | 0%（tag 有找到，但對比不足 margin 10 被拒絕） | 69~70% |
| 加 tag 亮度補償（預設） | 100%（EV 自動升到 +1.65~+2.3，0.5 s 內恢復；陰影 1/12 時約 1.7 s） | **98~99.6%** |

- 過曝方向：強制 EV +3 讓白色飽和，0.3 s 起逐步降到 +1.0（白色 p95 244），偵測全程 100%
- 限制：螢幕亮度遠低於陽光，B 場景沒有真正過曝；動態模糊、陽光反光、陰影邊界橫過 tag 都要實飛確認，
  看 CSV 的 EV / tag白_p95 / 偵測欄位

**光線太暗（曝光與增益都到上限）：** 實測約 6.5 lux 的室內昏暗環境，60 fps 下曝光 16.6 ms、增益 9.8 都已到頂，
EV 補償已經沒有作用；tag 其實看得清楚，但 AprilTag 的 decision margin 是絕對亮度單位，白色只到約 83 時 margin 只有 16（門檻 30）而被拒絕。
程式預設在畫面偏暗（亮處 p99.5 < 160）時先做對比拉伸（最暗 1% → 0、最亮 0.5% → 255，只改亮度、不改幾何）再偵測：

| 同一昏暗場景（各 10 s） | 偵測率 | margin | 偵測耗時 |
|---|---|---|---|
| 不拉伸（`--no-dark-stretch`） | 0%（0/600） | — | 12.3 ms |
| 對比拉伸（預設，約 x3） | **100%**（506/506，57 fps） | 49.4 | 18.8 ms |
| 拉伸 + `--min-fps 30`（曝光上限 33 ms） | 100%（30 fps） | 49.8 | 14.7 ms |

- `--min-fps 30`：增益到頂時允許相機降到 30 fps、曝光加長到 33 ms（延遲約 +8 ms、拖影加倍），只在拉伸後仍認不出時才用
- 暗處增益高、雜訊大，角點會比較抖；夜間 / 室內昏暗降落仍建議在平台加燈或用自發光 / 反光材質的 tag
- CSV 的 `對比拉伸` 欄位 > 1 代表該幀是靠拉伸偵測的

**`PLND_LAG` = 0.035（USB 為 0.05）：**

| 拍攝 → 飛控收到 | 戶外短曝光 | 室內自動曝光（60 fps 上限 16.6 ms） |
|---|---|---|
| 半個曝光時間 | 0.5 ms | 8.3 ms |
| 畫面中央讀出 → 取得（14.5 − 半個讀出 5.8） | 8.7 ms | 8.7 ms |
| 取得 → 送出（3 執行緒） | 22.5 ms | 22.5 ms |
| USB 傳到飛控 | 1.5 ms | 1.5 ms |
| 合計 | **約 33 ms** | **約 41 ms** |

交叉檢查：e2e 70.7 − 幀相位 8.3 − 半個曝光 2.5 − 螢幕延遲 27 ≈ 33 ms，一致。

**換成 MIPI 相機後飛控要改的參數**（`params/precland_real_imx219.parm`）：

- `PLND_LAG` 0.05 → **0.035**
- `PLND_CAM_POS_X/Y/Z`：**MIPI 相機鏡頭相對 IMU 的位置重新用尺量**（FRD，m；USB 相機的 0.2 / 0 / 0.04 不適用）
- `PLND_ORIENT` 25（朝下）不變；其餘 PLND 參數不變。飛控不需要 FOV（送的是機體座標的 3D 位置）
- **安裝方向**：程式預設「影像上方 = 機頭」。排線方向不同時影像會轉 90° / 180°，用 `--cam-yaw 90 / 180 / 270` 修正；
  開 `--preview` 把 tag 往機頭方向移，確認 FWD 數值變大、往右移 RIGHT 變大
- 鏡頭是定焦：0.34 m 處仍可校正與偵測（ArUco / ChArUco / AprilTag 全部解出），更近時的清晰度未量過

## 5.3 飛控連線改用 GPIO UART（Pi 5 → 飛控 TELEM3，不用 USB）

**接線（3.3 V 準位，TX/RX 交叉）：**

| Pi 5 40-pin | 飛控 TELEM3 |
|---|---|
| Pin 8（GPIO14 / TXD0） | RX |
| Pin 10（GPIO15 / RXD0） | TX |
| Pin 6（GND） | GND |

TELEM3 的 5V 不要接到 Pi。改走 UART 後飛控**不再由 Pi 供電**，一定要接電池 / 電源模組。

**Pi 5 設定**（已完成；`/boot/firmware/config.txt` 備份為 `config.txt.bak_before_uart0`）：
`config.txt` 的 `[all]` 下加 `dtparam=uart0=on` 後重開 → 出現 `/dev/ttyAMA0`（`pinctrl get 14,15` 顯示 TXD0 / RXD0）。
開機 console 在 debug 接頭 `ttyAMA10`（`serial0`），不佔用 GPIO UART，`cmdline.txt` 不用改。使用者需在 `dialout` 群組。

**飛控參數（AcctonGodwit GA1：TELEM3 = SERIAL5 / USART2）：**

| 參數 | 值 | 原值 | 說明 |
|---|---|---|---|
| `SERIAL5_PROTOCOL` | 2 | 2 | MAVLink2 |
| `SERIAL5_BAUD` | **921**（921600） | 115 | 降落需要的串流約 4.4 kB/s，921600 下只佔 4.8%；115200 會佔約 38%，每則訊息傳輸時間也多 8 倍 |
| `BRD_SER5_RTSCTS` | **0** | 2（自動） | 只接 TX/RX，沒有 RTS/CTS，關閉流量控制 |

改 `BRD_SERn_RTSCTS` 後要重開飛控。其他飛控板 TELEM3 不一定是 SERIAL5，要查該板 hwdef 的 UART 對照表。

**執行：**
```bash
python3 ap_precland.py --mode real --conn uart --tag-sizes 0:0.174,1:0.0354,2:0.007
```
`--conn auto`（預設）：有飛控 USB 先用 USB，沒接 USB 時自動用 `/dev/ttyAMA0`；`--conn uart` 只用 UART。鮑率預設 921600（`--baud`）。

**連線延遲實測（`python3 link_test.py`，同時跑和 ap_precland 相同的資料串流，各 500 次 TIMESYNC 來回）：**

| 連線 | 來回中位 | p95 | p99 | 最大 | 單向估計 | 串流遺失 / 壞封包 |
|---|---|---|---|---|---|---|
| USB（if00） | 4.94 ms | 5.35 | 5.95 | 6.38 | 2.5 ms | 0 / 0 |
| **UART 921600（TELEM3）** | **2.47 ms** | 3.56 | 3.76 | 4.94 | **1.2 ms** | 0 / 0 |

UART 比 USB 快約 1.2 ms（單向），也不受 USB 供電 / 重新枚舉影響。完整程式走 UART 30 s：59.8 fps、1573/1573 幀全部送出，
飛控回報 `PrecLand: Target Found`；取得 → 送出中位 18.0 ms（p95 27.8）。
相機端（曝光、讀出、偵測）沒有改變，整體延遲只差這約 1 ms，所以**不需要重做螢幕 e2e 測試**，`PLND_LAG` 維持 0.035。

**UART 連不上 / 被干擾時（例如另一台電腦同時接飛控 USB）：** 先在 Pi 執行 `python3 link_test.py --scan`（只聽不送，逐一試鮑率），依判斷處理：

| 掃描結果 | 原因 | 處理 |
|---|---|---|
| 完全沒有資料 | 接線、飛控沒電、該埠不是 MAVLink、Pi UART 沒開 | TX↔RX 交叉、GND；`SERIAL5_PROTOCOL` 2；`dtparam=uart0=on` |
| 921600 以外的鮑率才解得出 | 飛控參數被改回（例如另一台電腦的地面站寫入整份參數檔） | 程式加 `--baud <該值>`，或把 `SERIAL5_BAUD` 改回 921 |
| 解得出但完整封包比例低 | 雜訊 / 接地迴路：另一台電腦經 USB、Pi 經 GND 線各自接地，電位不同 | GND 線要接、TX/RX/GND 絞在一起且越短越好、遠離電源線與 ESC；另一台電腦用筆電電池供電；仍不穩就降鮑率（460800 / 115200，兩端一起改） |
| 正常，但程式仍連不上 | Pi 上另一個程式佔用 `/dev/ttyAMA0` | `fuser -v /dev/ttyAMA0`，關掉重複的 ap_precland / `fc_bridge.sh` |

ap_precland 在 real 模式使用系統 ID 1、元件 ID 191（companion），不會和地面站（255）衝突，也不會遮蔽 GCS 失效保護。地面站若有元件選單，上傳任務請選 1-1（飛控），不要選 1-191（Pi）。
看到 tag 時 LANDING_TARGET 約 60 Hz、每則約 72 bytes（約 4.3 kB/s），沒有指定目標，飛控會轉送到其他 MAVLink 埠：USB 可忽略，57600 數傳約佔 75%。

**網路數傳：** `fc_bridge.sh` 使用飛控 USB 的第二個埠（if02），不接 USB 就沒有。要同時有數傳，可用 Pi 5 另一組 UART
（例如 `dtoverlay=uart2-pi5`，GPIO4/5）接飛控 TELEM1 / TELEM2，再執行 `BRIDGE_DEV=/dev/ttyAMA2 BAUD=921600 ./fc_bridge.sh`（飛控該埠也設 MAVLink2、921）。

## 5.4 開機自動啟動（systemd，換電池上下電）

`systemd/precland.service`：Pi 一上電開機就執行
`python3 ap_precland.py --mode real --conn uart --tag-sizes 0:0.166,1:0.033,2:0.007`（以使用者 `user`、專案資料夾為工作目錄）。
程式結束或出錯 3 s 後自動重啟（例如飛控比 Pi 晚上電、60 s 沒 heartbeat），不限次數。停止時送 SIGINT（同 Ctrl-C），會寫完紀錄與 Excel。

| 動作 | 指令 |
|---|---|
| 安裝 / 改參數後更新 | 編輯 `systemd/precland.service` 的 `ExecStart`，再 `./systemd/install_precland_service.sh` |
| 狀態 | `systemctl status precland` |
| 即時輸出 | `journalctl -u precland -f`（本次開機全部：`journalctl -u precland -b`） |
| 暫時停止（下次開機仍會啟動） | `sudo systemctl stop precland` |
| 重新啟動 | `sudo systemctl restart precland` |
| 取消開機啟動 | `sudo systemctl disable --now precland` |
| 完全移除 | `./systemd/install_precland_service.sh --uninstall` |

實測（2026-11-26）：重開機後約 3 s 啟動、6 s 開始送出；`systemctl stop` 1.7 s 結束並存檔；強制終止後 3 s 自動重啟。
手動執行 ap_precland / `link_test.py` 前要先 `sudo systemctl stop precland`（相機與 `/dev/ttyAMA0` 同時只能一個程式用）。
服務加了 `--no-log`：不寫每幀 CSV、不存 Excel。要分析某次飛行時，拿掉 `ExecStart` 的 `--no-log` 再重新安裝。
每次服務啟動前執行 `systemd/clean_logs.sh`：刪除 `logs/` 內超過 7 天的檔案，總量仍超過 2 GB 就從最舊的刪起（環境變數 `KEEP_DAYS`、`MAX_MB`；不碰子資料夾）。
記憶體：`pupil_apriltags` 偵測即時影像時 C 層會持續增加記憶體（實測含姿態估測約 9 MB/min，Python 物件穩定在 27 MB，`malloc_trim` 釋放不了）。
每次上電重新開始，一顆電池的飛行時間只增加數百 MB；16 GB 的 Pi 連續執行約一天才會有問題。直接拔電可能讓最後幾秒資料遺失，極少數情況損壞 SD 卡。

## 6. 模擬環境備註

- 下視相機：960x540 @20 Hz、hfov 80°，fx = fy = 572.0，cx = 480，cy = 270；安裝於 base_link（IMU）下方 3 cm，
  `models/iris_downcam/model.sdf` 的 link pose 相對外層 iris_demo 原點（腳架底），所以 z = 0.165
- 影像串流用 PX4 編好的 `libgazebo_gst_camera_plugin.so`（`PX4_DIR` 可覆寫路徑）；
  此環境 OpenCV 未編 GStreamer，程式用 python-gi 接收
- 真值：Gazebo `gz model -p`（起始 / 落地）與 SITL `SIM_STATE`（飛行中）；Gazebo +X = 北、+Y = 西
- SITL 與 Gazebo lockstep，模擬時間會與實際時間漂移，因此程式所有時間戳都用 host 接收時間
# ardupilot_Precision_landing
