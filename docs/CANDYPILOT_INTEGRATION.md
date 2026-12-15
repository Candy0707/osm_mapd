# CandyPilot 整合與部署指南（`openpilot/sunnypilot/osm_mapd/`）

- **作者 / 署名**：Candy
- **掛載路徑**：`openpilot/sunnypilot/osm_mapd/`
- **訂閱訊息**：`gpsLocationIns`
- **發佈訊息**：`liveMapDataSP`（沿用 sunnypilot schema 並向後相容擴充）

---

## 1. 建立獨立 GitHub 倉庫並掛載為子模組

### 步驟 1：初始化 `osm_mapd` 獨立倉庫

```bash
# 將本 zip 解壓後的 osm_mapd 資料夾推上你的 GitHub（例如 Candy0707/osm_mapd）
cd osm_mapd
git init -b main
git add .
git commit -m "feat: initial osm_mapd for CandyPilot (by Candy)"
git remote add origin https://github.com/Candy0707/osm_mapd.git
git push -u origin main
```

### 步驟 2：在 CandyPilot 中掛載子模組

```bash
cd /path/to/openpilot
git submodule add https://github.com/Candy0707/osm_mapd.git sunnypilot/osm_mapd
git submodule update --init --recursive
```

> **注意**：在 `cmd/osm_mapd/main.go` 或 `Params`（`OsmMapdGithubRepo`）中，預設已指向 `Candy0707/osm_mapd`，若你改用其他倉庫名稱，只需更新該參數即可。

---

## 2. Cap'n Proto（`cereal`）欄位對接指南

為避免破壞上游 sunnypilot 既有欄位與相容性，請**保留 `liveMapDataSP` 原有欄位編號不變**，並在結構尾端追加擴充欄位（完整定義請參考 `cereal/live_map_data_sp_ext.capnp`）：

1. 開啟 CandyPilot 中的 `cereal/custom.capnp`（或 `cereal/log.capnp`，視你的分支定義位置而定）。
2. 找到 `struct LiveMapDataSP`，確認原本最後一個欄位的編號（假設為 `@N`）。
3. 從 `@(N+1)` 起依序加入以下擴充欄位：
   - `trafficLightAheadValid @... :Bool;`
   - `trafficLightAheadDistance @... :Float32;`
   - `stopSignAheadValid @... :Bool;`
   - `stopSignAheadDistance @... :Float32;`
   - `speedCameraAheadValid @... :Bool;`
   - `speedCameraAheadDistance @... :Float32;`
   - `speedCameraAheadSpeedLimit @... :Float32;`
   - `speedCameraAheadType @... :UInt8;`
   - `trafficIncidentAheadValid @... :Bool;`
   - `trafficIncidentAheadDistance @... :Float32;`
   - `trafficIncidentAheadType @... :Text;`
   - `trafficLiveSpeedMps @... :Float32;`
   - `upcomingCurvatures @... :List(Float32);`
   - `upcomingCurvatureDistances @... :List(Float32);`
4. 確認 `cereal/services.py` 中已註冊：
   - `"gpsLocationIns"`（CandyPilot 既有的慣導融合 GPS 服務）
   - `"liveMapDataSP": (True, 10., 1)`（或依你的 UI / 控制需求設定為 1 Hz ~ 10 Hz）

---

## 3. 在 CandyPilot `manager` 中註冊啟動流程

在 `system/manager/process_config.py` 加入 `osm_mapd` 啟動項目（透過 `sunnypilot_bridge/osm_mapd_launcher.py` 自動檢查並啟動編譯好的 Go ARM64 執行檔，避免直接把大執行檔塞進主倉庫）：

```python
# 於 system/manager/process_config.py 中加入：
PythonProcess(
  "osm_mapd",
  "sunnypilot.osm_mapd.sunnypilot_bridge.osm_mapd_launcher",
  only_onroad,  # 或 always_run（若希望停車連 Wi-Fi 時就能背景更新圖資，建議 always_run）
),
```

> **建議使用 `always_run`**：因為車機通常在停車連上家用 Wi-Fi 或手機熱點時下載每週地圖與每日測速照相更新，`osm_mapd` 在 offroad 狀態會自動進入低功耗待命模式（僅做背景更新檢查，不執行 10 Hz 匹配）。

---

## 4. `Params` 設定鍵一覽

所有參數皆可由 CandyPilot UI 或 SSH 透過 `Params` 動態調整：

| Param Key | 類型 | 預設值 | 說明 |
| :--- | :--- | :--- | :--- |
| `OsmMapdEnabled` | Bool (`"1"`/`"0"`) | `"1"` | 啟用 / 停用 `osm_mapd` |
| `OsmMapdRegion` | String | `"auto"` | 區域代碼（如 `"asia/taiwan"`），`"auto"` 會依首次 GPS 自動決定 |
| `OsmMapdGithubRepo` | String | `"Candy0707/osm_mapd"` | GitHub Releases 來源倉庫 |
| `OsmMapdLiveTrafficEnabled` | Bool (`"1"`/`"0"`) | `"1"` | 啟用 / 停用車機端免費公開即時路況輪詢 |
| `OsmMapdTargetLatAccel` | Float String | `"2.0"` | 彎道建議車速計算用之目標側向加速度（m/s²） |
| `OsmMapdGpsService` | String | `"gpsLocationIns"` | 訂閱的 GPS 服務名稱（預設鎖定 `gpsLocationIns`） |
| `OsmMapdLastStatus` | JSON String（唯讀） | `{}` | 寫出目前圖資版本、測速版本、即時路況件數供 UI 顯示 |

---

## 5. 與 CandyPilot `LongBlend` / 彎道減速模組對接範例

在你的縱向控制模組（例如 `long_blend.py` 或曲率控速模組）中，透過 `SubMaster(['liveMapDataSP'])` 即可直接取得：

```python
sm.update(0)
if sm.updated['liveMapDataSP']:
  map_data = sm['liveMapDataSP']
  # 基本資訊
  road_name = map_data.currentRoadName
  speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.0
  next_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.0
  next_limit_dist = map_data.speedLimitAheadDistance

  # 紅綠燈與停止牌（可用於輔助 LongBlend 提早切換 E2E）
  has_tl = map_data.trafficLightAheadValid and map_data.trafficLightAheadDistance < 120.0
  has_stop = map_data.stopSignAheadValid and map_data.stopSignAheadDistance < 100.0

  # 測速照相預警
  has_cam = map_data.speedCameraAheadValid and map_data.speedCameraAheadDistance < 400.0
  cam_limit = map_data.speedCameraAheadSpeedLimit
```

---

## 6. 首次上機檢查清單

1. 確認 GitHub Actions 的 `build-osm-maps.yml`、`build-speed-cameras.yml` 與 `build-release-binary.yml` 皆至少成功執行過一次並產生 Release。
2. 確認 `cereal` 已重新編譯（`scons -u cereal/`）且 `liveMapDataSP` 新欄位生效。
3. 在車機 SSH 執行 `./bin/osm_mapd --check-config` 驗證 `Params` 路徑與圖資目錄權限（`/data/osm_mapd`）。
4. 開啟 `tmux` 或檢視 `OsmMapdLastStatus` 確認已成功訂閱 `gpsLocationIns` 並穩定輸出 `liveMapDataSP`。

---

*Signed by Candy*
