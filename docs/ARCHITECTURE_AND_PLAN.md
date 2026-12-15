# CandyPilot `osm_mapd` 詳細架構規劃與自動化流程文件

- **作者 / 署名**：Candy
- **文件版本**：v1.0
- **目標專案**：CandyPilot（`openpilot/sunnypilot/osm_mapd/`）
- **適用硬體**：comma three / comma 3X（Qualcomm Snapdragon 845, Linux ARM64）

---

## 1. 設計目標與系統邊界

本模組旨在為 CandyPilot 提供一套**極低資源佔用、全球分區可擴充、資料全自動更新**的車載地圖與路況引擎，解決上游 `pfeiferj/mapd` 缺少紅綠燈、停止牌、台灣測速照相與即時路況的問題。

### 核心需求對照表

| 需求項目 | 設計決策 | 技術依據 |
| :--- | :--- | :--- |
| 車機端實作語言 | **Go（靜態 ARM64 Binary）** | 無 Python GIL 與 GC 停頓，常駐記憶體 15–25 MB，10 Hz 匹配 CPU 佔用 < 2% |
| IPC 資料介面 | **Cap'n Proto (`msgq`) + `Params`** | 沿用 sunnypilot `liveMapDataSP` 降低維護成本；`Params` 管理區域與開關 |
| GPS 來源 | **`gpsLocationIns`** | 直接訂閱 CandyPilot 慣導融合後的低延遲高精度定位 |
| 地圖涵蓋範圍 | **全球分區切片（`0.25° × 0.25°` 網格）** | 依 Geofabrik 區域打包，車機僅下載所需區域並以 LRU 快取載入周遭圖磚 |
| 離線基礎特徵 | **路名、紅綠燈、停止牌、速限、下一個速限、曲率** | 建置期自 OSM PBF 完整提取並預計算點位曲率與道路連通圖 |
| 測速照相點 | **全自動公開資料（無手動檔案）** | 台灣警政署開放資料集 7320 + 全球 OSM `speed_camera` 每日自動合併去重 |
| 即時路況 | **車機端直連免費公開資料（無 TDX）** | 警廣即時路況 + 高公局 1968 TISV 雲端開放資料，斷網優雅降級 |
| 自動化更新 | **GitHub Actions + GitHub Releases** | 每週建置 OSM 圖資、每日更新測速點，透過 `manifest.json` + SHA256 安全更新 |
| 離線測試工具 | **標準 GPS 軌跡回放 CLI (`tracktest`)** | 支援 GPX / CSV / JSON 軌跡與 JSON 預期結果自動斷言 |

---

## 2. 系統總覽架構

```text
+===========================================================================+
|                         GitHub Actions 自動化管線                          |
|                                                                           |
|  [每週排程 build-osm-maps.yml]          [每日排程 build-speed-cameras.yml]  |
|   Geofabrik 全球分區 .osm.pbf            台灣警政署 7320 + OSM speed_camera |
|              │                                         │                  |
|              ▼                                         ▼                  |
|    scripts/build_osm_tiles.py            scripts/build_speed_cameras.py   |
|    提取 Way/速限/曲率/紅綠燈/停止牌        座標標準化 + 空間去重 + 分區切片   |
|              │                                         │                  |
|              └────────────────────┬────────────────────┘                  |
|                                   ▼                                       |
|                     scripts/generate_manifest.py                          |
|                     產生 manifest.json + SHA256                            |
|                                   │                                       |
|                                   ▼                                       |
|                        GitHub Releases 託管                               |
|             (maps-latest / cameras-latest / bin-latest)                   |
+===================================│=======================================+
                                    │ HTTPS (車機連網時背景比對版本)
                                    ▼
+===========================================================================+
|              Comma 3 / 3X 車機端 (openpilot/sunnypilot/osm_mapd)           |
|                                                                           |
|  ┌──────────────────────┐   ┌──────────────────────────────────────────┐  |
|  │ Background Updater   │   │ Live Traffic Poller (每 90-120 秒)        │  |
|  │ - 比對 manifest.json  │   │ - 台灣警廣即時路況 (免金鑰 JSON)          │  |
|  │ - SHA256 校驗        │   │ - 高公局 1968 TISV (免金鑰 XML.gz)        │  |
|  │ - 原子目錄切換        │   │ - 記憶體 R-Grid 快取 + TTL 自動過期       │  |
|  └──────────┬───────────┘   └────────────────────┬─────────────────────┘  |
|             │ /data/osm_mapd/tiles/              │ 唯讀快照指標            |
|             ▼                                    ▼                        |
|  ┌─────────────────────────────────────────────────────────────────────┐  |
|  │                Go Core Daemon (10 Hz 主迴圈)                         │  |
|  │                                                                     │  |
|  │  [msgq: gpsLocationIns] ──▶ Map Matcher (投影 + 航向濾波 + 遲滯)     │  |
|  │                                   │                                 │  |
|  │                                   ▼                                 │  |
|  │                        Upcoming Lookahead (前方 1200m 展開)          │  |
|  │                        - 當前路名 / 當前速限 / 下一個速限與距離       │  |
|  │                        - 前方曲率陣列 & 建議過彎車速                 │  |
|  │                        - 前方紅綠燈 / 停止牌距離                     │  |
|  │                        - 前方測速照相距離、速限與拍攝方向過濾         │  |
|  │                        - 前方即時路況事件與壅塞車速                   │  |
|  │                                   │                                 │  |
|  │                                   ▼                                 │  |
|  │                     [msgq: liveMapDataSP] + [Params]                │  |
|  └─────────────────────────────────────────────────────────────────────┘  |
+===========================================================================+
```

---

## 3. 全球分區切片與圖磚格式設計

### 3.1 兩層分區策略

1. **下載層 — 全球區域包（Regions）**：
   - 在 `config/regions.json` 中維護 Geofabrik 對應的區域列表（例如 `asia/taiwan`、`asia/japan`、`north-america/us-california`、`europe/germany` 等）。
   - 車機端可依據 `Params` 設定（`OsmMapdRegion`）或首次取得 `gpsLocationIns` 後依經緯度邊界框自動辨識所在區域，僅下載對應區域的壓縮包（台灣全區壓縮後約 15–35 MB）。
2. **查詢層 — 固定經緯度網格圖磚（`0.25° × 0.25°`）**：
   - 每個網格大小約 `27.7 km × 25.5 km`（在台灣緯度）。
   - 檔名規則：`tile_{lat_bucket:.2f}_{lon_bucket:.2f}.json.gz`（例如高雄楠梓區對應 `tile_22.50_120.25.json.gz`）。
   - 車機端 `TileLoader` 使用 **LRU Cache（預設上限 9 張圖磚）**，僅載入車輛所在格與周遭鄰接格，記憶體占用穩定控制在極低水位。

### 3.2 圖磚內含資料結構

每張圖磚在建置期即完成前處理，減少車機即時運算負擔：

- **Roads (`ways`)**：
  - `id`（OSM Way ID）
  - `name`（路名，優先 `name:zh-Hant` / `name` / `ref`）
  - `highway`（道路等級：`motorway`、`trunk`、`primary`、`secondary`、`residential` 等）
  - `maxspeed_mps`（已正規化為 m/s，若 OSM 未標註則依區域道路等級推估並標記 `maxspeed_estimated: true`）
  - `oneway`（`-1` 逆向、`0` 雙向、`1` 正向）
  - `lanes`（車道數）
  - `nodes`（序列節點：`lat`, `lon`, `node_id`, `curvature`）
- **Node Features (`features`)**：
  - `traffic_signals`（紅綠燈節點座標與關聯 `way_ids`）
  - `stop_signs`（停止牌節點座標、方向與關聯 `way_ids`）
- **Speed Cameras（獨立每日圖磚 `cam_{lat}_{lon}.json.gz`）**：
  - 與週更的 OSM 圖磚分離儲存，每日更新時車機只需下載數百 KB 的測速點包，不需重下整份地圖。
  - 欄位：`id`, `lat`, `lon`, `speed_limit_mps`, `bearing_deg`（`-1` 表示雙向或無方向）, `camera_type`（固定測速、區間測速、闖紅燈科技執法）, `source`（`tw_npa` / `osm`）。

---

## 4. 核心演算法設計

### 4.1 即時道路匹配（Map Matching）

車機收到 `gpsLocationIns`（10 Hz）後執行：

1. **候選篩選**：取車輛所在網格及距離邊界 `< 500 m` 的鄰近網格，用每條 `way` 的 Bounding Box 快速剔除非候選路段。
2. **綜合評分函數**：
   $$\text{Score} = w_d \cdot d_{\perp} + w_\theta \cdot \Delta\theta + w_c \cdot \text{ContinuityBonus}$$
   - $d_{\perp}$：車輛座標至線段的最短投影距離（公尺，超過 35 m 剔除）。
   - $\Delta\theta$：車輛航向 `bearingDeg` 與路段切線方向之夾角差（考慮單行道方向性，雙向道取正反向較小夾角）。
   - $\text{ContinuityBonus}$：若候選 `way` 等於上一幀匹配路段或與其端點相連，給予遲滯加分，防止高架橋與平面道路重疊時頻繁跳動。

### 4.2 前方路網展開（Upcoming Lookahead）

沿著匹配到的 `way` 依行駛方向往前方追蹤最遠 **1,200 公尺**：

- 當到達當前 `way` 端點時，透過共用 `node_id` 尋找下一條相連路段，優先選擇：
  1. 同路名或同道路等級（`highway`）且轉向角最小（最直行）的接續路段；
  2. 排除禁止逆向的單行道。
- 沿展開路徑依序累積距離 `dist_m`，提取：
  - **下一個速限**：第一個與當前速限不同的路段速限與距離。
  - **曲率與建議過彎車速**：使用三點外接圓（Menger Curvature）計算曲率 $\kappa = \frac{4 \cdot \text{Area}(\triangle P_{i-1}P_iP_{i+1})}{|P_{i-1}P_i|\cdot|P_iP_{i+1}|\cdot|P_{i-1}P_{i+1}|}$，並依據最大舒適側向加速度 $a_{\text{lat}}$（預設 `2.0 m/s²`，可由 `Params` 調整）計算建議車速：
    $$v_{\text{curve}} = \sqrt{\frac{a_{\text{lat}}}{\max(|\kappa|, 10^{-5})}}$$
  - **紅綠燈與停止牌**：比對展開路徑上的節點與 15 m 內的號誌／停止牌，回傳最近一個的距離與座標。
  - **測速照相**：篩選路徑前方 1,000 m 內、垂直距離 `< 25 m` 且拍攝方向與車頭航向相容（雙向或夾角 `< 60°`）的測速點，輸出距離、速限與類型。

---

## 5. 即時路況免金鑰公開資料架構

因不使用需要個人申請金鑰的 TDX，車機端內建可插拔的 `TrafficProvider` 介面，直接定時拉取政府免金鑰公開資料（預設 120 秒輪詢一次，HTTP Timeout 8 秒）：

1. **內政部警政署警察廣播電臺（PBS）即時路況**：
   - 免金鑰公開 JSON/CSV 來源，涵蓋全台國道、省道與市區即時事故、施工、壅塞、掉落物與管制。
   - 具經緯度座標者直接映射至空間索引；僅有文字里程者留作路線關鍵字輔助比對。
2. **交通部高速公路局 1968 TISV 雲端開放資料（`tisvcloud.freeway.gov.tw`）**：
   - 免金鑰開放存取之即時路況事件與路段車速 XML.gz 檔案。
   - 解析事故事件位置與路段即時車速，於車機行駛國道時提供前方壅塞與事故預警。
3. **斷網與異常容錯**：
   - 所有事件附帶 `ExpiresAt`（預設 TTL 15 分鐘）；無網路時不阻塞主迴圈、不佔用重試 CPU，逾時自動清空過期路況。

---

## 6. GitHub Actions 自動化更新流程

| Workflow 檔案 | 觸發排程 | 產出 Release Tag | 說明 |
| :--- | :--- | :--- | :--- |
| `build-osm-maps.yml` | 每週日 UTC 02:00 + 手動觸發 | `maps-latest` | 依 `config/regions.json` 矩陣平行建置各分區圖磚，產出 `manifest.json` 與 SHA256 |
| `build-speed-cameras.yml` | 每日 UTC 03:00 + 手動觸發 | `cameras-latest` | 抓取台灣警政署 7320 + OSM 測速點，去重切片並產出 `cameras-manifest.json` |
| `build-release-binary.yml` | Push `main` / 打 Tag (`v*`) | `vX.Y.Z` | 執行 `go vet`、`go test`、離線軌跡回歸測試，並編譯 `linux/arm64` 與 `linux/amd64` 靜態執行檔 |

### 車機端安全更新流程

1. 啟動後延遲 30 秒檢查網路，下載 Release 上的 `manifest.json`。
2. 比對本地 `version` 與 `sha256`，若有新版本則下載至暫存目錄 `/data/osm_mapd/staging/`。
3. 驗證檔案 SHA256 完整一致後解壓縮至新版本資料夾，最後以 **POSIX 原子 `rename` / symlink 切換** 指向新資料夾，並通知 `TileLoader` 清空快取重新載入——確保即使更新中途斷電也絕不損毀現有圖資。

---

## 7. 車機端資源佔用預估（Comma 3 / 3X）

| 指標 | 預估值 | 控制手段 |
| :--- | :--- | :--- |
| 執行檔體積 | ~8–12 MB | Go 靜態編譯 + `-ldflags="-s -w"` |
| 常駐記憶體（RSS） | ~15–25 MB | 圖磚 LRU 上限 9 張 + 物件複用池（`sync.Pool`） |
| CPU 使用率（10 Hz） | < 1.5%（單核） | BBox 粗篩 + 預計算曲率 + 無額外執行期直譯開銷 |
| 磁碟空間（台灣單區） | ~30–60 MB | gzip 壓縮網格圖磚 + 舊版自動清理 |

---

*Signed by Candy*
