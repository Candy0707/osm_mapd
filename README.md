# osm_mapd — CandyPilot 全球離線 OSM 地圖、測速照相與即時路況守護程式

> **作者 / 署名**：Candy  
> **目標系統**：CandyPilot（openpilot / sunnypilot 分支）  
> **子模組掛載路徑**：`openpilot/sunnypilot/osm_mapd/`  
> **車機端實作語言**：Go（靜態連結 Linux ARM64 單一執行檔，極低 CPU 與記憶體佔用）

---

## 專案簡介

`osm_mapd` 是專為 **CandyPilot** 打造的輕量化車載地圖引擎，定位為上游 `pfeiferj/mapd` 的強化替代方案。除了保留極低資源佔用的 Go 靜態執行檔架構外，完整擴充了台灣與全球道路環境所需的關鍵特徵：

- **完整 OSM 離線特徵**：路名、紅綠燈（`traffic_signals`）、停止牌（`stop`）、當前速限、下一個速限（含距離）、預計算與即時道路曲率。
- **全自動測速照相資料庫**：每日由 GitHub Actions 自動抓取公開資料（台灣內政部警政署開放資料 + 全球 OSM `speed_camera` / `enforcement`）合併去重並發佈，車機端自動下載校驗，無需手動維護檔案。
- **免金鑰即時路況**：車機端背景非同步輪詢公開免費路況資料（警廣即時路況、高公局 1968 TISV 雲端開放資料），斷網時自動優雅降級，不影響離線地圖運作。
- **全球分區切片架構**：支援全球分區建置與 `0.25° × 0.25°` 空間網格圖磚（LRU 快取僅載入車輛周遭圖磚，常駐記憶體約 15–25 MB）。
- **無縫銜接 CandyPilot IPC**：訂閱自訂的 `gpsLocationIns`，並沿用 sunnypilot 的 `liveMapDataSP`（Cap'n Proto / `msgq`）搭配 `Params` 進行低延遲通訊。
- **標準離線 GPS 軌跡測試工具**：內建 `tracktest` CLI 工具，支援 GPX / CSV / JSON 軌跡回放與自動化回歸斷言。

---

## 目錄結構

```text
osm_mapd/
├── README.md                          # 本說明文件
├── Makefile                           # 本地建置、ARM64 交叉編譯、測試指令
├── go.mod                             # Go 模組設定
├── docs/
│   ├── ARCHITECTURE_AND_PLAN.md       # 完整架構設計、演算法與自動化流程規劃（署名 Candy）
│   └── CANDYPILOT_INTEGRATION.md      # CandyPilot 子模組掛載、Cap'n Proto 與啟動整合指南（署名 Candy）
├── config/
│   └── regions.json                   # 全球分區切片與 Geofabrik 來源註冊表
├── cereal/
│   └── live_map_data_sp_ext.capnp     # liveMapDataSP 擴充與 gpsLocationIns 介面規格
├── cmd/
│   ├── osm_mapd/main.go               # 車機端主常駐程式（10 Hz 匹配 + 背景更新 + 即時路況）
│   └── tracktest/main.go              # 標準離線 GPS 軌跡回放與斷言測試工具
├── internal/
│   ├── types/types.go                 # 核心資料結構定義
│   ├── geo/                           # Haversine、點線投影、航向濾波、Menger 曲率計算
│   ├── tile/                          # 0.25° 網格圖磚格式與 LRU 低記憶體載入器
│   ├── matcher/                       # 即時道路匹配與前方路網展開（下一個速限/紅綠燈/停止牌/測速）
│   ├── traffic/                       # 公開免金鑰即時路況引擎（警廣 + 高公局 1968 TISV）
│   ├── updater/                       # GitHub Releases manifest.json 與 SHA256 自動更新器
│   └── ipc/                           # Params 讀寫與 msgq (gpsLocationIns / liveMapDataSP) 橋接層
├── scripts/
│   ├── build_osm_tiles.py             # OSM (.osm.pbf) 全球分區切片建置管線
│   ├── build_speed_cameras.py         # 每日全自動測速照相合併去重建置腳本
│   ├── generate_manifest.py           # GitHub Releases manifest.json 產生器
│   └── run_offline_validation.py      # 資料格式與演算法離線驗證腳本
├── sunnypilot_bridge/
│   └── osm_mapd_launcher.py           # CandyPilot manager 啟動包裝器
├── testdata/                          # 高雄市區→國道1號模擬圖磚與 GPX/CSV/JSON 測試軌跡
└── .github/workflows/
    ├── build-osm-maps.yml             # 每週自動建置全球分區 OSM 圖資並發佈 Release
    ├── build-speed-cameras.yml        # 每日自動更新測速照相並發佈 Release
    └── build-release-binary.yml       # 自動測試與 Linux ARM64 執行檔編譯發佈
```

---

## 快速開始

### 1. 在開發機執行單元測試與離線軌跡測試

```bash
# 執行 Go 單元測試
make test

# 建置離線軌跡測試工具並跑高雄範例軌跡
make build-tracktest
./bin/tracktest \
  --tiles ./testdata \
  --track ./testdata/sample_track_kaohsiung.csv \
  --expect ./testdata/expected_kaohsiung.json
```

### 2. 交叉編譯 Comma 3 / 3X（Linux ARM64）靜態執行檔

```bash
make build-arm64
# 產出：bin/osm_mapd-linux-arm64（零外部動態函式庫依賴）
```

### 3. 作為 Git Submodule 掛載至 CandyPilot

```bash
cd /data/openpilot
git submodule add https://github.com/Candy0707/osm_mapd.git sunnypilot/osm_mapd
git submodule update --init --recursive
```

詳細的 Cap'n Proto 欄位對接、`process_config.py` 設定與架構規劃，請參閱：
- [架構與自動化流程完整規劃](./docs/ARCHITECTURE_AND_PLAN.md)
- [CandyPilot 整合與部署指南](./docs/CANDYPILOT_INTEGRATION.md)

---

*Signed by Candy*
