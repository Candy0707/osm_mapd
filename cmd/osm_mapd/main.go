// osm_mapd — CandyPilot 專用超輕量級 Go 離線地圖、測速照相與免金鑰即時路況守護程式。
// 訂閱 gpsLocationIns，輸出沿用並擴充 sunnypilot 規格的 liveMapDataSP。
// Author: Candy
package main

import (
	"context"
	"encoding/json"
	"flag"
	"fmt"
	"log"
	"os"
	"os/signal"
	"path/filepath"
	"syscall"
	"time"

	"github.com/Candy0707/osm_mapd/internal/ipc"
	"github.com/Candy0707/osm_mapd/internal/matcher"
	"github.com/Candy0707/osm_mapd/internal/tile"
	"github.com/Candy0707/osm_mapd/internal/traffic"
	"github.com/Candy0707/osm_mapd/internal/types"
	"github.com/Candy0707/osm_mapd/internal/updater"
)

// Version 於編譯時期由 Makefile ldflags 注入。
var Version = "dev"

// regionEntry 用於自動依首次 GPS 座標對應全球分區 ID。
type regionEntry struct {
	ID      string     `json:"id"`
	BBox    [4]float64 `json:"bbox"` // [minLat, minLon, maxLat, maxLon]
	Enabled bool       `json:"enabled"`
}

type regionConfig struct {
	Regions []regionEntry `json:"regions"`
}

func main() {
	dataDir := flag.String("data-dir", "/data/osm_mapd", "離線圖資與測速點根目錄")
	paramsDir := flag.String("params-dir", "", "openpilot Params 目錄（留空自動偵測）")
	socketPath := flag.String("socket", ipc.DefaultBridgeSocketPath, "與 CandyPilot cereal 橋接之 Unix Socket 路徑")
	regionsFile := flag.String("regions-config", "config/regions.json", "全球分區設定檔路徑")
	checkConfig := flag.Bool("check-config", false, "僅驗證設定與目錄權限後結束")
	flag.Parse()

	log.Printf("[osm_mapd] 啟動 CandyPilot osm_mapd (version=%s, author=Candy)", Version)

	params := ipc.NewParams(*paramsDir)
	githubRepo := params.Get("OsmMapdGithubRepo", "Candy0707/osm_mapd")
	regionID := params.Get("OsmMapdRegion", "auto")
	liveTrafficOn := params.GetBool("OsmMapdLiveTrafficEnabled", true)
	targetLatAccel := params.GetFloat("OsmMapdTargetLatAccel", 2.0)

	roadDir := filepath.Join(*dataDir, "roads")
	camDir := filepath.Join(*dataDir, "cameras")
	_ = os.MkdirAll(roadDir, 0o755)
	_ = os.MkdirAll(camDir, 0o755)

	if *checkConfig {
		fmt.Printf("OK: version=%s dataDir=%s paramsDir=%s repo=%s region=%s liveTraffic=%v latAccel=%.2f\n",
			Version, *dataDir, params.BaseDir, githubRepo, regionID, liveTrafficOn, targetLatAccel)
		return
	}

	ctx, cancel := signal.NotifyContext(context.Background(), syscall.SIGINT, syscall.SIGTERM)
	defer cancel()

	// 1. 初始化低記憶體 LRU 圖磚載入器（預設最多常駐 9 張 0.25° 網格）
	loader := tile.NewLoader(roadDir, camDir, 9)
	engine := matcher.NewEngine(loader, targetLatAccel)

	// 2. 啟動免金鑰公開即時路況背景輪詢器（警廣 + 高公局 1968 TISV）
	var trafficMgr *traffic.Manager
	if liveTrafficOn {
		trafficMgr = traffic.NewManager(120 * time.Second)
		trafficMgr.Start(ctx)
	}

	// 3. 啟動 GitHub Releases 自動更新器（啟動延遲 30 秒檢查，之後每 6 小時比對 manifest.json）
	upd := updater.NewUpdater(githubRepo, *dataDir, func() {
		loader.Invalidate()
	})
	regions := loadRegions(*regionsFile)

	resolvedRegionCh := make(chan string, 1)
	if regionID != "" && regionID != "auto" {
		resolvedRegionCh <- regionID
	}

	go runUpdaterLoop(ctx, upd, regionID, resolvedRegionCh)

	// 4. 建立與 CandyPilot cereal (gpsLocationIns -> liveMapDataSP) 的低延遲 Socket 橋接
	bus, err := ipc.NewUnixSocketBus(*socketPath)
	if err != nil {
		log.Fatalf("[osm_mapd] 啟動 IPC 橋接失敗: %v", err)
	}
	defer bus.Close()
	go func() {
		<-ctx.Done()
		_ = bus.Close()
	}()
	log.Printf("[osm_mapd] 等待 CandyPilot cereal 橋接連線 (%s)...", *socketPath)

	regionDetected := regionID != "" && regionID != "auto"
	lastStatusWrite := time.Time{}

	// 5. 主迴圈：事件驅動接收 gpsLocationIns，即時計算並發佈 liveMapDataSP
	for {
		select {
		case <-ctx.Done():
			log.Printf("[osm_mapd] 收到終止訊號，安全關閉。")
			return
		default:
		}

		gps, err := bus.ReadGPS()
		if err != nil {
			if ctx.Err() != nil {
				return
			}
			time.Sleep(100 * time.Millisecond)
			continue
		}

		// 若無有效定位，仍回傳空結構以維持 Socket 請求/回應配對，避免橋接端卡死
		if !gps.HasFix {
			_ = bus.PublishLiveMapDataSP(types.LiveMapDataSP{})
			continue
		}

		// 若為全球自動分區模式，於首次取得有效 gpsLocationIns 時自動決定區域並觸發下載
		if !regionDetected {
			if autoReg := detectRegion(regions, gps.Latitude, gps.Longitude); autoReg != "" {
				log.Printf("[osm_mapd] 依 gpsLocationIns 自動偵測區域: %s", autoReg)
				regionID = autoReg
				regionDetected = true
				select {
				case resolvedRegionCh <- autoReg:
				default:
				}
			}
		}

		var activeIncidents []types.TrafficIncident
		if trafficMgr != nil {
			activeIncidents = trafficMgr.Snapshot()
		}

		// 執行道路匹配、前方展開（速限/下一個速限/曲率/紅綠燈/停止牌/測速照相/即時路況）
		out := engine.Evaluate(gps, activeIncidents)

		if err := bus.PublishLiveMapDataSP(out); err != nil {
			log.Printf("[osm_mapd] 發佈 liveMapDataSP 失敗: %v", err)
		}

		// 每 5 秒更新一次狀態至 Params 供 CandyPilot UI 顯示（減少磁碟寫入）
		if time.Since(lastStatusWrite) >= 5*time.Second {
			lastStatusWrite = time.Now()
			engine.SetTargetLatAccel(params.GetFloat("OsmMapdTargetLatAccel", targetLatAccel))
			statusBytes, _ := json.Marshal(map[string]any{
				"version":          Version,
				"region":           regionID,
				"road_name":        out.CurrentRoadName,
				"speed_limit_mps":  out.SpeedLimit,
				"live_incidents":   len(activeIncidents),
				"updated_unix_sec": time.Now().Unix(),
			})
			_ = params.Put("OsmMapdLastStatus", string(statusBytes))
		}
	}
}

func hasRoadTiles(dataDir string) bool {
	matches, err := filepath.Glob(filepath.Join(dataDir, "roads", "*.json*"))
	return err == nil && len(matches) > 0
}

func runUpdaterLoop(ctx context.Context, upd *updater.Updater, initialRegion string, regionCh <-chan string) {
	region := initialRegion
	if region == "" || region == "auto" {
		select {
		case <-ctx.Done():
			return
		case region = <-regionCh:
		}
	}

	select {
	case <-ctx.Done():
		return
	case <-time.After(5 * time.Second):
	}
	_ = upd.SyncRegion(ctx, region)

	for {
		interval := 6 * time.Hour
		if !hasRoadTiles(upd.DataRootDir) {
			interval = 60 * time.Second
		}
		select {
		case <-ctx.Done():
			return
		case <-time.After(interval):
			_ = upd.SyncRegion(ctx, region)
		}
	}
}

func loadRegions(path string) []regionEntry {
	data, err := os.ReadFile(path)
	if err != nil {
		return nil
	}
	var cfg regionConfig
	if err := json.Unmarshal(data, &cfg); err != nil {
		return nil
	}
	return cfg.Regions
}

func detectRegion(regions []regionEntry, lat, lon float64) string {
	for _, r := range regions {
		if !r.Enabled {
			continue
		}
		if lat >= r.BBox[0] && lon >= r.BBox[1] && lat <= r.BBox[2] && lon <= r.BBox[3] {
			return r.ID
		}
	}
	return "asia/taiwan"
}
