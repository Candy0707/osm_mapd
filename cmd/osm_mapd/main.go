// osm_mapd — CandyPilot 專用超輕量級 Go 離線地圖、測速照相與免金鑰即時路況守護程式。
// 訂閱 gpsLocationIns，輸出沿用並擴充 sunnypilot 規格的 liveMapDataSP。
// Author: Candy
package main

import (
	"context"
	"encoding/json"
	"errors"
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
	"github.com/Candy0707/osm_mapd/internal/twrd"
	"github.com/Candy0707/osm_mapd/internal/types"
	"github.com/Candy0707/osm_mapd/internal/updater"
)

// Version 於編譯時期由 Makefile ldflags 注入。
var Version = "dev"

// 幀頻調度常數（以 gpsLocationIns 10 Hz 為基準）：
const (
	preloadEveryFrames     uint64 = 10     // 每 10 幀（約 1 秒）檢查 TWRD 視窗重建或鄰近圖磚預載
	statusEveryFrames      uint64 = 50     // 每 50 幀（約 5 秒）寫入 Params 狀態並熱讀目標側向加速度
	trafficEveryFrames     uint64 = 200    // 每 200 幀（約 20 秒）輪詢 1 個免金鑰路況來源（6 來源完整一輪約 120 秒）
	firstUpdateDelayFrames uint64 = 50     // 啟動後第 50 幀（約 5 秒）執行首次圖資／測速包同步
	retryUpdateFrames      uint64 = 600    // 本機尚無道路圖資時，每 600 幀（約 60 秒）重試同步
	regularUpdateFrames    uint64 = 216000 // 本機已有道路圖資時，每 216000 幀（約 6 小時）定期檢查更新
)

// regionEntry 用於自動依首次 GPS 座標對應全球分區 ID。
type regionEntry struct {
	ID      string     `json:"id"`
	BBox    [4]float64 `json:"bbox"` // [minLat, minLon, maxLat, maxLon]
	Enabled bool       `json:"enabled"`
}

type regionConfig struct {
	Regions []regionEntry `json:"regions"`
}

// preloader 統一抽象 TWRD 視窗預載與 JSON 圖磚鄰格預載。
type preloader interface {
	StepPreload(lat, lon float64)
}

func main() {
	dataDir := flag.String("data-dir", "/data/osm_mapd", "離線圖資與測速點根目錄")
	paramsDir := flag.String("params-dir", "", "openpilot Params 目錄（留空自動偵測）")
	socketPath := flag.String("socket", ipc.DefaultBridgeSocketPath, "與 CandyPilot cereal 橋接之 Unix Socket 路徑")
	regionsFile := flag.String("regions-config", "config/regions.json", "全球分區設定檔路徑")
	checkConfig := flag.Bool("check-config", false, "僅驗證設定與目錄權限後結束")
	flag.Parse()

	log.Printf("[osm_mapd] 啟動 CandyPilot osm_mapd (version=%s, author=Candy, mode=single-thread-framed)", Version)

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

	// 1. 初始化圖資來源：若已有台灣 TWRD 單檔（tw_roads.bin.gz）則優先以 mmap 啟用，否則使用 0.25° JSON 圖磚
	twrdPath := filepath.Join(roadDir, "tw_roads.bin.gz")
	tileLoader := tile.NewLoader(roadDir, camDir, 9)
	var twrdSrc *twrd.Source
	var activeSrc matcher.Source = tileLoader
	var activePreloader preloader = tileLoader
	sourceKind := "tiles"

	if src, err := twrd.NewSource(twrdPath, camDir); err == nil {
		twrdSrc = src
		activeSrc = src
		activePreloader = src
		sourceKind = "twrd"
	}
	defer func() {
		if twrdSrc != nil {
			_ = twrdSrc.Close()
		}
	}()

	engine := matcher.NewEngine(activeSrc, targetLatAccel)

	// 2. 初始化免金鑰公開即時路況管理器（無獨立執行緒，由主迴圈依幀頻輪詢）
	var trafficMgr *traffic.Manager
	if liveTrafficOn {
		trafficMgr = traffic.NewManager()
	}

	// 3. 初始化 GitHub Releases 自動更新器（於同步完成回呼中直接重載或熱切換至 TWRD）
	upd := updater.NewUpdater(githubRepo, *dataDir, func() {
		if _, err := os.Stat(twrdPath); err == nil {
			if twrdSrc != nil {
				twrdSrc.Reload()
			} else if src, err := twrd.NewSource(twrdPath, camDir); err == nil {
				twrdSrc = src
				activePreloader = src
				sourceKind = "twrd"
				engine.SetSource(src)
				log.Printf("[osm_mapd] 偵測到新版 TWRD 單檔圖資，已熱切換為 mmap 模式")
			}
			return
		}
		tileLoader.Invalidate()
	})
	regions := loadRegions(*regionsFile)

	// 4. 建立與 CandyPilot cereal (gpsLocationIns -> liveMapDataSP) 的無鎖短逾時 Socket 橋接
	bus, err := ipc.NewUnixSocketBus(*socketPath)
	if err != nil {
		log.Fatalf("[osm_mapd] 啟動 IPC 橋接失敗: %v", err)
	}
	defer bus.Close()
	log.Printf("[osm_mapd] 等待 CandyPilot cereal 橋接連線 (%s)...", *socketPath)

	regionDetected := regionID != "" && regionID != "auto"
	var frame uint64
	nextUpdateFrame := firstUpdateDelayFrames

	// 5. 單執行緒主迴圈：以 GPS 幀為統一時脈，先完成即時匹配並發佈，再依幀頻調度所有週期性任務
	for {
		if ctx.Err() != nil {
			log.Printf("[osm_mapd] 收到終止訊號，安全關閉。")
			return
		}

		gps, err := bus.ReadGPS()
		if err != nil {
			if ctx.Err() != nil {
				log.Printf("[osm_mapd] 收到終止訊號，安全關閉。")
				return
			}
			if errors.Is(err, ipc.ErrTimeout) {
				continue
			}
			time.Sleep(100 * time.Millisecond)
			continue
		}

		// 若無有效定位，仍回傳空結構以維持 Socket 請求/回應配對，避免橋接端卡死
		if !gps.HasFix {
			_ = bus.PublishLiveMapDataSP(types.LiveMapDataSP{})
			continue
		}

		frame++

		// 若為全球自動分區模式，於首次取得有效 gpsLocationIns 時自動決定區域
		if !regionDetected {
			if autoReg := detectRegion(regions, gps.Latitude, gps.Longitude); autoReg != "" {
				log.Printf("[osm_mapd] 依 gpsLocationIns 自動偵測區域: %s", autoReg)
				regionID = autoReg
				regionDetected = true
			}
		}

		var activeIncidents []types.TrafficIncident
		if trafficMgr != nil {
			activeIncidents = trafficMgr.Snapshot()
		}

		// 即時執行道路匹配與前方 1200m 路網展開，並立即回傳 liveMapDataSP（最低延遲）
		out := engine.Evaluate(gps, activeIncidents)
		if err := bus.PublishLiveMapDataSP(out); err != nil {
			log.Printf("[osm_mapd] 發佈 liveMapDataSP 失敗: %v", err)
		}

		// --- 以下為統一幀頻調度任務（皆在主迴圈依序執行，零背景執行緒、零鎖） ---

		// A. 每 10 幀（約 1 秒）：TWRD 視窗預先重建（> 800m）或 JSON 鄰格預載
		if frame%preloadEveryFrames == 0 && activePreloader != nil {
			activePreloader.StepPreload(gps.Latitude, gps.Longitude)
		}

		// B. 每 50 幀（約 5 秒）：熱讀 Params 側向加速度設定並寫入狀態供 CandyPilot UI 顯示
		if frame%statusEveryFrames == 0 {
			engine.SetTargetLatAccel(params.GetFloat("OsmMapdTargetLatAccel", targetLatAccel))
			statusBytes, _ := json.Marshal(map[string]any{
				"version":             Version,
				"region":              regionID,
				"source":              sourceKind,
				"road_name":           out.RoadName,
				"speed_limit_mps":     out.SpeedLimit,
				"live_incidents":      len(activeIncidents),
				"height_above_ground": out.HeightAboveGnd,
				"height_valid":        out.HeightValid,
				"frame":               frame,
				"updated_unix_sec":    time.Now().Unix(),
			})
			_ = params.Put("OsmMapdLastStatus", string(statusBytes))
		}

		// C. 每 200 幀（約 20 秒）：輪詢 1 個免金鑰即時路況來源（6 來源完整輪詢週期約 120 秒）
		if trafficMgr != nil && frame%trafficEveryFrames == 10 {
			trafficMgr.Step(ctx)
		}

		// D. 依幀距執行離線圖資／測速包同步（尚無圖資每 600 幀重試，有圖資後每 216000 幀檢查更新）
		if regionDetected && frame >= nextUpdateFrame {
			_ = upd.SyncRegion(ctx, regionID)
			if hasRoadTiles(*dataDir) {
				nextUpdateFrame = frame + regularUpdateFrames
			} else {
				nextUpdateFrame = frame + retryUpdateFrames
			}
		}
	}
}

func hasRoadTiles(dataDir string) bool {
	if _, err := os.Stat(filepath.Join(dataDir, "roads", "tw_roads.bin.gz")); err == nil {
		return true
	}
	matches, err := filepath.Glob(filepath.Join(dataDir, "roads", "*.json*"))
	return err == nil && len(matches) > 0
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
