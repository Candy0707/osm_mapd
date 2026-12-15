// Package tile 實作低記憶體 LRU 圖磚載入器，僅常駐車輛周遭圖磚，
// 並支援熱重載（當背景更新器原子切換新版圖資時無縫刷新快取）。
// Author: Candy
package tile

import (
	"compress/gzip"
	"container/list"
	"encoding/json"
	"io"
	"os"
	"path/filepath"
	"sync"

	"github.com/Candy0707/osm_mapd/internal/types"
)

type cacheEntry struct {
	key  TileKey
	tile *RoadTile
}

// Loader 管理道路圖磚與獨立測速照相圖磚的按需載入與 LRU 快取。
type Loader struct {
	mu           sync.RWMutex
	roadDir      string
	cameraDir    string
	stepDeg      float64
	maxTiles     int
	lruList      *list.List
	lruMap       map[TileKey]*list.Element
	cameraCache  map[TileKey][]types.SpeedCamera
}

// NewLoader 建立一個低記憶體圖磚載入器（maxTiles 預設為 9，即車輛周遭 3x3 網格）。
func NewLoader(roadDir, cameraDir string, maxTiles int) *Loader {
	if maxTiles <= 0 {
		maxTiles = 9
	}
	return &Loader{
		roadDir:     roadDir,
		cameraDir:   cameraDir,
		stepDeg:     DefaultTileStepDeg,
		maxTiles:    maxTiles,
		lruList:     list.New(),
		lruMap:      make(map[TileKey]*list.Element, maxTiles),
		cameraCache: make(map[TileKey][]types.SpeedCamera, maxTiles),
	}
}

// Invalidate 清空所有快取（於背景更新器完成原子替換新版圖資或測速點時呼叫）。
func (l *Loader) Invalidate() {
	l.mu.Lock()
	defer l.mu.Unlock()
	l.lruList.Init()
	l.lruMap = make(map[TileKey]*list.Element, l.maxTiles)
	l.cameraCache = make(map[TileKey][]types.SpeedCamera, l.maxTiles)
}

// GetSurroundingTiles 取得指定座標所在格及其 1 格鄰域（最多 4~9 張，視距離邊界而定）的可用圖磚。
func (l *Loader) GetSurroundingTiles(lat, lon float64) []*RoadTile {
	center := KeyForCoord(lat, lon, l.stepDeg)
	// 僅在接近邊界（0.03 度 ≈ 3.3 km）時才額外載入相鄰圖磚，極大化省記憶體
	const borderMargin = 0.03
	dLats := []float64{0}
	dLons := []float64{0}
	if lat-center.LatBucket < borderMargin {
		dLats = append(dLats, -l.stepDeg)
	}
	if (center.LatBucket+l.stepDeg)-lat < borderMargin {
		dLats = append(dLats, l.stepDeg)
	}
	if lon-center.LonBucket < borderMargin {
		dLons = append(dLons, -l.stepDeg)
	}
	if (center.LonBucket+l.stepDeg)-lon < borderMargin {
		dLons = append(dLons, l.stepDeg)
	}

	tiles := make([]*RoadTile, 0, len(dLats)*len(dLons))
	for _, dl := range dLats {
		for _, dn := range dLons {
			k := KeyForCoord(center.LatBucket+dl+0.001, center.LonBucket+dn+0.001, l.stepDeg)
			if t := l.getRoadTile(k); t != nil {
				tiles = append(tiles, t)
			}
		}
	}
	return tiles
}

// GetSurroundingCameras 取得指定座標周遭的所有測速照相點（合併每日獨立測速圖磚與道路圖磚內嵌測速點）。
func (l *Loader) GetSurroundingCameras(lat, lon float64) []types.SpeedCamera {
	tiles := l.GetSurroundingTiles(lat, lon)
	var result []types.SpeedCamera
	seen := make(map[string]struct{})

	for _, t := range tiles {
		k := TileKey{LatBucket: t.LatBucket, LonBucket: t.LonBucket}
		// 優先加入每日獨立更新的測速圖磚
		for _, c := range l.getCameraTile(k) {
			if _, ok := seen[c.ID]; !ok {
				seen[c.ID] = struct{}{}
				result = append(result, c)
			}
		}
		// 合併圖磚內嵌測速點（供離線測試或無獨立測速包時使用）
		for _, c := range t.Cameras {
			if _, ok := seen[c.ID]; !ok {
				seen[c.ID] = struct{}{}
				result = append(result, c)
			}
		}
	}
	return result
}

func (l *Loader) getRoadTile(k TileKey) *RoadTile {
	l.mu.Lock()
	if elem, ok := l.lruMap[k]; ok {
		l.lruList.MoveToFront(elem)
		tile := elem.Value.(*cacheEntry).tile
		l.mu.Unlock()
		return tile
	}
	l.mu.Unlock()

	// 鎖外執行磁碟 I/O 與 JSON 解碼，避免阻塞其他協程
	loaded := l.loadRoadTileFromDisk(k)
	if loaded == nil {
		return nil
	}

	l.mu.Lock()
	defer l.mu.Unlock()
	if elem, ok := l.lruMap[k]; ok {
		l.lruList.MoveToFront(elem)
		return elem.Value.(*cacheEntry).tile
	}
	elem := l.lruList.PushFront(&cacheEntry{key: k, tile: loaded})
	l.lruMap[k] = elem
	if l.lruList.Len() > l.maxTiles {
		oldest := l.lruList.Back()
		if oldest != nil {
			l.lruList.Remove(oldest)
			delete(l.lruMap, oldest.Value.(*cacheEntry).key)
		}
	}
	return loaded
}

func (l *Loader) loadRoadTileFromDisk(k TileKey) *RoadTile {
	// 依序嘗試：標準 .json.gz、標準 .json、測試範例 sample_tile_*.json
	candidates := []struct {
		path string
		gz   bool
	}{
		{filepath.Join(l.roadDir, k.RoadFilename(true)), true},
		{filepath.Join(l.roadDir, k.RoadFilename(false)), false},
		{filepath.Join(l.roadDir, "sample_"+k.RoadFilename(false)), false},
	}

	for _, c := range candidates {
		f, err := os.Open(c.path)
		if err != nil {
			continue
		}
		var reader io.Reader = f
		var gzr *gzip.Reader
		if c.gz {
			gzr, err = gzip.NewReader(f)
			if err != nil {
				_ = f.Close()
				continue
			}
			reader = gzr
		}

		var rt RoadTile
		decErr := json.NewDecoder(reader).Decode(&rt)
		if gzr != nil {
			_ = gzr.Close()
		}
		_ = f.Close()
		if decErr != nil {
			continue
		}
		rt.BuildIndexes()
		return &rt
	}
	return nil
}

func (l *Loader) getCameraTile(k TileKey) []types.SpeedCamera {
	if l.cameraDir == "" {
		return nil
	}
	l.mu.RLock()
	if cams, ok := l.cameraCache[k]; ok {
		l.mu.RUnlock()
		return cams
	}
	l.mu.RUnlock()

	var loaded []types.SpeedCamera
	candidates := []struct {
		path string
		gz   bool
	}{
		{filepath.Join(l.cameraDir, k.CameraFilename(true)), true},
		{filepath.Join(l.cameraDir, k.CameraFilename(false)), false},
	}
	for _, c := range candidates {
		f, err := os.Open(c.path)
		if err != nil {
			continue
		}
		var reader io.Reader = f
		var gzr *gzip.Reader
		if c.gz {
			gzr, err = gzip.NewReader(f)
			if err != nil {
				_ = f.Close()
				continue
			}
			reader = gzr
		}
		var ct CameraTile
		decErr := json.NewDecoder(reader).Decode(&ct)
		if gzr != nil {
			_ = gzr.Close()
		}
		_ = f.Close()
		if decErr == nil {
			loaded = ct.Cameras
			break
		}
	}

	l.mu.Lock()
	l.cameraCache[k] = loaded
	l.mu.Unlock()
	return loaded
}
