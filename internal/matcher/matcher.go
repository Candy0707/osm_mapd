// Package matcher 實作即時道路匹配引擎（GPS 投影 + 航向濾波 + 遲滯防抖）
// 以及前方 1200 公尺路網展開（下一個速限、曲率、紅綠燈、停止牌、測速照相、即時路況）。
// Author: Candy
package matcher

import (
	"math"

	"github.com/Candy0707/osm_mapd/internal/geo"
	"github.com/Candy0707/osm_mapd/internal/tile"
	"github.com/Candy0707/osm_mapd/internal/types"
)

const (
	// MaxMatchDistM 最大允許道路匹配橫向誤差（公尺）。
	MaxMatchDistM = 35.0
	// MaxHeadingDiffDeg 最大允許航向夾角差（度）。
	MaxHeadingDiffDeg = 65.0
	// BBoxMarginDeg 候選道路 BBox 粗篩緩衝（約 45 公尺）。
	BBoxMarginDeg = 0.00045
)

// MatchResult 代表單一幀 gpsLocationIns 在離線圖磚中的最佳匹配狀態。
type MatchResult struct {
	Matched      bool
	Tile         *tile.RoadTile
	Way          *types.Way
	SegIndex     int     // 車輛落於 Nodes[SegIndex] -> Nodes[SegIndex+1] 線段上
	SegT         float64 // 投影點於該線段之歸一化比例 [0, 1]
	Forward      bool    // true=沿節點遞增方向行駛, false=沿節點遞減方向行駛
	LateralDistM float64 // 車輛至道路中心線橫向距離 (m)
	HeadingDiff  float64 // 車輛航向與路段方向夾角 (deg)
	Score        float64 // 綜合評分（越低越好）
}

// Engine 封裝具狀態遲滯（Hysteresis）的即時道路匹配器與前方展開器。
type Engine struct {
	loader            *tile.Loader
	lastWayID         int64
	targetLatAccel    float64
	lookaheadDistM    float64
	curvatureStepDist float64
}

// NewEngine 建立道路匹配引擎。
func NewEngine(loader *tile.Loader, targetLatAccel float64) *Engine {
	if targetLatAccel <= 0 {
		targetLatAccel = 2.0
	}
	return &Engine{
		loader:            loader,
		targetLatAccel:    targetLatAccel,
		lookaheadDistM:    1200.0,
		curvatureStepDist: 25.0,
	}
}

// SetTargetLatAccel 動態更新過彎建議車速的目標側向加速度（支援 Params 熱更新）。
func (e *Engine) SetTargetLatAccel(a float64) {
	if a > 0.5 && a < 5.0 {
		e.targetLatAccel = a
	}
}

// Match 依據當前 gpsLocationIns 在周遭圖磚中找出最可能的道路與行進方向。
func (e *Engine) Match(gps types.GPSLocationIns) (MatchResult, []*tile.RoadTile) {
	tiles := e.loader.GetSurroundingTiles(gps.Latitude, gps.Longitude)
	if len(tiles) == 0 {
		return MatchResult{Matched: false}, nil
	}

	best := MatchResult{Matched: false, Score: math.MaxFloat64}
	// 低速（< 1.5 m/s）時 GPS 航向可能飄移，降低航向權重
	headingWeight := 0.45
	if gps.Speed < 1.5 {
		headingWeight = 0.08
	}

	for _, t := range tiles {
		for i := range t.Ways {
			w := &t.Ways[i]
			if len(w.Nodes) < 2 || !w.BBox.Contains(gps.Latitude, gps.Longitude, BBoxMarginDeg) {
				continue
			}

			// 尋找此 Way 上最近的線段
			for s := 0; s < len(w.Nodes)-1; s++ {
				n1 := w.Nodes[s]
				n2 := w.Nodes[s+1]
				distM, segT, _ := geo.ProjectPointToSegmentM(gps.Latitude, gps.Longitude, n1.Lat, n1.Lon, n2.Lat, n2.Lon)
				if distM > MaxMatchDistM {
					continue
				}

				segBearing := geo.BearingDeg(n1.Lat, n1.Lon, n2.Lat, n2.Lon)
				diffFwd := geo.AngleDiffDeg(float64(gps.BearingDeg), segBearing)
				diffBwd := geo.AngleDiffDeg(float64(gps.BearingDeg), math.Mod(segBearing+180.0, 360.0))

				var forward bool
				var headingDiff float64
				switch w.Oneway {
				case 1:
					// 正向單行道
					forward = true
					headingDiff = diffFwd
				case -1:
					// 逆向單行道
					forward = false
					headingDiff = diffBwd
				default:
					// 雙向道路：取夾角較小之方向
					if diffFwd <= diffBwd {
						forward = true
						headingDiff = diffFwd
					} else {
						forward = false
						headingDiff = diffBwd
					}
				}

				// 正常行駛時濾除航向明顯相反的路段（如對向車道或垂直交叉路口）
				if gps.Speed >= 2.0 && headingDiff > MaxHeadingDiffDeg {
					continue
				}

				// 綜合評分：橫向距離 + 航向誤差 - 連續路段遲滯加分（避免高架/平面跳動）
				score := distM + headingWeight*headingDiff
				if w.ID == e.lastWayID {
					score -= 6.0
				}

				if score < best.Score {
					best = MatchResult{
						Matched:      true,
						Tile:         t,
						Way:          w,
						SegIndex:     s,
						SegT:         segT,
						Forward:      forward,
						LateralDistM: distM,
						HeadingDiff:  headingDiff,
						Score:        score,
					}
				}
			}
		}
	}

	if best.Matched {
		e.lastWayID = best.Way.ID
	}
	return best, tiles
}
