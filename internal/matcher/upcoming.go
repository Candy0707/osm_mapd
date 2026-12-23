// Package matcher — 前方路網展開引擎：沿行進方向展開前方 1200m 路段（並向後追溯 20m 供曲率弦長計算），
// 計算下一個速限、曲率（後 10m～前 100m 最大曲率與距離）與過彎建議車速、
// 前方紅綠燈、停止牌、測速照相（字串類型）、即時路況事件、獨立 CMS 看板與獨立 VD 車流。
// Author: Candy
package matcher

import (
	"math"
	"strings"

	"github.com/Candy0707/osm_mapd/internal/geo"
	"github.com/Candy0707/osm_mapd/internal/tile"
	"github.com/Candy0707/osm_mapd/internal/types"
)

// pathSample 表示展開路徑上的單一幾何取樣點，供紅綠燈/測速/路況/CMS/VD 對齊用。
type pathSample struct {
	lat       float64
	lon       float64
	distM     float64 // 負值表示車身後方距離，正值表示前方距離
	bearing   float64
	curvature float32
	nodeID    int64
	wayID     int64
}

// Evaluate 執行完整單幀評估（相容舊呼叫端，僅傳入路況事件列表）。
func (e *Engine) Evaluate(gps types.GPSLocationIns, incidents []types.TrafficIncident) types.LiveMapDataSP {
	return e.EvaluateWithTraffic(gps, types.TrafficSnapshot{Incidents: incidents})
}

// EvaluateWithTraffic 執行完整單幀評估，整合即時路況事件、獨立 CMS 看板與獨立 VD 車流，輸出 LiveMapDataSP。
func (e *Engine) EvaluateWithTraffic(gps types.GPSLocationIns, snap types.TrafficSnapshot) types.LiveMapDataSP {
	out := types.LiveMapDataSP{
		LastGPSLatitude:           gps.Latitude,
		LastGPSLongitude:          gps.Longitude,
		LastGPSSpeed:              gps.Speed,
		LastGPSBearingDeg:         gps.BearingDeg,
		LastGPSAccuracy:           gps.HorizontalAccuracy,
		LastGPSBearingAccuracyDeg: gps.BearingAccuracyDeg,
		DataType:                  1, // 1=offline
	}
	if len(snap.Incidents) > 0 || len(snap.CMS) > 0 || len(snap.VD) > 0 {
		out.DataType = 2 // 2=online (含即時路況 / CMS / VD)
	}

	match, tiles := e.Match(gps)
	if !match.Matched {
		return out
	}

	// 1. 填入當前道路基本資訊（路名、編號、當前速限、重疊狀態與 DTM 高度觀測值）
	out.RoadName = match.Way.Name
	out.Ref = match.Way.Ref
	out.MapMatchAmbiguous = match.Ambiguous
	out.StackedRoads = uint8(match.Stacked)
	out.AdjacentRoads = uint8(match.Adjacent)
	if h, ok := e.height.heightAbove(gps, match); ok {
		out.HeightAboveGnd = float32(h)
		out.HeightValid = true
	}
	if match.Way.MaxSpeedMPS > 0 {
		out.SpeedLimitValid = true
		out.SpeedLimit = match.Way.MaxSpeedMPS
	}

	// 2. 沿著匹配道路與相連的後續路段往前方展開至 lookaheadDistM (1200m)，並向後追溯 20m 供後 10m 曲率計算
	backSamples := e.traceBackwardPath(match, tiles, curvBackTraceM)
	samples := e.traceUpcomingPath(match, tiles, &out)

	// 3. 計算道路幾何與曲率陣列 roadPath（-10..200m 每 10m 一格共 22 格，車體座標系）
	e.computeRoadPath(backSamples, samples, gps.Speed, &out)

	// 4. 檢查前方紅綠燈與停止牌（比對節點 ID 與線段投影鄰近座標）
	e.findUpcomingNodeFeatures(samples, tiles, &out)

	// 5. 檢查前方測速照相（綁定道路 + 線段投影 + 行進方向過濾，輸出中文字串類型）
	cameras := e.loader.GetSurroundingCameras(gps.Latitude, gps.Longitude)
	e.findUpcomingSpeedCamera(samples, cameras, tiles, &out)

	// 6. 檢查前方即時路況事件（支援座標投影與 1min_incident 無座標之道路編號+方向比對）
	if len(snap.Incidents) > 0 {
		e.findUpcomingTrafficIncident(samples, snap.Incidents, match.Way, float64(gps.BearingDeg), &out)
	}

	// 7. 檢查前方獨立 CMS 資訊可變標誌（含 RoadDirection 方向過濾）
	if len(snap.CMS) > 0 {
		e.findUpcomingCMS(samples, snap.CMS, match.Way, &out)
	}

	// 8. 檢查前方獨立 VD 車流偵測器（含 Bearing/BiDirectional 方向過濾，全系統統一輸出 vdAhead.speedMps）
	if len(snap.VD) > 0 {
		e.findUpcomingVD(samples, snap.VD, match.Way, &out)
	}

	return out
}

// traceBackwardPath 從目前投影點沿反方向追溯最多 backDistM 公尺（含最多 2 段上游接續道路），
// 回傳依 distM 遞增（由負至接近 0）排列的後方路徑點，使 -10m～0m 處也能計算完整 ±10m 弦長曲率。
func (e *Engine) traceBackwardPath(match MatchResult, tiles []*tile.RoadTile, backDistM float64) []pathSample {
	curWay := match.Way
	if len(curWay.Nodes) < 2 {
		return nil
	}
	visited := map[int64]bool{curWay.ID: true}

	nA := curWay.Nodes[match.SegIndex]
	nB := curWay.Nodes[match.SegIndex+1]
	prevLat := nA.Lat + match.SegT*(nB.Lat-nA.Lat)
	prevLon := nA.Lon + match.SegT*(nB.Lon-nA.Lon)

	// 反方向步進：若車身正向行駛則往 SegIndex 遞減；逆向行駛則往 SegIndex+1 遞增
	var nextIdx, step int
	if match.Forward {
		nextIdx = match.SegIndex
		step = -1
	} else {
		nextIdx = match.SegIndex + 1
		step = 1
	}

	rev := make([]pathSample, 0, 12)
	cumBack := 0.0
	var backBearing float64
	if nextIdx >= 0 && nextIdx < len(curWay.Nodes) {
		backBearing = geo.BearingDeg(prevLat, prevLon, curWay.Nodes[nextIdx].Lat, curWay.Nodes[nextIdx].Lon)
	}

	for hop := 0; hop < 3 && cumBack < backDistM; hop++ {
		for idx := nextIdx; idx >= 0 && idx < len(curWay.Nodes); idx += step {
			nd := curWay.Nodes[idx]
			d := geo.HaversineDistanceM(prevLat, prevLon, nd.Lat, nd.Lon)
			if d > 0.2 {
				backBearing = geo.BearingDeg(prevLat, prevLon, nd.Lat, nd.Lon)
				cumBack += d
				rev = append(rev, pathSample{
					lat:    nd.Lat,
					lon:    nd.Lon,
					distM:  -cumBack,
					nodeID: nd.ID,
					wayID:  curWay.ID,
				})
				prevLat, prevLon = nd.Lat, nd.Lon
			}
			if cumBack >= backDistM {
				break
			}
		}
		if cumBack >= backDistM {
			break
		}
		// 尋找上游相連道路（往反方向延伸，不限制單行道正向）
		var endNode types.Node
		if step < 0 {
			endNode = curWay.Nodes[0]
		} else {
			endNode = curWay.Nodes[len(curWay.Nodes)-1]
		}
		prevWay, prevStep, joinIdx := findPrevConnectedWay(endNode.ID, backBearing, curWay, visited, tiles)
		if prevWay == nil {
			break
		}
		visited[prevWay.ID] = true
		curWay = prevWay
		step = prevStep
		nextIdx = joinIdx + step
	}

	// 反轉為 distM 由小到大（例如 -22m -> -10m -> -3m）
	for i, j := 0, len(rev)-1; i < j; i, j = i+1, j-1 {
		rev[i], rev[j] = rev[j], rev[i]
	}
	return rev
}

// findPrevConnectedWay 往車身反方向尋找上游相連道路（僅用於後方 20m 幾何曲率追溯）。
func findPrevConnectedWay(
	endNodeID int64,
	backBearing float64,
	curWay *types.Way,
	visited map[int64]bool,
	tiles []*tile.RoadTile,
) (*types.Way, int, int) {
	if endNodeID == 0 {
		return nil, 0, 0
	}
	var bestWay *types.Way
	bestStep := 0
	bestIdx := 0
	bestPenalty := math.MaxFloat64

	for _, t := range tiles {
		for _, cw := range t.NodeToWays[endNodeID] {
			if visited[cw.ID] || len(cw.Nodes) < 2 {
				continue
			}
			for idx, nd := range cw.Nodes {
				if nd.ID != endNodeID {
					continue
				}
				// 往 idx+1 反推（代表車輛原本是從 idx+1 -> idx 開進來的）
				if idx+1 < len(cw.Nodes) && cw.Oneway != 1 {
					outBrng := geo.BearingDeg(nd.Lat, nd.Lon, cw.Nodes[idx+1].Lat, cw.Nodes[idx+1].Lon)
					turnAngle := geo.AngleDiffDeg(backBearing, outBrng)
					if turnAngle < 75.0 {
						p := turnAngle
						if cw.Name != "" && cw.Name == curWay.Name {
							p -= 20.0
						}
						if p < bestPenalty {
							bestPenalty = p
							bestWay = cw
							bestStep = 1
							bestIdx = idx
						}
					}
				}
				// 往 idx-1 反推（代表車輛原本是從 idx-1 -> idx 開進來的）
				if idx-1 >= 0 && cw.Oneway != -1 {
					outBrng := geo.BearingDeg(nd.Lat, nd.Lon, cw.Nodes[idx-1].Lat, cw.Nodes[idx-1].Lon)
					turnAngle := geo.AngleDiffDeg(backBearing, outBrng)
					if turnAngle < 75.0 {
						p := turnAngle
						if cw.Name != "" && cw.Name == curWay.Name {
							p -= 20.0
						}
						if p < bestPenalty {
							bestPenalty = p
							bestWay = cw
							bestStep = -1
							bestIdx = idx
						}
					}
				}
			}
		}
	}
	return bestWay, bestStep, bestIdx
}

// traceUpcomingPath 沿當前 Way 並串接後續相連 Way 展開前方路徑，同時尋找「下一個速限」。
func (e *Engine) traceUpcomingPath(match MatchResult, tiles []*tile.RoadTile, out *types.LiveMapDataSP) []pathSample {
	samples := make([]pathSample, 0, 64)
	visitedWays := map[int64]bool{match.Way.ID: true}

	curWay := match.Way
	forward := match.Forward
	cumDist := 0.0

	// 計算目前投影點在當前線段的起點座標
	nA := curWay.Nodes[match.SegIndex]
	nB := curWay.Nodes[match.SegIndex+1]
	projLat := nA.Lat + match.SegT*(nB.Lat-nA.Lat)
	projLon := nA.Lon + match.SegT*(nB.Lon-nA.Lon)

	// 決定當前線段的下一個節點索引
	var nextIdx int
	var step int
	if forward {
		nextIdx = match.SegIndex + 1
		step = 1
	} else {
		nextIdx = match.SegIndex
		step = -1
	}

	prevLat, prevLon := projLat, projLon
	segBearing := geo.BearingDeg(prevLat, prevLon, curWay.Nodes[nextIdx].Lat, curWay.Nodes[nextIdx].Lon)

	// 起始樣本（距離 = 0m）
	startCurv := curWay.Nodes[nextIdx].Curvature
	if !forward {
		startCurv = -startCurv
	}
	samples = append(samples, pathSample{
		lat:       projLat,
		lon:       projLon,
		distM:     0,
		bearing:   segBearing,
		curvature: startCurv,
		nodeID:    0,
		wayID:     curWay.ID,
	})

	// 最多串接 12 段連續 Way，避免極端碎路段無限迴圈
	for hop := 0; hop < 12 && cumDist < e.lookaheadDistM; hop++ {
		for idx := nextIdx; idx >= 0 && idx < len(curWay.Nodes); idx += step {
			nd := curWay.Nodes[idx]
			d := geo.HaversineDistanceM(prevLat, prevLon, nd.Lat, nd.Lon)
			if d > 0.2 {
				segBearing = geo.BearingDeg(prevLat, prevLon, nd.Lat, nd.Lon)
				cumDist += d
			}
			curv := nd.Curvature
			if !forward {
				curv = -curv
			}
			samples = append(samples, pathSample{
				lat:       nd.Lat,
				lon:       nd.Lon,
				distM:     cumDist,
				bearing:   segBearing,
				curvature: curv,
				nodeID:    nd.ID,
				wayID:     curWay.ID,
			})
			prevLat, prevLon = nd.Lat, nd.Lon
			if cumDist >= e.lookaheadDistM {
				break
			}
		}

		if cumDist >= e.lookaheadDistM {
			break
		}

		// 抵達當前 Way 端點，透過共用 NodeID 尋找最平滑的下一條接續道路及其交會節點索引
		endNode := curWay.Nodes[len(curWay.Nodes)-1]
		if !forward {
			endNode = curWay.Nodes[0]
		}
		nextWay, nextFwd, joinIdx := findNextConnectedWay(endNode.ID, segBearing, curWay, visitedWays, tiles)
		if nextWay == nil {
			break
		}
		visitedWays[nextWay.ID] = true

		// 檢查是否出現「下一個速限」變化
		if !out.SpeedLimitAheadValid && nextWay.MaxSpeedMPS > 0 &&
			(!out.SpeedLimitValid || math.Abs(float64(nextWay.MaxSpeedMPS-out.SpeedLimit)) > 0.5) {
			out.SpeedLimitAheadValid = true
			out.SpeedLimitAhead = nextWay.MaxSpeedMPS
			out.SpeedLimitAheadDistance = float32(cumDist)
		}

		// 從交會節點 joinIdx 往行進方向繼續展開（修正 T 字路口從中間節點接續時跳回起點倒退的問題）
		curWay = nextWay
		forward = nextFwd
		if forward {
			step = 1
		} else {
			step = -1
		}
		nextIdx = joinIdx + step
	}

	return samples
}

// findNextConnectedWay 在所有已載入圖磚中尋找與 endNodeID 相連、方向最直且符合單行道規則的下一段路，
// 並同時回傳交會節點在該路上的索引 bestIdx，避免 T 字路口展開時倒退回端點。
func findNextConnectedWay(
	endNodeID int64,
	inBearing float64,
	curWay *types.Way,
	visited map[int64]bool,
	tiles []*tile.RoadTile,
) (*types.Way, bool, int) {
	if endNodeID == 0 {
		return nil, true, 0
	}
	var bestWay *types.Way
	bestFwd := true
	bestIdx := 0
	bestPenalty := math.MaxFloat64

	for _, t := range tiles {
		cands := t.NodeToWays[endNodeID]
		for _, cw := range cands {
			if visited[cw.ID] || len(cw.Nodes) < 2 {
				continue
			}
			for idx, nd := range cw.Nodes {
				if nd.ID != endNodeID {
					continue
				}
				// 嘗試往正向 (idx -> idx+1)
				if idx+1 < len(cw.Nodes) && cw.Oneway != -1 {
					outBrng := geo.BearingDeg(nd.Lat, nd.Lon, cw.Nodes[idx+1].Lat, cw.Nodes[idx+1].Lon)
					turnAngle := geo.AngleDiffDeg(inBearing, outBrng)
					if turnAngle < 75.0 {
						p := turnAngle
						if cw.Name != "" && cw.Name == curWay.Name {
							p -= 20.0
						}
						if cw.Highway == curWay.Highway {
							p -= 10.0
						}
						if p < bestPenalty {
							bestPenalty = p
							bestWay = cw
							bestFwd = true
							bestIdx = idx
						}
					}
				}
				// 嘗試往逆向 (idx -> idx-1)
				if idx-1 >= 0 && cw.Oneway != 1 {
					outBrng := geo.BearingDeg(nd.Lat, nd.Lon, cw.Nodes[idx-1].Lat, cw.Nodes[idx-1].Lon)
					turnAngle := geo.AngleDiffDeg(inBearing, outBrng)
					if turnAngle < 75.0 {
						p := turnAngle
						if cw.Name != "" && cw.Name == curWay.Name {
							p -= 20.0
						}
						if cw.Highway == curWay.Highway {
							p -= 10.0
						}
						if p < bestPenalty {
							bestPenalty = p
							bestWay = cw
							bestFwd = false
							bestIdx = idx
						}
					}
				}
			}
		}
	}
	return bestWay, bestFwd, bestIdx
}

// 曲率重取樣與最大曲率視窗參數：
// 沿路徑每 1m 線性內插取點，以前後各 10m（總跨距 20m）的三點計算有號 Menger 曲率；
// 最大曲率視窗放寬為「後 10m ～ 前 100m」（[-10m, +100m]），並同步輸出最大曲率值與對應距離。
const (
	curvResampleM     = 1.0
	curvChordMinM     = 20.0 // 低速半弦長下限（±20m）
	curvChordMaxM     = 40.0 // 高速半弦長上限（±40m）
	curvChordTimeSec  = 1.0  // 動態半弦長係數：clamp(speed * 1.0, 20, 40)
	curvBackTraceM    = 65.0 // 後方追溯距離：10m(-10m格) + 10m(平滑半寬) + 40m(最大半弦長) + 5m(緩衝)
	curvSmoothHalfM   = 10   // 移動平均半寬（總視窗 21 個 1m 樣本 = ±10m，消除相位跳動與單點折角）
	roadPathStartM    = -10.0
	roadPathStepM     = 10.0
	roadPathNumPoints = 22 // -10m, 0m, 10m, ..., 200m
)

// dynamicChordM 依車速計算動態半弦長：clamp(speed * 1.0, 20, 40) m。
func dynamicChordM(speedMPS float64) float64 {
	c := speedMPS * curvChordTimeSec
	if c < curvChordMinM {
		return curvChordMinM
	}
	if c > curvChordMaxM {
		return curvChordMaxM
	}
	return c
}

type curvPoint struct {
	distM float64
	k     float64
}

// resampledCurvature 合併後方與前方路徑點，每 curvResampleM 公尺線性內插，並以前後各 chordM 公尺計算有號 Menger 曲率。
func resampledCurvature(backSamples, fwdSamples []pathSample, chordM float64) []curvPoint {
	merged := make([]pathSample, 0, len(backSamples)+len(fwdSamples))
	merged = append(merged, backSamples...)
	merged = append(merged, fwdSamples...)
	if len(merged) < 2 {
		return nil
	}

	minDist := merged[0].distM
	if minDist < -curvBackTraceM {
		minDist = -curvBackTraceM
	}
	maxDist := merged[len(merged)-1].distM
	if maxDist > 550.0 {
		maxDist = 550.0
	}
	// 對齊整數公尺刻度，確保 distM == 0 落在精確取樣點上
	startM := math.Ceil(minDist)
	endM := math.Floor(maxDist)
	n := int((endM-startM)/curvResampleM) + 1
	if n < 3 {
		return nil
	}

	lat := make([]float64, n)
	lon := make([]float64, n)
	j := 0
	for i := 0; i < n; i++ {
		d := startM + float64(i)*curvResampleM
		for j < len(merged)-2 && merged[j+1].distM < d {
			j++
		}
		a, b := merged[j], merged[j+1]
		t := 0.0
		if b.distM > a.distM {
			t = (d - a.distM) / (b.distM - a.distM)
		}
		if t < 0 {
			t = 0
		} else if t > 1 {
			t = 1
		}
		lat[i] = a.lat + (b.lat-a.lat)*t
		lon[i] = a.lon + (b.lon-a.lon)*t
	}

	h := int(math.Round(chordM / curvResampleM))
	if h < 1 {
		h = int(curvChordMinM / curvResampleM)
	}
	rawK := make([]float64, n)
	for i := h; i < n-h; i++ {
		rawK[i] = float64(geo.SignedMengerCurvature(lat[i-h], lon[i-h], lat[i], lon[i], lat[i+h], lon[i+h]))
	}

	// 對 1m 曲率陣列執行 ±curvSmoothHalfM（21m 視窗）移動平均平滑，抑制 OSM 折線單點突波並消除 10m 格線相位誤差
	out := make([]curvPoint, n)
	for i := 0; i < n; i++ {
		lo := i - curvSmoothHalfM
		if lo < 0 {
			lo = 0
		}
		hi := i + curvSmoothHalfM
		if hi >= n {
			hi = n - 1
		}
		sum := 0.0
		for m := lo; m <= hi; m++ {
			sum += rawK[m]
		}
		out[i] = curvPoint{distM: startM + float64(i)*curvResampleM, k: sum / float64(hi-lo+1)}
	}
	return out
}

// interpCurvatureAt 在已按 distM 排序的 1m 重取樣曲率點中，線性內插距離 d 處的有號曲率。
func interpCurvatureAt(cps []curvPoint, d float64) float64 {
	n := len(cps)
	if n == 0 || d < cps[0].distM || d > cps[n-1].distM {
		return 0.0
	}
	// cps 為每 1m 均勻間距，可直接 O(1) 索引定位
	f := (d - cps[0].distM) / curvResampleM
	i := int(math.Floor(f))
	if i < 0 {
		return cps[0].k
	}
	if i >= n-1 {
		return cps[n-1].k
	}
	t := f - float64(i)
	return cps[i].k + (cps[i+1].k-cps[i].k)*t
}

// interpLatLonAt 在已按 distM 排序的展開路徑樣本中，線性內插指定弧長距離 d 處的經緯度。
func interpLatLonAt(samples []pathSample, d float64) (float64, float64, bool) {
	n := len(samples)
	if n == 0 || d < samples[0].distM || d > samples[n-1].distM {
		return 0, 0, false
	}
	if d == samples[0].distM {
		return samples[0].lat, samples[0].lon, true
	}
	for j := 0; j < n-1; j++ {
		a, b := samples[j], samples[j+1]
		if d <= b.distM {
			t := 0.0
			if b.distM > a.distM {
				t = (d - a.distM) / (b.distM - a.distM)
			}
			return a.lat + (b.lat-a.lat)*t, a.lon + (b.lon-a.lon)*t, true
		}
	}
	return samples[n-1].lat, samples[n-1].lon, true
}

// computeRoadPath 計算 -10..200m 每 10m 一格（共 22 格）之車體座標系道路幾何與曲率陣列：
//   - x: 車體縱向位置 (m，車頭為正)
//   - y: 車體橫向位置 (m，左正右負，與 modelV2.position 同座標系)
//   - c: 有號曲率 (1/m，左正右負；c[0] 即當前曲率)
//   - t: 預估到達時間 (s)；靜止／極低速 (< 0.5 m/s) 時沿用當前速限換算（無速限則預設 10 m/s）
func (e *Engine) computeRoadPath(backSamples, fwdSamples []pathSample, speedMPS float32, out *types.LiveMapDataSP) {
	if len(fwdSamples) < 2 {
		return
	}
	chordM := dynamicChordM(float64(speedMPS))
	cps := resampledCurvature(backSamples, fwdSamples, chordM)

	v := float64(speedMPS)
	if v < 0.5 {
		// 靜止或極低速時沿用當前道路速限（或預設 10 m/s）換算時間 t，避免除以零或時間塌縮
		if out.SpeedLimitValid && out.SpeedLimit > 0.5 {
			v = float64(out.SpeedLimit)
		} else {
			v = 10.0
		}
	}

	// 合併後方追溯點與前方展開點，使 s = -10m 可直接內插並維持索引與 [-10, 0, 10, ..., 200] 嚴格對齊
	merged := make([]pathSample, 0, len(backSamples)+len(fwdSamples))
	merged = append(merged, backSamples...)
	merged = append(merged, fwdSamples...)

	originLat := fwdSamples[0].lat
	originLon := fwdSamples[0].lon
	headRad := fwdSamples[0].bearing * math.Pi / 180.0
	sinH := math.Sin(headRad)
	cosH := math.Cos(headRad)
	cosLat := math.Cos(originLat * math.Pi / 180.0)
	const metersPerDeg = 111320.0

	xs := make([]float32, 0, roadPathNumPoints)
	ys := make([]float32, 0, roadPathNumPoints)
	cs := make([]float32, 0, roadPathNumPoints)
	ts := make([]float32, 0, roadPathNumPoints)

	for i := 0; i < roadPathNumPoints; i++ {
		s := roadPathStartM + float64(i)*roadPathStepM
		lat, lon, ok := interpLatLonAt(merged, s)
		if !ok {
			if s < 0 {
				// 後方追溯不足 10m 時夾限至最早點，確保索引 0 仍固定對應 -10m、索引 1 對應 0m
				lat, lon = merged[0].lat, merged[0].lon
			} else {
				break
			}
		}
		northM := (lat - originLat) * metersPerDeg
		eastM := (lon - originLon) * metersPerDeg * cosLat

		// 旋轉至車體座標系：x 前正、y 右正（同 openpilot modelV2.position）
		x := eastM*sinH + northM*cosH
		y := eastM*cosH - northM*sinH


		k := 0.0
		if len(cps) > 0 {
			k = interpCurvatureAt(cps, s)
		}

		xs = append(xs, float32(x))
		ys = append(ys, float32(y))
		cs = append(cs, float32(k))
		ts = append(ts, float32(s/v))
	}

	if len(xs) > 0 {
		out.RoadPath = types.RoadPath{
			Valid: true,
			X:     xs,
			Y:     ys,
			C:     cs,
			T:     ts,
		}
	}
}

// findUpcomingNodeFeatures 在展開路徑上偵測前方最近的紅綠燈與停止牌。
func (e *Engine) findUpcomingNodeFeatures(samples []pathSample, tiles []*tile.RoadTile, out *types.LiveMapDataSP) {
	for _, s := range samples {
		if s.distM < 3.0 || s.nodeID == 0 {
			continue
		}
		for _, t := range tiles {
			if feat, ok := t.FeatureMap[s.nodeID]; ok {
				if feat.Kind == types.FeatureTrafficSignal && !out.TrafficLightAheadValid {
					out.TrafficLightAheadValid = true
					out.TrafficLightAheadDistance = float32(s.distM)
				} else if feat.Kind == types.FeatureStopSign && !out.StopSignAheadValid {
					out.StopSignAheadValid = true
					out.StopSignAheadDistance = float32(s.distM)
				}
			}
		}
		if out.TrafficLightAheadValid && out.StopSignAheadValid {
			return
		}
	}

	if len(samples) < 2 {
		return
	}

	bestTLDist := math.MaxFloat64
	bestStopDist := math.MaxFloat64

	for _, t := range tiles {
		for _, feat := range t.Features {
			if feat.Kind == types.FeatureTrafficSignal && out.TrafficLightAheadValid {
				continue
			}
			if feat.Kind == types.FeatureStopSign && out.StopSignAheadValid {
				continue
			}
			for j := 1; j < len(samples); j++ {
				sA := samples[j-1]
				sB := samples[j]
				if sA.distM > 600.0 {
					break
				}
				latDist, segT, segLen := geo.ProjectPointToSegmentM(feat.Lat, feat.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
				if latDist > 15.0 {
					continue
				}
				alongDist := sA.distM + segT*segLen
				if alongDist < 3.0 || alongDist > 600.0 {
					continue
				}
				if feat.Kind == types.FeatureTrafficSignal && alongDist < bestTLDist {
					bestTLDist = alongDist
				} else if feat.Kind == types.FeatureStopSign && alongDist < bestStopDist {
					bestStopDist = alongDist
				}
			}
		}
	}

	if !out.TrafficLightAheadValid && bestTLDist < math.MaxFloat64 {
		out.TrafficLightAheadValid = true
		out.TrafficLightAheadDistance = float32(bestTLDist)
	}
	if !out.StopSignAheadValid && bestStopDist < math.MaxFloat64 {
		out.StopSignAheadValid = true
		out.StopSignAheadDistance = float32(bestStopDist)
	}
}

// camBinding 記錄測速照相吸附到的 OSM Way ID（首次遇到時計算並快取）。
type camBinding struct {
	wayID int64
	ok    bool
}

const camBindRadiusM = 40.0

// isUpperRoad 優先依道路高度層（Layer/Bridge）判斷是否為高架／國道／快速道路，
// 並以道路等級與路名作為舊版 JSON 圖磚之備援。
func isUpperRoad(w *types.Way) bool {
	if w.Level() > 0 {
		return true
	}
	if w.Highway == "motorway" || w.Highway == "motorway_link" || w.Highway == "trunk" || w.Highway == "trunk_link" {
		return true
	}
	return strings.Contains(w.Name, "高架") || strings.Contains(w.Name, "國道") || strings.Contains(w.Name, "快速")
}

// bindCamera 將測速照相點吸附至 40m 內最合適的道路（綜合橫向距離、方向相容性與高架／平面地址提示），
// 避免行駛於高架道路時誤報下方平面道路的測速點。
func bindCamera(cam *types.SpeedCamera, tiles []*tile.RoadTile) camBinding {
	hint := cam.RoadHint
	wantUpper := strings.Contains(hint, "國道") || strings.Contains(hint, "橋上") || strings.Contains(hint, "快速") ||
		(strings.Contains(hint, "高架") && !strings.Contains(hint, "高架下") && !strings.Contains(hint, "高架橋下"))
	wantGround := strings.Contains(hint, "高架下") || strings.Contains(hint, "高架橋下") || strings.Contains(hint, "平面") ||
		strings.Contains(hint, "地下道")

	bestScore := math.MaxFloat64
	var best camBinding

	for _, t := range tiles {
		for i := range t.Ways {
			w := &t.Ways[i]
			if len(w.Nodes) < 2 || !w.BBox.Contains(cam.Lat, cam.Lon, 0.0005) {
				continue
			}
			for s := 0; s < len(w.Nodes)-1; s++ {
				a, b := w.Nodes[s], w.Nodes[s+1]
				d, _, _ := geo.ProjectPointToSegmentM(cam.Lat, cam.Lon, a.Lat, a.Lon, b.Lat, b.Lon)
				if d > camBindRadiusM {
					continue
				}
				score := d
				if cam.BearingDeg >= 0 {
					sb := geo.BearingDeg(a.Lat, a.Lon, b.Lat, b.Lon)
					var dev float64
					switch w.Oneway {
					case 1:
						dev = geo.AngleDiffDeg(sb, float64(cam.BearingDeg))
					case -1:
						dev = geo.AngleDiffDeg(math.Mod(sb+180.0, 360.0), float64(cam.BearingDeg))
					default:
						dev = math.Min(
							geo.AngleDiffDeg(sb, float64(cam.BearingDeg)),
							geo.AngleDiffDeg(math.Mod(sb+180.0, 360.0), float64(cam.BearingDeg)),
						)
					}
					if dev > 90.0 {
						score += 60.0
					} else if dev > 60.0 {
						score += 15.0
					}
				}
				upper := isUpperRoad(w)
				if wantUpper && !upper {
					score += 20.0
				}
				if wantGround && upper {
					score += 40.0
				}
				if w.Name != "" && strings.Contains(hint, w.Name) {
					score -= 10.0
				}
				if score < bestScore {
					bestScore = score
					best = camBinding{wayID: w.ID, ok: true}
				}
			}
		}
	}
	return best
}

// findUpcomingSpeedCamera 在展開路徑前方 1000m 內比對最近、方向相符且「綁定道路位於展開路徑上」的測速照相點。
func (e *Engine) findUpcomingSpeedCamera(samples []pathSample, cameras []types.SpeedCamera, tiles []*tile.RoadTile, out *types.LiveMapDataSP) {
	if len(samples) < 2 {
		return
	}
	if e.camBind == nil {
		e.camBind = make(map[string]camBinding)
	}

	onPath := make(map[int64]bool, 8)
	for _, s := range samples {
		if s.distM <= 1000.0 && s.wayID != 0 {
			onPath[s.wayID] = true
		}
	}

	bestDist := math.MaxFloat64
	var bestCam *types.SpeedCamera

	for i := range cameras {
		cam := &cameras[i]
		bd, ok := e.camBind[cam.ID]
		if !ok {
			bd = bindCamera(cam, tiles)
			if bd.ok {
				e.camBind[cam.ID] = bd
			}
		}
		if !bd.ok || !onPath[bd.wayID] {
			continue
		}

		for j := 1; j < len(samples); j++ {
			sA := samples[j-1]
			sB := samples[j]
			if sA.distM > 1000.0 || sA.distM >= bestDist {
				break
			}
			if sA.wayID != bd.wayID && sB.wayID != bd.wayID {
				continue
			}
			latDist, segT, segLen := geo.ProjectPointToSegmentM(cam.Lat, cam.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			if latDist > 28.0 {
				continue
			}
			alongDist := sA.distM + segT*segLen
			if alongDist < 5.0 || alongDist > 1000.0 || alongDist >= bestDist {
				continue
			}
			segBearing := geo.BearingDeg(sA.lat, sA.lon, sB.lat, sB.lon)
			if cam.BearingDeg >= 0 && geo.AngleDiffDeg(segBearing, float64(cam.BearingDeg)) > 65.0 {
				continue
			}
			bestDist = alongDist
			bestCam = cam
		}
	}

	if bestCam != nil {
		out.SpeedCameraAheadValid = true
		out.SpeedCameraAheadDistance = float32(bestDist)
		out.SpeedCameraAheadSpeedLimit = bestCam.SpeedLimitMPS
		out.SpeedCameraAheadType = bestCam.Type.String()
	}
}

// cardinalToBearing 將 MOTC 2.0 方位碼（N/NE/E/SE/S/SW/W/NW 或中文 北/東/南/西）轉為航向角（度）。
func cardinalToBearing(dir string) (float64, bool) {
	d := strings.ToUpper(strings.TrimSpace(dir))
	switch d {
	case "N", "NB", "北", "北向", "北上":
		return 0, true
	case "NE", "東北", "東北向":
		return 45, true
	case "E", "EB", "東", "東向", "東行":
		return 90, true
	case "SE", "東南", "東南向":
		return 135, true
	case "S", "SB", "南", "南向", "南下":
		return 180, true
	case "SW", "西南", "西南向":
		return 225, true
	case "W", "WB", "西", "西向", "西行":
		return 270, true
	case "NW", "西北", "西北向":
		return 315, true
	default:
		return 0, false
	}
}

// matches1968RoadAndDirection 判斷 1min_incident_data_1968.xml 事件的 freewayId/expresswayId/directionId 是否符合目前行駛道路與航向。
func matches1968RoadAndDirection(inc *types.TrafficIncident, curWay *types.Way, headingDeg float64) bool {
	if curWay == nil {
		return false
	}
	// 先檢查方向相容性（1=東, 2=西, 3=南, 4=北, 5=橫向國道, 6=縱向國道）
	switch inc.DirectionID {
	case 1: // 東
		if geo.AngleDiffDeg(headingDeg, 90) > 75 {
			return false
		}
	case 2: // 西
		if geo.AngleDiffDeg(headingDeg, 270) > 75 {
			return false
		}
	case 3: // 南
		if geo.AngleDiffDeg(headingDeg, 180) > 75 {
			return false
		}
	case 4: // 北
		if geo.AngleDiffDeg(headingDeg, 0) > 75 {
			return false
		}
	case 5: // 橫向（東/西）
		if geo.AngleDiffDeg(headingDeg, 90) > 75 && geo.AngleDiffDeg(headingDeg, 270) > 75 {
			return false
		}
	case 6: // 縱向（南/北）
		if geo.AngleDiffDeg(headingDeg, 0) > 75 && geo.AngleDiffDeg(headingDeg, 180) > 75 {
			return false
		}
	}

	ref := strings.ToUpper(strings.TrimSpace(curWay.Ref))
	name := strings.TrimSpace(curWay.Name)
	combined := ref + " " + name

	if inc.FreewayID != "" {
		switch inc.FreewayID {
		case "N1H":
			return strings.Contains(combined, "高架") && (strings.Contains(combined, "國1") || strings.Contains(combined, "國道1") || ref == "1")
		case "N3K":
			return strings.Contains(name, "港西")
		case "N3A":
			return strings.Contains(combined, "3甲") || strings.Contains(combined, "國道3甲") || strings.Contains(combined, "國三甲")
		case "N3N":
			return strings.Contains(name, "南港聯絡道")
		default:
			fw := inc.FreewayID
			return ref == fw || ref == "國"+fw || ref == "國道"+fw ||
				strings.Contains(name, "國道"+fw+"號") || strings.Contains(name, "國道"+fw)
		}
	}
	if inc.ExpresswayID != "" {
		exp := inc.ExpresswayID
		return ref == exp || ref == "台"+exp || ref == "臺"+exp ||
			strings.Contains(name, "台"+exp) || strings.Contains(name, "臺"+exp)
	}
	return false
}

// extractIncidentBearing 從路況事件的 DirectionID、RoadName 或 Description 萃取明確單一方向航向（雙向或不確定回傳 false）。
func extractIncidentBearing(inc *types.TrafficIncident) (float64, bool) {
	switch inc.DirectionID {
	case 1:
		return 90, true
	case 2:
		return 270, true
	case 3:
		return 180, true
	case 4:
		return 0, true
	}
	text := inc.RoadName + " " + inc.Description
	if strings.Contains(text, "雙向") {
		return 0, false
	}
	var matched []float64
	if strings.Contains(text, "北上") || strings.Contains(text, "北向") || strings.Contains(text, "往北") {
		matched = append(matched, 0)
	}
	if strings.Contains(text, "南下") || strings.Contains(text, "南向") || strings.Contains(text, "往南") {
		matched = append(matched, 180)
	}
	if strings.Contains(text, "東向") || strings.Contains(text, "東行") || strings.Contains(text, "往東") {
		matched = append(matched, 90)
	}
	if strings.Contains(text, "西向") || strings.Contains(text, "西行") || strings.Contains(text, "往西") {
		matched = append(matched, 270)
	}
	if len(matched) == 1 {
		return matched[0], true
	}
	return 0, false
}

const (
	trafficMaxLatDistM    = 45.0
	incidentMaxLookaheadM = 1200.0
	cmsVDMaxLookaheadM    = 1500.0
)

// isHighGradeWay 判斷目前行駛道路是否屬於國道、快速道路或其匝道。
func isHighGradeWay(w *types.Way) bool {
	if w == nil {
		return false
	}
	switch w.Highway {
	case "motorway", "motorway_link", "trunk", "trunk_link":
		return true
	default:
		return false
	}
}

// isFreewayOrExpresswayIncident 判斷即時路況事件是否屬於國道／快速公路事件。
func isFreewayOrExpresswayIncident(inc *types.TrafficIncident) bool {
	if inc == nil {
		return false
	}
	if inc.Source == "tw_freeway_1968" || inc.Source == "tw_freeway_1968_1min" {
		return true
	}
	if inc.FreewayID != "" || inc.ExpresswayID != "" {
		return true
	}
	return strings.Contains(inc.RoadName, "國道") ||
		strings.Contains(inc.RoadName, "快速公路") ||
		strings.Contains(inc.RoadName, "快速道路")
}

// allowIncidentOnWay 檢查有座標的路況事件是否允許匹配至目前道路（避免國道事件誤報至平行／橋下平面道路）。
func allowIncidentOnWay(inc *types.TrafficIncident, curWay *types.Way, headingDeg float64) bool {
	if !isFreewayOrExpresswayIncident(inc) {
		return true
	}
	if curWay == nil || !isHighGradeWay(curWay) {
		return false
	}
	// 主線且具備明確國道/快速公路編號時，進一步核對道路編號與方向，避免相鄰國道互相干擾
	if (inc.FreewayID != "" || inc.ExpresswayID != "") &&
		!strings.HasSuffix(curWay.Highway, "_link") {
		return matches1968RoadAndDirection(inc, curWay, headingDeg)
	}
	return true
}

// allowSensorOnWay 檢查 CMS/VD 設備是否允許匹配至目前道路（避免國道設備誤報至平面道路）。
func allowSensorOnWay(roadClass int, roadName string, curWay *types.Way) bool {
	if roadClass == 0 || roadClass == 1 ||
		strings.Contains(roadName, "國道") ||
		strings.Contains(roadName, "快速公路") ||
		strings.Contains(roadName, "快速道路") {
		return curWay != nil && isHighGradeWay(curWay)
	}
	return true
}

// findUpcomingTrafficIncident 比對前方 1200m 內的公開即時路況事件（支援道路等級／編號過濾、45m 橫向投影、對向過濾與 1min_incident 無座標備援）。
func (e *Engine) findUpcomingTrafficIncident(
	samples []pathSample,
	incidents []types.TrafficIncident,
	curWay *types.Way,
	headingDeg float64,
	out *types.LiveMapDataSP,
) {
	if len(samples) < 2 {
		return
	}
	bestDist := math.MaxFloat64
	var bestInc *types.TrafficIncident
	var fallbackRoadInc *types.TrafficIncident

	for i := range incidents {
		inc := &incidents[i]
		// 無經緯度的 1min_incident 事件：以 freewayId/expresswayId + directionId 比對目前道路
		if inc.Lat == 0 && inc.Lon == 0 {
			if fallbackRoadInc == nil && matches1968RoadAndDirection(inc, curWay, headingDeg) {
				fallbackRoadInc = inc
			}
			continue
		}
		if !allowIncidentOnWay(inc, curWay, headingDeg) {
			continue
		}
		dirBrng, hasDir := extractIncidentBearing(inc)

		for j := 1; j < len(samples); j++ {
			sA := samples[j-1]
			sB := samples[j]
			if sA.distM > incidentMaxLookaheadM || sA.distM >= bestDist {
				break
			}
			latDist, segT, segLen := geo.ProjectPointToSegmentM(inc.Lat, inc.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			if latDist > trafficMaxLatDistM {
				continue
			}
			alongDist := sA.distM + segT*segLen
			if alongDist < 0 || alongDist > incidentMaxLookaheadM || alongDist >= bestDist {
				continue
			}
			if hasDir {
				segBrng := geo.BearingDeg(sA.lat, sA.lon, sB.lat, sB.lon)
				if geo.AngleDiffDeg(segBrng, dirBrng) > 75.0 {
					continue
				}
			}
			bestDist = alongDist
			bestInc = inc
		}
	}

	if bestInc != nil {
		out.TrafficIncidentAheadValid = true
		out.TrafficIncidentAheadDistance = float32(bestDist)
		out.TrafficIncidentAheadType = bestInc.Category
		out.TrafficIncidentAheadDescription = bestInc.Description
	} else if fallbackRoadInc != nil {
		out.TrafficIncidentAheadValid = true
		out.TrafficIncidentAheadDistance = 0
		out.TrafficIncidentAheadType = fallbackRoadInc.Category
		out.TrafficIncidentAheadDescription = fallbackRoadInc.Description
	}
}

// findUpcomingCMS 比對前方 1500m 內最近的同向 CMS 資訊可變標誌（含道路等級與 45m 橫向距離過濾），獨立寫入 LiveMapDataSP.CMS* 欄位。
func (e *Engine) findUpcomingCMS(samples []pathSample, cmsList []types.CMSMessage, curWay *types.Way, out *types.LiveMapDataSP) {
	if len(samples) < 2 {
		return
	}
	bestDist := math.MaxFloat64
	var bestCMS *types.CMSMessage

	for i := range cmsList {
		cms := &cmsList[i]
		if cms.Lat == 0 && cms.Lon == 0 {
			continue
		}
		if !allowSensorOnWay(cms.RoadClass, cms.RoadName, curWay) {
			continue
		}
		dirBrng, hasDir := cardinalToBearing(cms.RoadDirection)

		for j := 1; j < len(samples); j++ {
			sA := samples[j-1]
			sB := samples[j]
			if sA.distM > cmsVDMaxLookaheadM || sA.distM >= bestDist {
				break
			}
			latDist, segT, segLen := geo.ProjectPointToSegmentM(cms.Lat, cms.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			if latDist > trafficMaxLatDistM {
				continue
			}
			alongDist := sA.distM + segT*segLen
			if alongDist < 0 || alongDist > cmsVDMaxLookaheadM || alongDist >= bestDist {
				continue
			}
			if hasDir {
				segBrng := geo.BearingDeg(sA.lat, sA.lon, sB.lat, sB.lon)
				if geo.AngleDiffDeg(segBrng, dirBrng) > 75.0 {
					continue
				}
			}
			bestDist = alongDist
			bestCMS = cms
		}
	}

	if bestCMS != nil {
		out.CMSValid = true
		out.CMSDistance = float32(bestDist)
		out.CMSType = bestCMS.TypeLabel
		out.CMSText = bestCMS.Text
	}
}

// findUpcomingVD 比對前方 1500m 內最近的同向 VD 車輛偵測器（優先主線 DetectionType==1，含道路等級與 45m 橫向距離過濾），獨立寫入 LiveMapDataSP.VD* 欄位。
func (e *Engine) findUpcomingVD(samples []pathSample, vdList []types.VDReading, curWay *types.Way, out *types.LiveMapDataSP) {
	if len(samples) < 2 {
		return
	}
	bestScore := math.MaxFloat64
	bestDist := 0.0
	var bestVD *types.VDReading

	for i := range vdList {
		vd := &vdList[i]
		if vd.Lat == 0 && vd.Lon == 0 {
			continue
		}
		if !allowSensorOnWay(vd.RoadClass, vd.RoadName, curWay) {
			continue
		}
		dirBrng, hasDir := cardinalToBearing(vd.Bearing)
		if !hasDir {
			dirBrng, hasDir = cardinalToBearing(vd.RoadDirection)
		}

		for j := 1; j < len(samples); j++ {
			sA := samples[j-1]
			sB := samples[j]
			if sA.distM > cmsVDMaxLookaheadM {
				break
			}
			latDist, segT, segLen := geo.ProjectPointToSegmentM(vd.Lat, vd.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			if latDist > trafficMaxLatDistM {
				continue
			}
			alongDist := sA.distM + segT*segLen
			if alongDist < 0 || alongDist > cmsVDMaxLookaheadM {
				continue
			}
			if !vd.BiDirectional && hasDir {
				segBrng := geo.BearingDeg(sA.lat, sA.lon, sB.lat, sB.lon)
				if geo.AngleDiffDeg(segBrng, dirBrng) > 75.0 {
					continue
				}
			}
			// 優先主線偵測器（DetectionType==1），匝道（2）加距離懲罰避免搶主線車速
			score := alongDist
			if vd.DetectionType == 2 {
				score += 250.0
			}
			if score < bestScore {
				bestScore = score
				bestDist = alongDist
				bestVD = vd
			}
		}
	}

	if bestVD != nil {
		out.VDValid = true
		out.VDDistance = float32(bestDist)
		out.VDSpeedMPS = bestVD.SpeedMPS
		out.VDOccupancy = bestVD.Occupancy
		out.VDRoadClosed = bestVD.RoadClosed
	}
}
