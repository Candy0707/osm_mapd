// Package matcher — 前方路網展開引擎：沿行進方向展開前方 1200m 路段，
// 計算下一個速限、曲率與過彎建議車速、前方紅綠燈、停止牌、測速照相與即時路況。
// Author: Candy
package matcher

import (
	"math"
	"strings"

	"github.com/Candy0707/osm_mapd/internal/geo"
	"github.com/Candy0707/osm_mapd/internal/tile"
	"github.com/Candy0707/osm_mapd/internal/types"
)

// pathSample 表示展開路徑上的單一幾何取樣點，供紅綠燈/測速/路況對齊用。
type pathSample struct {
	lat       float64
	lon       float64
	distM     float64
	bearing   float64
	curvature float32
	nodeID    int64
	wayID     int64
}

// Evaluate 執行完整單幀評估，輸出可直接發佈給 CandyPilot 的 LiveMapDataSP。
func (e *Engine) Evaluate(gps types.GPSLocationIns, incidents []types.TrafficIncident) types.LiveMapDataSP {
	out := types.LiveMapDataSP{
		LastGPSLatitude:           gps.Latitude,
		LastGPSLongitude:          gps.Longitude,
		LastGPSSpeed:              gps.Speed,
		LastGPSBearingDeg:         gps.BearingDeg,
		LastGPSAccuracy:           gps.HorizontalAccuracy,
		LastGPSBearingAccuracyDeg: gps.BearingAccuracyDeg,
		DataType:                  1, // 1=offline
	}
	if len(incidents) > 0 {
		out.DataType = 2 // 2=online (含即時路況)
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

	// 2. 沿著匹配道路與相連的後續路段往前方展開至 lookaheadDistM (1200m)
	samples := e.traceUpcomingPath(match, tiles, &out)

	// 3. 計算當前曲率、前方最大曲率、等距曲率陣列與彎道建議車速
	e.computeCurvatureAndTurnSpeed(samples, &out)

	// 4. 檢查前方紅綠燈與停止牌（比對節點 ID 與線段投影鄰近座標）
	e.findUpcomingNodeFeatures(samples, tiles, &out)

	// 5. 檢查前方測速照相（綁定道路 + 線段投影 + 行進方向過濾）
	cameras := e.loader.GetSurroundingCameras(gps.Latitude, gps.Longitude)
	e.findUpcomingSpeedCamera(samples, cameras, tiles, &out)

	// 6. 檢查前方即時路況事件與路段車速（免金鑰公開來源，線段投影比對）
	if len(incidents) > 0 {
		e.findUpcomingTrafficIncident(samples, incidents, match.Way.Name, &out)
	}

	return out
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
			// 檢查 endNodeID 是否位於 cw 的起點、終點或中間交叉節點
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

// 曲率重取樣參數：沿路徑每 1m 線性內插取點，以前後各 10m（總跨距 20m）的三點計算有號 Menger 曲率。
// 已取消 10m 同號持續性濾波，避免連續 S 彎反折處曲率被歸零。
const (
	curvResampleM = 1.0
	curvChordM    = 10.0
)

type curvPoint struct {
	distM float64
	k     float64
}

// resampledCurvature 沿展開路徑每 curvResampleM 公尺線性內插，並以前後各 curvChordM 公尺計算有號 Menger 曲率。
func resampledCurvature(samples []pathSample) []curvPoint {
	if len(samples) < 2 {
		return nil
	}
	total := samples[len(samples)-1].distM
	// 僅需計算至 550m（涵蓋 500m 曲率剖面與尾端前後弦長）
	if total > 550.0 {
		total = 550.0
	}
	n := int(total/curvResampleM) + 1
	if n < 3 {
		return nil
	}
	lat := make([]float64, n)
	lon := make([]float64, n)
	j := 0
	for i := 0; i < n; i++ {
		d := float64(i) * curvResampleM
		for j < len(samples)-2 && samples[j+1].distM < d {
			j++
		}
		a, b := samples[j], samples[j+1]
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
	h := int(curvChordM / curvResampleM)
	out := make([]curvPoint, n)
	for i := 0; i < n; i++ {
		var k float64
		if i >= h && i < n-h {
			k = float64(geo.SignedMengerCurvature(lat[i-h], lon[i-h], lat[i], lon[i], lat[i+h], lon[i+h]))
		}
		out[i] = curvPoint{distM: float64(i) * curvResampleM, k: k}
	}
	return out
}

// computeCurvatureAndTurnSpeed 生成等距曲率陣列與建議過彎車速（1m 重取樣 + ±10m 弦長，保留 S 彎特徵）。
func (e *Engine) computeCurvatureAndTurnSpeed(samples []pathSample, out *types.LiveMapDataSP) {
	cps := resampledCurvature(samples)
	if len(cps) == 0 {
		return
	}

	h := int(curvChordM / curvResampleM)
	if len(cps) > h {
		out.CurrentCurvature = float32(cps[h].k)
	} else {
		out.CurrentCurvature = samples[0].curvature
	}

	maxAbsK := 0.0
	maxKSigned := 0.0
	maxKDist := 0.0

	// 收集等距曲率剖面（每 25m 一點，最遠 500m），並找出最急彎道
	nextBucket := 0.0
	for _, c := range cps {
		absK := math.Abs(c.k)
		if c.distM <= 500.0 && absK > maxAbsK {
			maxAbsK = absK
			maxKSigned = c.k
			maxKDist = c.distM
		}
		if c.distM >= nextBucket && nextBucket <= 500.0 {
			out.UpcomingCurvatures = append(out.UpcomingCurvatures, float32(c.k))
			out.UpcomingCurvatureDistances = append(out.UpcomingCurvatureDistances, float32(c.distM))
			nextBucket += e.curvatureStepDist
		}
	}

	out.MaxUpcomingCurvature = float32(maxAbsK)
	// 若前方曲率超過顯著彎道門檻（|k| > 0.0025，相當於半徑 < 400m），計算建議過彎車速
	if maxAbsK > 0.0025 {
		capSpeed := float64(40.0) // 144 km/h
		if out.SpeedLimitValid && float64(out.SpeedLimit) < capSpeed {
			capSpeed = float64(out.SpeedLimit)
		}
		turnSpeed := geo.CurveTargetSpeedMPS(maxAbsK, e.targetLatAccel, capSpeed)
		out.TurnSpeedLimitValid = true
		out.TurnSpeedLimit = turnSpeed
		out.TurnSpeedLimitEndDistance = float32(maxKDist)
		if maxKSigned > 0 {
			out.TurnSpeedLimitSign = 1 // 左彎
		} else if maxKSigned < 0 {
			out.TurnSpeedLimitSign = -1 // 右彎
		}
	}
}

// findUpcomingNodeFeatures 在展開路徑上偵測前方最近的紅綠燈與停止牌。
func (e *Engine) findUpcomingNodeFeatures(samples []pathSample, tiles []*tile.RoadTile, out *types.LiveMapDataSP) {
	// 先檢查路徑節點精確 ID 匹配（最準確、O(1) 查詢）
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

	// 次要備援：對於未共用節點 ID 但位於路邊 15m 內的紅綠燈/停止牌，使用線段投影計算精確距離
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
						score += 60.0 // 分隔道路對向車道
					} else if dev > 60.0 {
						score += 15.0 // 交叉道路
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
			// 將測速照相座標投影至對應道路之線段 sA -> sB
			latDist, segT, segLen := geo.ProjectPointToSegmentM(cam.Lat, cam.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			if latDist > 28.0 {
				continue
			}
			alongDist := sA.distM + segT*segLen
			if alongDist < 5.0 || alongDist > 1000.0 || alongDist >= bestDist {
				continue
			}
			// 若測速點具備明確拍攝方向（BearingDeg >= 0），需與該線段行進方向夾角 < 65 度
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
		out.SpeedCameraAheadType = bestCam.Type
	}
}

// findUpcomingTrafficIncident 以線段投影比對前方 1200m 內的公開即時路況事件與路段即時車速。
func (e *Engine) findUpcomingTrafficIncident(
	samples []pathSample,
	incidents []types.TrafficIncident,
	roadName string,
	out *types.LiveMapDataSP,
) {
	if len(samples) < 2 {
		return
	}
	bestDist := math.MaxFloat64
	var bestInc *types.TrafficIncident
	bestVDDist := math.MaxFloat64
	var bestVDSpeed float32

	for i := range incidents {
		inc := &incidents[i]
		if inc.Lat == 0 && inc.Lon == 0 {
			continue
		}
		isVD := inc.Source == "tw_freeway_vd"
		limitDist := bestDist
		if isVD {
			limitDist = bestVDDist
		}
		for j := 1; j < len(samples); j++ {
			sA := samples[j-1]
			sB := samples[j]
			if sA.distM >= limitDist {
				break
			}
			// 即時路況座標精度通常在 50~150m 範圍，採用線段垂直距離 <= 120m
			latDist, segT, segLen := geo.ProjectPointToSegmentM(inc.Lat, inc.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			if latDist > 120.0 {
				continue
			}
			alongDist := sA.distM + segT*segLen
			if alongDist < 0 || alongDist >= limitDist {
				continue
			}
			if isVD {
				if inc.LiveSpeedMPS > 0 {
					bestVDDist = alongDist
					bestVDSpeed = inc.LiveSpeedMPS
					limitDist = alongDist
				}
			} else {
				bestDist = alongDist
				bestInc = inc
				limitDist = alongDist
			}
		}
	}

	if bestVDSpeed > 0 {
		out.TrafficLiveSpeedMPS = bestVDSpeed
	}
	if bestInc != nil {
		out.TrafficIncidentAheadValid = true
		out.TrafficIncidentAheadDistance = float32(bestDist)
		out.TrafficIncidentAheadType = bestInc.Category
		if out.TrafficLiveSpeedMPS == 0 && bestInc.LiveSpeedMPS > 0 {
			out.TrafficLiveSpeedMPS = bestInc.LiveSpeedMPS
		}
	}
	_ = roadName
}
