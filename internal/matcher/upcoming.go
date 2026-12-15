// Package matcher — 前方路網展開引擎：沿行進方向展開前方 1200m 路段，
// 計算下一個速限、曲率與過彎建議車速、前方紅綠燈、停止牌、測速照相與即時路況。
// Author: Candy
package matcher

import (
	"math"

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

	// 1. 填入當前道路基本資訊（路名、編號、當前速限）
	out.CurrentRoadName = match.Way.Name
	out.Ref = match.Way.Ref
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

	// 5. 檢查前方測速照相（線段投影 + 行進方向過濾）
	cameras := e.loader.GetSurroundingCameras(gps.Latitude, gps.Longitude)
	e.findUpcomingSpeedCamera(samples, cameras, &out)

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
			})
			prevLat, prevLon = nd.Lat, nd.Lon
			if cumDist >= e.lookaheadDistM {
				break
			}
		}

		if cumDist >= e.lookaheadDistM {
			break
		}

		// 抵達當前 Way 端點，透過共用 NodeID 尋找最平滑的下一條接續道路
		endNode := curWay.Nodes[len(curWay.Nodes)-1]
		if !forward {
			endNode = curWay.Nodes[0]
		}
		nextWay, nextFwd := findNextConnectedWay(endNode.ID, segBearing, curWay, visitedWays, tiles)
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

		curWay = nextWay
		forward = nextFwd
		if forward {
			nextIdx = 1
			step = 1
		} else {
			nextIdx = len(curWay.Nodes) - 2
			step = -1
		}
	}

	return samples
}

// findNextConnectedWay 在所有已載入圖磚中尋找與 endNodeID 相連、方向最直且符合單行道規則的下一段路。
func findNextConnectedWay(
	endNodeID int64,
	inBearing float64,
	curWay *types.Way,
	visited map[int64]bool,
	tiles []*tile.RoadTile,
) (*types.Way, bool) {
	if endNodeID == 0 {
		return nil, true
	}
	var bestWay *types.Way
	bestFwd := true
	bestPenalty := math.MaxFloat64

	for _, t := range tiles {
		cands := t.NodeToWays[endNodeID]
		for _, cw := range cands {
			if visited[cw.ID] || len(cw.Nodes) < 2 {
				continue
			}
			// 檢查 endNodeID 是否位於 cw 的起點或終點（或是中間交叉節點）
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
						}
					}
				}
			}
		}
	}
	return bestWay, bestFwd
}

// computeCurvatureAndTurnSpeed 若圖磚未預計算曲率則現場補算，並生成等距曲率陣列與建議過彎車速。
func (e *Engine) computeCurvatureAndTurnSpeed(samples []pathSample, out *types.LiveMapDataSP) {
	if len(samples) == 0 {
		return
	}
	// 對未預計算曲率的節點進行三點 Menger 曲率補算
	for i := 1; i < len(samples)-1; i++ {
		if samples[i].curvature == 0 {
			samples[i].curvature = geo.SignedMengerCurvature(
				samples[i-1].lat, samples[i-1].lon,
				samples[i].lat, samples[i].lon,
				samples[i+1].lat, samples[i+1].lon,
			)
		}
	}

	out.CurrentCurvature = samples[0].curvature
	maxAbsK := 0.0
	maxKSigned := float32(0)
	maxKDist := 0.0

	// 收集等距曲率剖面（每 25m 一點，最遠 500m），並找出最急彎道
	nextBucket := 0.0
	for _, s := range samples {
		absK := math.Abs(float64(s.curvature))
		if s.distM <= 500.0 && absK > maxAbsK {
			maxAbsK = absK
			maxKSigned = s.curvature
			maxKDist = s.distM
		}
		if s.distM >= nextBucket && nextBucket <= 500.0 {
			out.UpcomingCurvatures = append(out.UpcomingCurvatures, s.curvature)
			out.UpcomingCurvatureDistances = append(out.UpcomingCurvatureDistances, float32(s.distM))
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

// findUpcomingSpeedCamera 在展開路徑前方 1000m 內以線段投影比對最近且方向相符的測速照相點。
// 採用點對線段投影（ProjectPointToSegmentM），確保高速公路長直線路段（節點間距數百公尺）也能精準命中。
func (e *Engine) findUpcomingSpeedCamera(samples []pathSample, cameras []types.SpeedCamera, out *types.LiveMapDataSP) {
	if len(samples) < 2 {
		return
	}
	bestDist := math.MaxFloat64
	var bestCam *types.SpeedCamera

	for i := range cameras {
		cam := &cameras[i]
		for j := 1; j < len(samples); j++ {
			sA := samples[j-1]
			sB := samples[j]
			if sA.distM > 1000.0 || sA.distM >= bestDist {
				break
			}
			// 將測速照相座標投影至路徑線段 sA -> sB，取得垂直橫向距離與線段內比例 t
			latDist, segT, segLen := geo.ProjectPointToSegmentM(cam.Lat, cam.Lon, sA.lat, sA.lon, sB.lat, sB.lon)
			// 距離道路中心線 28 公尺內（涵蓋多車道與路側桿位偏移）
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
