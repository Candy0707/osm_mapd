// Package types 定義 CandyPilot osm_mapd 跨模組共用的核心資料結構。
// Author: Candy
package types

import "time"

// GPSLocationIns 對應 CandyPilot cereal 中的 `gpsLocationIns` 慣導融合定位訊息。
// 單位與 openpilot 標準 GpsLocationData 一致（公尺、度、m/s、毫秒）。
type GPSLocationIns struct {
	UnixTimestampMillis int64   `json:"unix_timestamp_millis"` // UTC 毫秒時間戳
	Latitude            float64 `json:"latitude"`              // 緯度 (deg, WGS84)
	Longitude           float64 `json:"longitude"`             // 經度 (deg, WGS84)
	Altitude            float64 `json:"altitude"`              // 海拔高度 (m)
	Speed               float32 `json:"speed"`                 // 車速 (m/s)
	BearingDeg          float32 `json:"bearing_deg"`           // 航向角 (deg, 0=正北, 順時針 0..360)
	HorizontalAccuracy  float32 `json:"horizontal_accuracy"`   // 水平定位精度 (m)
	BearingAccuracyDeg  float32 `json:"bearing_accuracy_deg"`  // 航向精度 (deg)
	HasFix              bool    `json:"has_fix"`               // 是否有有效定位解
}

// Node 表示 OSM 道路幾何上的一個節點，含預計算曲率以降低車機即時運算負擔。
type Node struct {
	ID        int64   `json:"id"`        // OSM Node ID（用於判斷路段接續連通性）
	Lat       float64 `json:"lat"`       // 緯度 (deg)
	Lon       float64 `json:"lon"`       // 經度 (deg)
	Curvature float32 `json:"curvature"` // 有號曲率 (1/m，正值=左彎、負值=右彎)
}

// BBox 表示道路或區域的經緯度外接矩形，用於高速粗篩。
type BBox struct {
	MinLat float64 `json:"min_lat"`
	MinLon float64 `json:"min_lon"`
	MaxLat float64 `json:"max_lat"`
	MaxLon float64 `json:"max_lon"`
}

// Contains 判斷指定座標（加上緩衝距離度數 marginDeg）是否落於外接矩形內。
func (b BBox) Contains(lat, lon, marginDeg float64) bool {
	return lat >= b.MinLat-marginDeg && lat <= b.MaxLat+marginDeg &&
		lon >= b.MinLon-marginDeg && lon <= b.MaxLon+marginDeg
}

// Way 表示一條可通行道路（OSM Way）的精簡表示。
type Way struct {
	ID                int64   `json:"id"`                           // OSM Way ID
	Name              string  `json:"name"`                         // 路名（優先 name:zh-Hant / name）
	Ref               string  `json:"ref,omitempty"`                // 道路編號（如 國1、台61）
	Highway           string  `json:"highway"`                      // OSM highway 等級
	MaxSpeedMPS       float32 `json:"maxspeed_mps"`                 // 速限 (m/s)，0 表示未知
	MaxSpeedEstimated bool    `json:"maxspeed_estimated,omitempty"` // 是否為依道路等級推估之速限
	Oneway            int8    `json:"oneway"`                       // 1=正向單行, -1=逆向單行, 0=雙向
	Lanes             uint8   `json:"lanes,omitempty"`              // 車道數
	BBox              BBox    `json:"bbox"`                         // 預計算外接框
	Nodes             []Node  `json:"nodes"`                        // 依序排列之道路節點
}

// FeatureKind 定義道路節點特徵類型。
type FeatureKind string

const (
	FeatureTrafficSignal FeatureKind = "traffic_signals" // 紅綠燈
	FeatureStopSign      FeatureKind = "stop"            // 停止牌
)

// NodeFeature 表示紅綠燈或停止牌等靜態交通管制設施。
type NodeFeature struct {
	NodeID     int64       `json:"node_id"`               // OSM Node ID
	Kind       FeatureKind `json:"kind"`                  // 特徵類型（traffic_signals / stop）
	Lat        float64     `json:"lat"`                   // 緯度
	Lon        float64     `json:"lon"`                   // 經度
	Direction  string      `json:"direction,omitempty"`   // forward / backward / both
	WayIDs     []int64     `json:"way_ids,omitempty"`     // 關聯之 OSM Way ID
}

// CameraType 定義測速照相類型（對應 LiveMapDataSP.speedCameraAheadType）。
type CameraType uint8

const (
	CameraTypeUnknown  CameraType = 0 // 未知
	CameraTypeFixed    CameraType = 1 // 固定式測速照相
	CameraTypeAverage  CameraType = 2 // 區間測速
	CameraTypeRedLight CameraType = 3 // 闖紅燈 / 科技執法
)

// SpeedCamera 表示一筆經合併去重後的公開測速照相點。
type SpeedCamera struct {
	ID            string     `json:"id"`              // 唯一識別碼
	Lat           float64    `json:"lat"`             // 緯度
	Lon           float64    `json:"lon"`             // 經度
	SpeedLimitMPS float32    `json:"speed_limit_mps"` // 取締速限 (m/s)
	BearingDeg    float32    `json:"bearing_deg"`     // 拍攝方向 (deg, <0 表示雙向或未標註)
	Type          CameraType `json:"type"`            // 測速類型
	Source        string     `json:"source"`          // 資料來源（tw_npa / osm）
	RoadHint      string     `json:"road_hint,omitempty"`
}

// TrafficIncident 表示一筆免金鑰公開即時路況事件（警廣 / 高公局 1968 TISV）。
type TrafficIncident struct {
	ID           string    `json:"id"`             // 事件編號
	Source       string    `json:"source"`         // 來源（tw_pbs / tw_freeway_1968）
	Category     string    `json:"category"`       // 事件類別（事故/施工/壅塞/掉落物/管制）
	RoadName     string    `json:"road_name"`      // 道路名稱（如 國道1號）
	Description  string    `json:"description"`    // 簡短描述
	Lat          float64   `json:"lat"`            // 緯度
	Lon          float64   `json:"lon"`            // 經度
	LiveSpeedMPS float32   `json:"live_speed_mps"` // 路段即時車速 (m/s, 0=無資料)
	UpdatedAt    time.Time `json:"updated_at"`     // 資料更新時間
	ExpiresAt    time.Time `json:"expires_at"`     // 本地 TTL 過期時間（斷網自動失效）
}

// LiveMapDataSP 對應 CandyPilot cereal 內沿用並擴充的 sunnypilot `liveMapDataSP` 結構。
type LiveMapDataSP struct {
	// --- 上游 sunnypilot 標準欄位 ---
	SpeedLimitValid         bool    `json:"speed_limit_valid"`
	SpeedLimit              float32 `json:"speed_limit"`                // m/s
	SpeedLimitAheadValid    bool    `json:"speed_limit_ahead_valid"`
	SpeedLimitAhead         float32 `json:"speed_limit_ahead"`          // m/s
	SpeedLimitAheadDistance float32 `json:"speed_limit_ahead_distance"` // m

	TurnSpeedLimitValid       bool    `json:"turn_speed_limit_valid"`
	TurnSpeedLimit            float32 `json:"turn_speed_limit"`              // m/s
	TurnSpeedLimitEndDistance float32 `json:"turn_speed_limit_end_distance"` // m
	TurnSpeedLimitSign        int8    `json:"turn_speed_limit_sign"`         // +1 左彎, -1 右彎, 0 直線

	LastGPSTimestamp          int64   `json:"last_gps_timestamp"`
	LastGPSLatitude           float64 `json:"last_gps_latitude"`
	LastGPSLongitude          float64 `json:"last_gps_longitude"`
	LastGPSSpeed              float32 `json:"last_gps_speed"`
	LastGPSBearingDeg         float32 `json:"last_gps_bearing_deg"`
	LastGPSAccuracy           float32 `json:"last_gps_accuracy"`
	LastGPSBearingAccuracyDeg float32 `json:"last_gps_bearing_accuracy_deg"`

	CurrentRoadName string `json:"current_road_name"`
	Ref             string `json:"ref"`
	DataType        uint8  `json:"data_type"` // 0=default, 1=offline, 2=online

	// --- CandyPilot 擴充欄位 ---
	TrafficLightAheadValid    bool    `json:"traffic_light_ahead_valid"`
	TrafficLightAheadDistance float32 `json:"traffic_light_ahead_distance"` // m

	StopSignAheadValid    bool    `json:"stop_sign_ahead_valid"`
	StopSignAheadDistance float32 `json:"stop_sign_ahead_distance"` // m

	SpeedCameraAheadValid      bool       `json:"speed_camera_ahead_valid"`
	SpeedCameraAheadDistance   float32    `json:"speed_camera_ahead_distance"`    // m
	SpeedCameraAheadSpeedLimit float32    `json:"speed_camera_ahead_speed_limit"` // m/s
	SpeedCameraAheadType       CameraType `json:"speed_camera_ahead_type"`

	TrafficIncidentAheadValid    bool    `json:"traffic_incident_ahead_valid"`
	TrafficIncidentAheadDistance float32 `json:"traffic_incident_ahead_distance"` // m
	TrafficIncidentAheadType     string  `json:"traffic_incident_ahead_type"`
	TrafficLiveSpeedMPS          float32 `json:"traffic_live_speed_mps"` // m/s

	CurrentCurvature           float32   `json:"current_curvature"`            // 1/m
	MaxUpcomingCurvature       float32   `json:"max_upcoming_curvature"`       // 1/m
	UpcomingCurvatures         []float32 `json:"upcoming_curvatures"`          // 1/m
	UpcomingCurvatureDistances []float32 `json:"upcoming_curvature_distances"` // m
}
