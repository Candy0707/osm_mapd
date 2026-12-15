// Package traffic — 台灣內政部警政署警察廣播電臺（PBS）免金鑰公開即時路況來源。
// 不需要任何 API Key，直接讀取政府開放資料平臺釋出之即時路況 JSON。
// Author: Candy
package traffic

import (
	"context"
	"encoding/json"
	"fmt"
	"net/http"
	"strconv"
	"strings"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

// DefaultPBSURL 警政署警廣即時路況公開 JSON 端點（免認證）。
const DefaultPBSURL = "https://od.moi.gov.tw/MOI/v1/pbs"

// PBSTaiwanProvider 實作台灣警廣公開即時路況拉取與解析。
type PBSTaiwanProvider struct {
	Endpoint string
}

// NewPBSTaiwanProvider 建立預設的警廣即時路況來源。
func NewPBSTaiwanProvider() *PBSTaiwanProvider {
	return &PBSTaiwanProvider{Endpoint: DefaultPBSURL}
}

func (p *PBSTaiwanProvider) Name() string {
	return "tw_pbs"
}

// pbsRawRecord 對應警廣開放資料常見 JSON 欄位。
type pbsRawRecord struct {
	UID      string `json:"UID"`
	RoadType string `json:"roadtype"`
	AreaNm   string `json:"areaNm"`
	Comment  string `json:"comment"`
	X1       string `json:"x1"` // 經度 (Longitude)
	Y1       string `json:"y1"` // 緯度 (Latitude)
	ModDttm  string `json:"modDttm"`
}

// Fetch 向警廣開放資料端點拉取最新全台即時路況，並轉換為標準 TrafficIncident。
func (p *PBSTaiwanProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, p.Endpoint, nil)
	if err != nil {
		return nil, err
	}
	req.Header.Set("User-Agent", "CandyPilot-osm_mapd/1.0")

	resp, err := client.Do(req)
	if err != nil {
		return nil, err
	}
	defer resp.Body.Close()

	if resp.StatusCode != http.StatusOK {
		return nil, fmt.Errorf("HTTP %d", resp.StatusCode)
	}

	var rows []pbsRawRecord
	if err := json.NewDecoder(resp.Body).Decode(&rows); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(15 * time.Minute)
	out := make([]types.TrafficIncident, 0, len(rows))

	for i, r := range rows {
		lon, errLon := strconv.ParseFloat(strings.TrimSpace(r.X1), 64)
		lat, errLat := strconv.ParseFloat(strings.TrimSpace(r.Y1), 64)
		if errLon != nil || errLat != nil {
			continue
		}
		// 過濾異常座標（僅保留台灣合理範圍）
		if lat < 21.5 || lat > 26.5 || lon < 118.0 || lon > 123.0 {
			continue
		}
		id := r.UID
		if id == "" {
			id = fmt.Sprintf("pbs-%d", i)
		}
		category := strings.TrimSpace(r.RoadType)
		if category == "" {
			category = "即時路況"
		}
		out = append(out, types.TrafficIncident{
			ID:          id,
			Source:      "tw_pbs",
			Category:    category,
			RoadName:    strings.TrimSpace(r.AreaNm),
			Description: strings.TrimSpace(r.Comment),
			Lat:         lat,
			Lon:         lon,
			UpdatedAt:   now,
			ExpiresAt:   expires,
		})
	}
	return out, nil
}
