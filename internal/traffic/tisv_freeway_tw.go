// Package traffic — 交通部高速公路局 1968 TISV 雲端開放資料（免金鑰 XML.gz）。
// 涵蓋全台國道即時事故事件（Incident）解析，無需申請 TDX API Key。
// Author: Candy
package traffic

import (
	"compress/gzip"
	"context"
	"encoding/xml"
	"fmt"
	"io"
	"net/http"
	"strings"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

// DefaultTISVIncidentURL 高公局 TISV 雲端國道即時事件資料（v2.0 XML.gz，免金鑰公開下載）。
const DefaultTISVIncidentURL = "https://tisvcloud.freeway.gov.tw/history/motc20/LiveTraffic/Incident_0000.xml.gz"

// TISVFreewayTaiwanProvider 實作高公局 1968 TISV 國道公開即時路況解析。
type TISVFreewayTaiwanProvider struct {
	Endpoint string
}

// NewTISVFreewayTaiwanProvider 建立預設的高公局 1968 即時路況來源。
func NewTISVFreewayTaiwanProvider() *TISVFreewayTaiwanProvider {
	return &TISVFreewayTaiwanProvider{Endpoint: DefaultTISVIncidentURL}
}

func (p *TISVFreewayTaiwanProvider) Name() string {
	return "tw_freeway_1968"
}

// 精簡對應 MOTC v2.0 Incident XML 結構（僅提取車載預警必要欄位，極省記憶體）。
type tisvIncidentList struct {
	Incidents []struct {
		IncidentID   string  `xml:"IncidentID"`
		IncidentType string  `xml:"IncidentTypeName"`
		RoadName     string  `xml:"RoadName"`
		Description  string  `xml:"Description"`
		PositionLat  float64 `xml:"PositionLat"`
		PositionLon  float64 `xml:"PositionLon"`
	} `xml:"Incidents>Incident"`
}

// Fetch 下載並解壓高公局即時路況 XML.gz，轉換為標準 TrafficIncident。
func (p *TISVFreewayTaiwanProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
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

	var reader io.Reader = resp.Body
	if strings.HasSuffix(strings.ToLower(p.Endpoint), ".gz") {
		gzr, err := gzip.NewReader(resp.Body)
		if err != nil {
			return nil, err
		}
		defer gzr.Close()
		reader = gzr
	}

	var doc tisvIncidentList
	if err := xml.NewDecoder(reader).Decode(&doc); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(15 * time.Minute)
	out := make([]types.TrafficIncident, 0, len(doc.Incidents))

	for _, item := range doc.Incidents {
		if item.PositionLat < 21.5 || item.PositionLat > 26.5 || item.PositionLon < 118.0 || item.PositionLon > 123.0 {
			continue
		}
		cat := strings.TrimSpace(item.IncidentType)
		if cat == "" {
			cat = "國道事件"
		}
		out = append(out, types.TrafficIncident{
			ID:          "1968-" + item.IncidentID,
			Source:      "tw_freeway_1968",
			Category:    cat,
			RoadName:    strings.TrimSpace(item.RoadName),
			Description: strings.TrimSpace(item.Description),
			Lat:         item.PositionLat,
			Lon:         item.PositionLon,
			UpdatedAt:   now,
			ExpiresAt:   expires,
		})
	}
	return out, nil
}
