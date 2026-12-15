// Package traffic — 交通部高速公路局 1968 TISV 雲端開放資料（免金鑰 XML / XML.gz）。
// 涵蓋全台國道 LiveEvents.xml、1min_incident_data_1968.xml 與 News.xml（略過無座標純文字公告）。
// Author: Candy
package traffic

import (
	"compress/gzip"
	"context"
	"encoding/xml"
	"fmt"
	"io"
	"net/http"
	"strconv"
	"strings"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

// DefaultTISVIncidentURL 高公局 TISV 雲端國道即時事件資料（v2.0 LiveEvents.xml，免金鑰公開下載；建議輪詢間隔 > 40 秒）。
const DefaultTISVIncidentURL = "https://tisvcloud.freeway.gov.tw/history/motc20/LiveEvents.xml"

// DefaultTISV1MinIncidentURL 高公局 1 分鐘國道即時事件資料（1min_incident_data_1968.xml）。
const DefaultTISV1MinIncidentURL = "https://tisvcloud.freeway.gov.tw/history/1min_incident_data_1968.xml"

// DefaultTISVNewsURL 高公局即時新聞與封閉預告（News.xml）。
const DefaultTISVNewsURL = "https://tisvcloud.freeway.gov.tw/history/motc20/News.xml"

// TISVFreewayTaiwanProvider 實作高公局 1968 TISV LiveEvents.xml 解析。
type TISVFreewayTaiwanProvider struct {
	Endpoint string
}

// NewTISVFreewayTaiwanProvider 建立預設的高公局 1968 LiveEvents.xml 來源。
func NewTISVFreewayTaiwanProvider() *TISVFreewayTaiwanProvider {
	return &TISVFreewayTaiwanProvider{Endpoint: DefaultTISVIncidentURL}
}

func (p *TISVFreewayTaiwanProvider) Name() string {
	return "tw_freeway_1968"
}

// tisvLiveEventList 精簡對應高公局 TISV LiveEvents.xml 結構（僅提取車載預警必要欄位，極省記憶體）。
type tisvLiveEventList struct {
	LiveEvents []struct {
		EventID     string `xml:"EventID"`
		EventTitle  string `xml:"EventTitle"`
		Description string `xml:"Description"`
		Positions   string `xml:"Positions"` // WKT 格式，例如 POINT(121.169496 24.922922)
		Location    struct {
			FreeExpressHighway struct {
				Road      string `xml:"Road"`
				Direction string `xml:"Direction"`
			} `xml:"FreeExpressHighway"`
		} `xml:"Location"`
	} `xml:"LiveEvents>LiveEvent"`
}

// parseWKTFirstPoint 解析 WKT 幾何字串（POINT(lon lat) / LINESTRING(lon1 lat1, ...) / MULTIPOINT((lon lat))），
// 回傳第一個座標點的 (lat, lon)。注意 WKT 標準順序為「經度在前、緯度在後」。
func parseWKTFirstPoint(wkt string) (lat, lon float64, ok bool) {
	idx := strings.IndexByte(wkt, '(')
	if idx < 0 {
		return 0, 0, false
	}
	// 跳過巢狀左括號（例如 MULTIPOINT((121.1 24.9)) 或 POLYGON((...))）
	rest := strings.TrimLeft(wkt[idx+1:], "( \t\r\n")
	if end := strings.IndexAny(rest, ",)"); end >= 0 {
		rest = rest[:end]
	}
	fields := strings.Fields(rest)
	if len(fields) < 2 {
		return 0, 0, false
	}
	parsedLon, errLon := strconv.ParseFloat(fields[0], 64)
	parsedLat, errLat := strconv.ParseFloat(fields[1], 64)
	if errLon != nil || errLat != nil {
		return 0, 0, false
	}
	return parsedLat, parsedLon, true
}

func isValidTaiwanCoord(lat, lon float64) bool {
	return lat >= 21.5 && lat <= 26.5 && lon >= 118.0 && lon <= 123.0
}

func openXMLReader(ctx context.Context, client *http.Client, endpoint string) (io.ReadCloser, error) {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, endpoint, nil)
	if err != nil {
		return nil, err
	}
	req.Header.Set("User-Agent", "CandyPilot-osm_mapd/1.0")

	resp, err := client.Do(req)
	if err != nil {
		return nil, err
	}
	if resp.StatusCode != http.StatusOK {
		resp.Body.Close()
		return nil, fmt.Errorf("HTTP %d", resp.StatusCode)
	}

	if strings.HasSuffix(strings.ToLower(endpoint), ".gz") {
		gzr, err := gzip.NewReader(resp.Body)
		if err != nil {
			resp.Body.Close()
			return nil, err
		}
		return struct {
			io.Reader
			io.Closer
		}{
			Reader: gzr,
			Closer: multiCloser{gzr, resp.Body},
		}, nil
	}
	return resp.Body, nil
}

type multiCloser []io.Closer

func (mc multiCloser) Close() error {
	var firstErr error
	for _, c := range mc {
		if err := c.Close(); err != nil && firstErr == nil {
			firstErr = err
		}
	}
	return firstErr
}

// Fetch 下載高公局 LiveEvents.xml（亦相容 .xml.gz），轉換為標準 TrafficIncident。
func (p *TISVFreewayTaiwanProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
	rc, err := openXMLReader(ctx, client, p.Endpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisvLiveEventList
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(15 * time.Minute)
	out := make([]types.TrafficIncident, 0, len(doc.LiveEvents))

	for i, item := range doc.LiveEvents {
		lat, lon, ok := parseWKTFirstPoint(item.Positions)
		if !ok || !isValidTaiwanCoord(lat, lon) {
			continue
		}

		id := strings.TrimSpace(item.EventID)
		if id == "" {
			id = fmt.Sprintf("1968-%d", i)
		} else {
			id = "1968-" + id
		}

		cat := strings.TrimSpace(item.EventTitle)
		if cat == "" {
			cat = "國道事件"
		}

		road := strings.TrimSpace(item.Location.FreeExpressHighway.Road)
		dir := strings.TrimSpace(item.Location.FreeExpressHighway.Direction)
		roadName := road
		if road != "" && dir != "" {
			roadName = road + " " + dir
		}

		out = append(out, types.TrafficIncident{
			ID:          id,
			Source:      "tw_freeway_1968",
			Category:    cat,
			RoadName:    roadName,
			Description: strings.TrimSpace(item.Description),
			Lat:         lat,
			Lon:         lon,
			UpdatedAt:   now,
			ExpiresAt:   expires,
		})
	}
	return out, nil
}

// TISV1MinIncidentProvider 實作高公局 1min_incident_data_1968.xml 解析。
type TISV1MinIncidentProvider struct {
	Endpoint string
}

// NewTISV1MinIncidentProvider 建立預設的 1 分鐘國道事件來源。
func NewTISV1MinIncidentProvider() *TISV1MinIncidentProvider {
	return &TISV1MinIncidentProvider{Endpoint: DefaultTISV1MinIncidentURL}
}

func (p *TISV1MinIncidentProvider) Name() string {
	return "tw_freeway_1968_1min"
}

type tisv1MinIncidentDoc struct {
	IncidentData []struct {
		Incidents []struct {
			IncidentID   string `xml:"incidentId,attr"`
			IncTypeName  string `xml:"inc_type_name,attr"`
			IncName      string `xml:"inc_name,attr"`
			IncLocation  string `xml:"inc_location,attr"`
			FreewayID    string `xml:"freewayId,attr"`
			FromMilepost string `xml:"from_milepost,attr"`
			Longitude    string `xml:"longitude,attr"`
			Latitude     string `xml:"latitude,attr"`
		} `xml:"incident"`
	} `xml:"onemin_incident_data>incident_data"`
}

func formatFreewayName(freewayID string) string {
	id := strings.TrimSpace(freewayID)
	if id == "" || id == "0" {
		return ""
	}
	return "國道" + id + "號"
}

// Fetch 下載 1min_incident_data_1968.xml，略過無經緯度的項目並轉換為 TrafficIncident。
func (p *TISV1MinIncidentProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
	rc, err := openXMLReader(ctx, client, p.Endpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisv1MinIncidentDoc
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(15 * time.Minute)
	out := make([]types.TrafficIncident, 0, len(doc.IncidentData))

	for i, group := range doc.IncidentData {
		for j, inc := range group.Incidents {
			lat, errLat := strconv.ParseFloat(strings.TrimSpace(inc.Latitude), 64)
			lon, errLon := strconv.ParseFloat(strings.TrimSpace(inc.Longitude), 64)
			if errLat != nil || errLon != nil || !isValidTaiwanCoord(lat, lon) {
				continue
			}

			id := strings.TrimSpace(inc.IncidentID)
			if id == "" {
				id = fmt.Sprintf("1968-1m-%d-%d", i, j)
			} else {
				id = "1968-1m-" + id
			}

			cat := strings.TrimSpace(inc.IncName)
			if cat == "" {
				cat = strings.TrimSpace(inc.IncTypeName)
			}
			if cat == "" {
				cat = "國道事件"
			}

			roadName := formatFreewayName(inc.FreewayID)
			desc := strings.TrimSpace(inc.IncLocation)
			if desc == "" {
				if mp, err := strconv.ParseFloat(strings.TrimSpace(inc.FromMilepost), 64); err == nil && mp > 0 {
					desc = fmt.Sprintf("%s %.1fK %s", roadName, mp/1000.0, cat)
				} else {
					desc = cat
				}
			}

			out = append(out, types.TrafficIncident{
				ID:          id,
				Source:      "tw_freeway_1968_1min",
				Category:    cat,
				RoadName:    roadName,
				Description: strings.TrimSpace(desc),
				Lat:         lat,
				Lon:         lon,
				UpdatedAt:   now,
				ExpiresAt:   expires,
			})
		}
	}
	return out, nil
}

// TISVNewsProvider 實作高公局 News.xml 解析（自動略過無經緯度的純文字公告）。
type TISVNewsProvider struct {
	Endpoint string
}

// NewTISVNewsProvider 建立預設的高公局 News.xml 來源。
func NewTISVNewsProvider() *TISVNewsProvider {
	return &TISVNewsProvider{Endpoint: DefaultTISVNewsURL}
}

func (p *TISVNewsProvider) Name() string {
	return "tw_freeway_news"
}

type tisvNewsList struct {
	Newses []struct {
		NewsID      string  `xml:"NewsID"`
		Title       string  `xml:"Title"`
		Description string  `xml:"Description"`
		Positions   string  `xml:"Positions"`
		PositionLat float64 `xml:"PositionLat"`
		PositionLon float64 `xml:"PositionLon"`
	} `xml:"Newses>News"`
}

// Fetch 下載 News.xml，僅保留具合法經緯度的公告並略過純文字公告。
func (p *TISVNewsProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
	rc, err := openXMLReader(ctx, client, p.Endpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisvNewsList
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(15 * time.Minute)
	out := make([]types.TrafficIncident, 0)

	for i, item := range doc.Newses {
		lat, lon := item.PositionLat, item.PositionLon
		if !isValidTaiwanCoord(lat, lon) {
			var ok bool
			lat, lon, ok = parseWKTFirstPoint(item.Positions)
			if !ok || !isValidTaiwanCoord(lat, lon) {
				// 略過無經緯度的純文字公告
				continue
			}
		}

		id := strings.TrimSpace(item.NewsID)
		if id == "" {
			id = fmt.Sprintf("1968-news-%d", i)
		} else {
			id = "1968-news-" + id
		}

		title := strings.TrimSpace(item.Title)
		if title == "" {
			title = "國道公告"
		}
		desc := strings.TrimSpace(item.Description)
		if desc == "" {
			desc = title
		}

		out = append(out, types.TrafficIncident{
			ID:          id,
			Source:      "tw_freeway_news",
			Category:    title,
			Description: desc,
			Lat:         lat,
			Lon:         lon,
			UpdatedAt:   now,
			ExpiresAt:   expires,
		})
	}
	return out, nil
}
