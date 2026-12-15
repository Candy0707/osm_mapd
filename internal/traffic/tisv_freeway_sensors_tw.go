// Package traffic — 交通部高速公路局 TISV VD 車輛偵測器（300s 輪詢）與 CMS 資訊可變標誌即時狀態。
// 動態檔案（VDLive.xml / CMSLive.xml）不含座標，啟動時會自動下載並快取每日更新的靜態檔（VD.xml / CMS.xml）進行座標配對。
// Author: Candy
package traffic

import (
	"context"
	"encoding/xml"
	"fmt"
	"net/http"
	"strings"
	"sync"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

const (
	// DefaultTISVVDMetaURL 高公局 VD 偵測器靜態位置資訊（每日更新）。
	DefaultTISVVDMetaURL = "https://tisvcloud.freeway.gov.tw/history/motc20/VD.xml"
	// DefaultTISVVDLiveURL 高公局 VD 偵測器即時車速（約 5 MB；預設每 300 秒拉取一次）。
	DefaultTISVVDLiveURL = "https://tisvcloud.freeway.gov.tw/history/motc20/VDLive.xml"

	// DefaultTISVCMSMetaURL 高公局 CMS 資訊看板靜態位置資訊（每日更新）。
	DefaultTISVCMSMetaURL = "https://tisvcloud.freeway.gov.tw/history/motc20/CMS.xml"
	// DefaultTISVCMSLiveURL 高公局 CMS 資訊看板即時顯示內容。
	DefaultTISVCMSLiveURL = "https://tisvcloud.freeway.gov.tw/history/motc20/CMSLive.xml"
)

type vdStaticMeta struct {
	Lat          float64
	Lon          float64
	RoadName     string
	LocationMile string
}

// TISVFreewayVDProvider 實作高公局 VD.xml + VDLive.xml 300 秒週期拉取，納入全部合法 VD 偵測器。
type TISVFreewayVDProvider struct {
	MetaEndpoint string
	LiveEndpoint string
	MinInterval  time.Duration

	mu          sync.Mutex
	vdMeta      map[string]vdStaticMeta
	metaFetched time.Time
	lastLiveAt  time.Time
	cached      []types.TrafficIncident
}

// NewTISVFreewayVDProvider 建立預設高公局 VD 車速來源（300s 拉取一次）。
func NewTISVFreewayVDProvider() *TISVFreewayVDProvider {
	return &TISVFreewayVDProvider{
		MetaEndpoint: DefaultTISVVDMetaURL,
		LiveEndpoint: DefaultTISVVDLiveURL,
		MinInterval:  300 * time.Second,
	}
}

func (p *TISVFreewayVDProvider) Name() string {
	return "tw_freeway_vd"
}

type tisvVDMetaDoc struct {
	VDs []struct {
		VDID         string  `xml:"VDID"`
		PositionLon  float64 `xml:"PositionLon"`
		PositionLat  float64 `xml:"PositionLat"`
		RoadName     string  `xml:"RoadName"`
		LocationMile string  `xml:"LocationMile"`
	} `xml:"VDs>VD"`
}

type tisvVDLiveDoc struct {
	VDLives []struct {
		VDID      string `xml:"VDID"`
		Status    int    `xml:"Status"`
		LinkFlows []struct {
			Lanes []struct {
				Speed float64 `xml:"Speed"`
			} `xml:"Lanes>Lane"`
		} `xml:"LinkFlows>LinkFlow"`
	} `xml:"VDLives>VDLive"`
}

func (p *TISVFreewayVDProvider) ensureMeta(ctx context.Context, client *http.Client) (map[string]vdStaticMeta, error) {
	p.mu.Lock()
	if len(p.vdMeta) > 0 && time.Since(p.metaFetched) < 24*time.Hour {
		meta := p.vdMeta
		p.mu.Unlock()
		return meta, nil
	}
	p.mu.Unlock()

	rc, err := openXMLReader(ctx, client, p.MetaEndpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisvVDMetaDoc
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	metaMap := make(map[string]vdStaticMeta, len(doc.VDs))
	for _, vd := range doc.VDs {
		id := strings.TrimSpace(vd.VDID)
		if id == "" || !isValidTaiwanCoord(vd.PositionLat, vd.PositionLon) {
			continue
		}
		metaMap[id] = vdStaticMeta{
			Lat:          vd.PositionLat,
			Lon:          vd.PositionLon,
			RoadName:     strings.TrimSpace(vd.RoadName),
			LocationMile: strings.TrimSpace(vd.LocationMile),
		}
	}

	p.mu.Lock()
	p.vdMeta = metaMap
	p.metaFetched = time.Now()
	p.mu.Unlock()
	return metaMap, nil
}

// Fetch 每 300 秒下載一次 VDLive.xml（期間回傳記憶體快取），納入全部 VD 偵測器即時車速。
func (p *TISVFreewayVDProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
	p.mu.Lock()
	if len(p.cached) > 0 && time.Since(p.lastLiveAt) < p.MinInterval {
		cached := p.cached
		p.mu.Unlock()
		return cached, nil
	}
	p.mu.Unlock()

	metaMap, err := p.ensureMeta(ctx, client)
	if err != nil {
		return nil, fmt.Errorf("VD.xml: %w", err)
	}

	rc, err := openXMLReader(ctx, client, p.LiveEndpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisvVDLiveDoc
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(10 * time.Minute)
	out := make([]types.TrafficIncident, 0, len(doc.VDLives))

	for _, item := range doc.VDLives {
		if item.Status != 0 {
			continue
		}
		id := strings.TrimSpace(item.VDID)
		meta, ok := metaMap[id]
		if !ok {
			continue
		}

		// 計算所有正常車道的平均車速（Speed <= 0 或 -99 視為無車通過或異常）
		var sumKph float64
		var validLanes int
		for _, lf := range item.LinkFlows {
			for _, lane := range lf.Lanes {
				if lane.Speed > 0 {
					sumKph += lane.Speed
					validLanes++
				}
			}
		}

		var speedMPS float32
		desc := meta.LocationMile
		if validLanes > 0 {
			avgKph := sumKph / float64(validLanes)
			speedMPS = float32(avgKph / 3.6)
			desc = fmt.Sprintf("%s %.0f km/h", meta.LocationMile, avgKph)
		}

		out = append(out, types.TrafficIncident{
			ID:           "vd-" + id,
			Source:       "tw_freeway_vd",
			Category:     "車流偵測",
			RoadName:     meta.RoadName,
			Description:  strings.TrimSpace(desc),
			Lat:          meta.Lat,
			Lon:          meta.Lon,
			LiveSpeedMPS: speedMPS,
			UpdatedAt:    now,
			ExpiresAt:    expires,
		})
	}

	p.mu.Lock()
	p.cached = out
	p.lastLiveAt = now
	p.mu.Unlock()
	return out, nil
}

type cmsStaticMeta struct {
	Lat           float64
	Lon           float64
	RoadName      string
	RoadDirection string
	LocationMile  string
}

// TISVFreewayCMSProvider 實作高公局 CMS.xml + CMSLive.xml 資訊看板路況解析。
type TISVFreewayCMSProvider struct {
	MetaEndpoint string
	LiveEndpoint string

	mu          sync.Mutex
	cmsMeta     map[string]cmsStaticMeta
	metaFetched time.Time
}

// NewTISVFreewayCMSProvider 建立預設高公局 CMS 資訊看板來源。
func NewTISVFreewayCMSProvider() *TISVFreewayCMSProvider {
	return &TISVFreewayCMSProvider{
		MetaEndpoint: DefaultTISVCMSMetaURL,
		LiveEndpoint: DefaultTISVCMSLiveURL,
	}
}

func (p *TISVFreewayCMSProvider) Name() string {
	return "tw_freeway_cms"
}

type tisvCMSMetaDoc struct {
	CMSs []struct {
		CMSID         string  `xml:"CMSID"`
		PositionLon   float64 `xml:"PositionLon"`
		PositionLat   float64 `xml:"PositionLat"`
		RoadName      string  `xml:"RoadName"`
		RoadDirection string  `xml:"RoadDirection"`
		LocationMile  string  `xml:"LocationMile"`
	} `xml:"CMSs>CMS"`
}

type tisvCMSLiveDoc struct {
	CMSLives []struct {
		CMSID         string `xml:"CMSID"`
		MessageStatus int    `xml:"MessageStatus"`
		Status        int    `xml:"Status"`
		Messages      []struct {
			Text     string `xml:"Text"`
			Type     int    `xml:"Type"` // Type=6 為一般宣導標語，非路況事件
			Priority int    `xml:"Priority"`
		} `xml:"Messages>Message"`
	} `xml:"CMSLives>CMSLive"`
}

func (p *TISVFreewayCMSProvider) ensureMeta(ctx context.Context, client *http.Client) (map[string]cmsStaticMeta, error) {
	p.mu.Lock()
	if len(p.cmsMeta) > 0 && time.Since(p.metaFetched) < 24*time.Hour {
		meta := p.cmsMeta
		p.mu.Unlock()
		return meta, nil
	}
	p.mu.Unlock()

	rc, err := openXMLReader(ctx, client, p.MetaEndpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisvCMSMetaDoc
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	metaMap := make(map[string]cmsStaticMeta, len(doc.CMSs))
	for _, cms := range doc.CMSs {
		id := strings.TrimSpace(cms.CMSID)
		if id == "" || !isValidTaiwanCoord(cms.PositionLat, cms.PositionLon) {
			continue
		}
		metaMap[id] = cmsStaticMeta{
			Lat:           cms.PositionLat,
			Lon:           cms.PositionLon,
			RoadName:      strings.TrimSpace(cms.RoadName),
			RoadDirection: strings.TrimSpace(cms.RoadDirection),
			LocationMile:  strings.TrimSpace(cms.LocationMile),
		}
	}

	p.mu.Lock()
	p.cmsMeta = metaMap
	p.metaFetched = time.Now()
	p.mu.Unlock()
	return metaMap, nil
}

// Fetch 下載 CMSLive.xml 並與 CMS.xml 座標配對，過濾一般宣導標語（Type=6）後轉換為 TrafficIncident。
func (p *TISVFreewayCMSProvider) Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error) {
	metaMap, err := p.ensureMeta(ctx, client)
	if err != nil {
		return nil, fmt.Errorf("CMS.xml: %w", err)
	}

	rc, err := openXMLReader(ctx, client, p.LiveEndpoint)
	if err != nil {
		return nil, err
	}
	defer rc.Close()

	var doc tisvCMSLiveDoc
	if err := xml.NewDecoder(rc).Decode(&doc); err != nil {
		return nil, err
	}

	now := time.Now()
	expires := now.Add(15 * time.Minute)
	out := make([]types.TrafficIncident, 0)

	for _, item := range doc.CMSLives {
		if item.Status != 0 || item.MessageStatus == 0 {
			continue
		}
		id := strings.TrimSpace(item.CMSID)
		meta, ok := metaMap[id]
		if !ok {
			continue
		}

		var texts []string
		for _, msg := range item.Messages {
			// 過濾純政令宣導（Type=6，例如「開車不超速 不分心」）
			if msg.Type == 6 {
				continue
			}
			txt := strings.Join(strings.Fields(msg.Text), " ")
			if txt != "" {
				texts = append(texts, txt)
			}
		}
		if len(texts) == 0 {
			continue
		}

		roadName := meta.RoadName
		if meta.RoadDirection != "" && roadName != "" {
			roadName = roadName + " " + meta.RoadDirection
		}

		out = append(out, types.TrafficIncident{
			ID:          "cms-" + id,
			Source:      "tw_freeway_cms",
			Category:    "CMS路況",
			RoadName:    roadName,
			Description: strings.Join(texts, " | "),
			Lat:         meta.Lat,
			Lon:         meta.Lon,
			UpdatedAt:   now,
			ExpiresAt:   expires,
		})
	}
	return out, nil
}
