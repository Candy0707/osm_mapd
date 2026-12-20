// Package traffic 實作車機端免金鑰公開即時路況引擎。
// 本模組採單執行緒幀調度輪詢（無獨立背景執行緒、無 Mutex 鎖）：
// 由主迴圈依固定幀距呼叫 Step(ctx)，每次輪詢 1 個公開來源並分別快取：
//   - Incidents（警廣 PBS、高公局 LiveEvents.xml、1min_incident_data_1968.xml；已移除無座標的 News.xml）
//   - CMS（高公局 CMS.xml + CMSLive.xml）
//   - VD（高公局 VD.xml + VDLive.xml）
// Author: Candy
package traffic

import (
	"context"
	"log"
	"net/http"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

// Provider 定義可插拔的免金鑰公開即時路況事件來源介面。
type Provider interface {
	Name() string
	Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error)
}

type stepFunc struct {
	name string
	run  func(ctx context.Context, client *http.Client) error
}

// Manager 管理公開路況事件、獨立 CMS 看板與獨立 VD 車流的幀調度輪詢與 TTL 快取（單執行緒無鎖）。
type Manager struct {
	steps      []stepFunc
	nextIdx    int
	client     *http.Client
	byProvider map[string][]types.TrafficIncident
	cmsCache   []types.CMSMessage
	vdCache    []types.VDReading
	lastSync   time.Time
}

// NewManager 建立即時路況管理器（預設載入台灣免金鑰警廣雙來源 + 高公局 1968 LiveEvents / 1min + 獨立 CMS + 獨立 VD）。
func NewManager(providers ...Provider) *Manager {
	m := &Manager{
		byProvider: make(map[string][]types.TrafficIncident),
		client: &http.Client{
			Timeout: 4 * time.Second,
		},
	}

	if len(providers) == 0 {
		providers = []Provider{
			NewPBSTaiwanProvider(),
			NewTISVFreewayTaiwanProvider(),
			NewTISV1MinIncidentProvider(),
		}
		for _, p := range providers {
			prov := p
			m.steps = append(m.steps, stepFunc{
				name: prov.Name(),
				run: func(ctx context.Context, client *http.Client) error {
					items, err := prov.Fetch(ctx, client)
					if err != nil {
						return err
					}
					m.byProvider[prov.Name()] = items
					return nil
				},
			})
		}

		cmsProv := NewTISVFreewayCMSProvider()
		m.steps = append(m.steps, stepFunc{
			name: cmsProv.Name(),
			run: func(ctx context.Context, client *http.Client) error {
				items, err := cmsProv.FetchCMS(ctx, client)
				if err != nil {
					return err
				}
				m.cmsCache = items
				return nil
			},
		})

		vdProv := NewTISVFreewayVDProvider()
		m.steps = append(m.steps, stepFunc{
			name: vdProv.Name(),
			run: func(ctx context.Context, client *http.Client) error {
				items, err := vdProv.FetchVD(ctx, client)
				if err != nil {
					return err
				}
				m.vdCache = items
				return nil
			},
		})
		return m
	}

	for _, p := range providers {
		prov := p
		m.steps = append(m.steps, stepFunc{
			name: prov.Name(),
			run: func(ctx context.Context, client *http.Client) error {
				items, err := prov.Fetch(ctx, client)
				if err != nil {
					return err
				}
				m.byProvider[prov.Name()] = items
				return nil
			},
		})
	}
	return m
}

// Step 由主迴圈幀調度器定頻呼叫：每次輪詢 1 個來源（循環輪替），單次短逾時避免長時間阻塞主迴圈。
func (m *Manager) Step(ctx context.Context) {
	if len(m.steps) == 0 || ctx.Err() != nil {
		return
	}
	st := m.steps[m.nextIdx]
	m.nextIdx = (m.nextIdx + 1) % len(m.steps)

	pCtx, cancel := context.WithTimeout(ctx, 4*time.Second)
	err := st.run(pCtx, m.client)
	cancel()
	if err != nil {
		log.Printf("[traffic] %s 略過（可能離線或逾時）: %v", st.name, err)
		return
	}
	m.lastSync = time.Now()
}

// Snapshot 回傳所有尚未過期（TTL 內）的即時路況事件列表。
func (m *Manager) Snapshot() []types.TrafficIncident {
	if len(m.byProvider) == 0 {
		return nil
	}
	now := time.Now()
	var active []types.TrafficIncident
	for _, list := range m.byProvider {
		for _, inc := range list {
			if now.Before(inc.ExpiresAt) {
				active = append(active, inc)
			}
		}
	}
	return active
}

// SnapshotCMS 回傳所有尚未過期的獨立 CMS 看板訊息。
func (m *Manager) SnapshotCMS() []types.CMSMessage {
	if len(m.cmsCache) == 0 {
		return nil
	}
	now := time.Now()
	var active []types.CMSMessage
	for _, item := range m.cmsCache {
		if now.Before(item.ExpiresAt) {
			active = append(active, item)
		}
	}
	return active
}

// SnapshotVD 回傳所有尚未過期的獨立 VD 車流偵測資料。
func (m *Manager) SnapshotVD() []types.VDReading {
	if len(m.vdCache) == 0 {
		return nil
	}
	now := time.Now()
	var active []types.VDReading
	for _, item := range m.vdCache {
		if now.Before(item.ExpiresAt) {
			active = append(active, item)
		}
	}
	return active
}

// SnapshotBundle 一次打包所有有效即時路況事件、CMS 看板與 VD 車流快照。
func (m *Manager) SnapshotBundle() types.TrafficSnapshot {
	return types.TrafficSnapshot{
		Incidents: m.Snapshot(),
		CMS:       m.SnapshotCMS(),
		VD:        m.SnapshotVD(),
	}
}

// Count 回傳目前有效即時資料總筆數（事件 + CMS + VD，供 Params 狀態回報使用）。
func (m *Manager) Count() int {
	b := m.SnapshotBundle()
	return len(b.Incidents) + len(b.CMS) + len(b.VD)
}
