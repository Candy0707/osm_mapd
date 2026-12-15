// Package traffic 實作車機端免金鑰公開即時路況引擎。
// 本模組採單執行緒幀調度輪詢（無獨立背景執行緒、無 Mutex 鎖）：
// 由主迴圈依固定幀距呼叫 Step(ctx)，每次輪詢 1 個公開來源並合併至記憶體快取（搭配 TTL 自動過期），
// 確保無網路時快速逾時降級且絕不發生鎖死。
// Author: Candy
package traffic

import (
	"context"
	"log"
	"net/http"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

// Provider 定義可插拔的免金鑰公開即時路況來源介面。
type Provider interface {
	Name() string
	Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error)
}

// Manager 管理多個公開路況來源的幀調度輪詢與 TTL 快取（單執行緒無鎖）。
type Manager struct {
	providers  []Provider
	nextIdx    int
	client     *http.Client
	byProvider map[string][]types.TrafficIncident
	lastSync   time.Time
}

// NewManager 建立即時路況管理器（預設載入台灣免金鑰警廣雙來源 + 高公局 1968 LiveEvents / 1min / CMS / News / VD）。
func NewManager(providers ...Provider) *Manager {
	if len(providers) == 0 {
		providers = []Provider{
			NewPBSTaiwanProvider(),
			NewTISVFreewayTaiwanProvider(),
			NewTISV1MinIncidentProvider(),
			NewTISVFreewayCMSProvider(),
			NewTISVNewsProvider(),
			NewTISVFreewayVDProvider(),
		}
	}
	return &Manager{
		providers:  providers,
		byProvider: make(map[string][]types.TrafficIncident, len(providers)),
		client: &http.Client{
			Timeout: 4 * time.Second,
		},
	}
}

// Step 由主迴圈幀調度器定頻呼叫：每次輪詢 1 個來源（循環輪替），單次短逾時避免長時間阻塞主迴圈。
func (m *Manager) Step(ctx context.Context) {
	if len(m.providers) == 0 || ctx.Err() != nil {
		return
	}
	p := m.providers[m.nextIdx]
	m.nextIdx = (m.nextIdx + 1) % len(m.providers)

	pCtx, cancel := context.WithTimeout(ctx, 4*time.Second)
	items, err := p.Fetch(pCtx, m.client)
	cancel()
	if err != nil {
		log.Printf("[traffic] %s 略過（可能離線或逾時）: %v", p.Name(), err)
		return
	}
	m.byProvider[p.Name()] = items
	m.lastSync = time.Now()
}

// Snapshot 回傳所有尚未過期（TTL 內）的即時路況事件列表，供主迴圈直接讀取。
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

// Count 回傳目前有效即時路況件數（供 Params 狀態回報使用）。
func (m *Manager) Count() int {
	return len(m.Snapshot())
}
