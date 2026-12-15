// Package traffic 實作車機端免金鑰公開即時路況引擎。
// 採用背景協程定時拉取（預設 120 秒；VDLive 內部節流為 300 秒）+ 記憶體唯讀快照 + TTL 自動過期，
// 確保無網路時零阻塞、優雅降級，且絕不影響 10 Hz 離線地圖匹配效能。
// Author: Candy
package traffic

import (
	"context"
	"log"
	"net/http"
	"sync"
	"time"

	"github.com/Candy0707/osm_mapd/internal/types"
)

// Provider 定義可插拔的免金鑰公開即時路況來源介面。
type Provider interface {
	Name() string
	Fetch(ctx context.Context, client *http.Client) ([]types.TrafficIncident, error)
}

// Manager 管理多個公開路況來源的背景輪詢與執行緒安全快照。
type Manager struct {
	providers    []Provider
	pollInterval time.Duration
	client       *http.Client

	mu        sync.RWMutex
	incidents []types.TrafficIncident
	lastSync  time.Time
}

// NewManager 建立即時路況管理器（預設載入台灣免金鑰警廣雙來源 + 高公局 1968 LiveEvents / 1min / CMS / News / VD）。
func NewManager(pollInterval time.Duration, providers ...Provider) *Manager {
	if pollInterval < 30*time.Second {
		pollInterval = 120 * time.Second
	}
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
		providers:    providers,
		pollInterval: pollInterval,
		client: &http.Client{
			Timeout: 25 * time.Second,
		},
	}
}

// Start 在獨立 goroutine 啟動定期拉取，直到 ctx 取消。
func (m *Manager) Start(ctx context.Context) {
	go func() {
		// 啟動後先嘗試拉取一次（若當下無網路則靜默略過）
		m.pollOnce(ctx)

		ticker := time.NewTicker(m.pollInterval)
		defer ticker.Stop()

		for {
			select {
			case <-ctx.Done():
				return
			case <-ticker.C:
				m.pollOnce(ctx)
			}
		}
	}()
}

// Snapshot 回傳尚未過期（TTL 內）的即時路況事件列表，供 10 Hz 主迴圈零阻塞讀取。
func (m *Manager) Snapshot() []types.TrafficIncident {
	now := time.Now()
	m.mu.RLock()
	defer m.mu.RUnlock()

	if len(m.incidents) == 0 {
		return nil
	}
	active := make([]types.TrafficIncident, 0, len(m.incidents))
	for _, inc := range m.incidents {
		if now.Before(inc.ExpiresAt) {
			active = append(active, inc)
		}
	}
	return active
}

// Count 回傳目前有效即時路況件數（供 Params 狀態回報使用）。
func (m *Manager) Count() int {
	return len(m.Snapshot())
}

func (m *Manager) pollOnce(ctx context.Context) {
	var merged []types.TrafficIncident
	successAny := false

	for _, p := range m.providers {
		pCtx, cancel := context.WithTimeout(ctx, 30*time.Second)
		items, err := p.Fetch(pCtx, m.client)
		cancel()
		if err != nil {
			// 車機行駛於無訊號路段屬常態，僅記錄輕量日誌不報警
			log.Printf("[traffic] %s 略過（可能離線或逾時）: %v", p.Name(), err)
			continue
		}
		successAny = true
		merged = append(merged, items...)
	}

	if successAny {
		m.mu.Lock()
		m.incidents = merged
		m.lastSync = time.Now()
		m.mu.Unlock()
	}
}
