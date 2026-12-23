// Package updater 負責從 GitHub Releases 下載 manifest.json、比對版本與 SHA256，
// 並以原子目錄切換方式安全更新每週 OSM 區域圖資與每日測速照相資料庫。
// Author: Candy
package updater

import (
	"archive/tar"
	"compress/gzip"
	"context"
	"crypto/sha256"
	"encoding/hex"
	"encoding/json"
	"fmt"
	"io"
	"log"
	"net/http"
	"os"
	"path/filepath"
	"strings"
	"time"
)

// ArtifactEntry 對應 manifest.json 中的單一區域圖資或測速包描述。
type ArtifactEntry struct {
	RegionID    string `json:"region_id"`
	Filename    string `json:"filename"`
	DownloadURL string `json:"download_url"`
	SHA256      string `json:"sha256"`
	SizeBytes   int64  `json:"size_bytes"`
	Version     string `json:"version"`
}

// Manifest 對應 GitHub Releases 上的 manifest.json / cameras-manifest.json。
type Manifest struct {
	SchemaVersion int             `json:"schema_version"`
	GeneratedAt   string          `json:"generated_at"`
	ReleaseTag    string          `json:"release_tag"`
	Artifacts     []ArtifactEntry `json:"artifacts"`
}

// Updater 管理車機端背景自動更新。
type Updater struct {
	GithubRepo  string
	DataRootDir string // 預設 /data/osm_mapd
	OnUpdated   func() // 更新成功後觸發 TileLoader.Invalidate()
	client      *http.Client
}

// NewUpdater 建立 GitHub Releases 自動更新器。
func NewUpdater(githubRepo, dataRootDir string, onUpdated func()) *Updater {
	if githubRepo == "" {
		githubRepo = "Candy0707/osm_mapd"
	}
	if dataRootDir == "" {
		dataRootDir = "/data/osm_mapd"
	}
	return &Updater{
		GithubRepo:  githubRepo,
		DataRootDir: dataRootDir,
		OnUpdated:   onUpdated,
		client:      &http.Client{Timeout: 10 * time.Minute},
	}
}

// SyncRegion 同時檢查並更新指定區域的每週 OSM 地圖與每日測速照相包。
// 若兩者皆因離線或網路錯誤無法檢查，回傳非 nil 錯誤供主迴圈於短週期重試。
func (u *Updater) SyncRegion(ctx context.Context, regionID string) error {
	var updated bool
	var roadsErr, camErr error

	// 1. 檢查每週 OSM 地圖（Release Tag: maps-latest）
	mapsManifestURL := fmt.Sprintf("https://github.com/%s/releases/download/maps-latest/manifest.json", u.GithubRepo)
	if changed, err := u.syncArtifact(ctx, mapsManifestURL, regionID, "roads"); err != nil {
		roadsErr = err
		log.Printf("[updater] OSM 地圖檢查略過: %v", err)
	} else if changed {
		updated = true
	}

	// 2. 檢查每日測速照相（Release Tag: cameras-latest）
	camManifestURL := fmt.Sprintf("https://github.com/%s/releases/download/cameras-latest/cameras-manifest.json", u.GithubRepo)
	if changed, err := u.syncArtifact(ctx, camManifestURL, regionID, "cameras"); err != nil {
		camErr = err
		log.Printf("[updater] 測速照相檢查略過: %v", err)
	} else if changed {
		updated = true
	}

	if updated && u.OnUpdated != nil {
		u.OnUpdated()
	}
	if roadsErr != nil && camErr != nil {
		return fmt.Errorf("roads: %v; cameras: %v", roadsErr, camErr)
	}
	return nil
}

func (u *Updater) syncArtifact(ctx context.Context, manifestURL, regionID, kind string) (bool, error) {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, manifestURL, nil)
	if err != nil {
		return false, err
	}
	resp, err := u.client.Do(req)
	if err != nil {
		return false, err
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return false, fmt.Errorf("manifest HTTP %d", resp.StatusCode)
	}

	var manifest Manifest
	if err := json.NewDecoder(resp.Body).Decode(&manifest); err != nil {
		return false, err
	}

	var target *ArtifactEntry
	for i := range manifest.Artifacts {
		if manifest.Artifacts[i].RegionID == regionID {
			target = &manifest.Artifacts[i]
			break
		}
	}
	if target == nil {
		return false, fmt.Errorf("manifest 中找不到區域 %s", regionID)
	}

	// 比對本地已安裝版本之 SHA256
	activeDir := filepath.Join(u.DataRootDir, kind)
	shaMarker := filepath.Join(activeDir, ".sha256")
	if localSHA, err := os.ReadFile(shaMarker); err == nil {
		if strings.TrimSpace(string(localSHA)) == strings.TrimSpace(target.SHA256) {
			return false, nil // 已是最新版本
		}
	}

	log.Printf("[updater] 發現新版 %s (%s, version=%s)，開始下載...", kind, regionID, target.Version)
	stagingRoot := filepath.Join(u.DataRootDir, "staging")
	if err := os.MkdirAll(stagingRoot, 0o755); err != nil {
		return false, err
	}
	tmpTar := filepath.Join(stagingRoot, target.Filename)
	if err := u.downloadAndVerify(ctx, target.DownloadURL, tmpTar, target.SHA256); err != nil {
		return false, err
	}

	// 解壓縮至全新暫存目錄，再以原子 rename 切換，防止斷電損壞舊資料
	extractDir := filepath.Join(stagingRoot, fmt.Sprintf("%s_%d", kind, time.Now().Unix()))
	if err := extractTarGz(tmpTar, extractDir); err != nil {
		_ = os.RemoveAll(extractDir)
		return false, err
	}
	_ = os.WriteFile(filepath.Join(extractDir, ".sha256"), []byte(target.SHA256), 0o644)

	backupDir := activeDir + ".old"
	_ = os.RemoveAll(backupDir)
	if _, err := os.Stat(activeDir); err == nil {
		if err := os.Rename(activeDir, backupDir); err != nil {
			return false, err
		}
	}
	if err := os.Rename(extractDir, activeDir); err != nil {
		// 若切換失敗，立即還原舊版
		_ = os.Rename(backupDir, activeDir)
		return false, err
	}
	_ = os.RemoveAll(backupDir)
	_ = os.Remove(tmpTar)

	log.Printf("[updater] %s (%s) 更新完成！", kind, regionID)
	return true, nil
}

func (u *Updater) downloadAndVerify(ctx context.Context, url, destPath, expectedSHA string) error {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, url, nil)
	if err != nil {
		return err
	}
	resp, err := u.client.Do(req)
	if err != nil {
		return err
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return fmt.Errorf("download HTTP %d", resp.StatusCode)
	}

	f, err := os.Create(destPath)
	if err != nil {
		return err
	}
	defer f.Close()

	hasher := sha256.New()
	if _, err := io.Copy(io.MultiWriter(f, hasher), resp.Body); err != nil {
		return err
	}

	actualSHA := hex.EncodeToString(hasher.Sum(nil))
	if expectedSHA != "" && !strings.EqualFold(actualSHA, strings.TrimSpace(expectedSHA)) {
		return fmt.Errorf("SHA256 校驗失敗: got=%s want=%s", actualSHA, expectedSHA)
	}
	return nil
}

func extractTarGz(tarGzPath, destDir string) error {
	if err := os.MkdirAll(destDir, 0o755); err != nil {
		return err
	}
	f, err := os.Open(tarGzPath)
	if err != nil {
		return err
	}
	defer f.Close()

	gzr, err := gzip.NewReader(f)
	if err != nil {
		return err
	}
	defer gzr.Close()

	tr := tar.NewReader(gzr)
	for {
		hdr, err := tr.Next()
		if err == io.EOF {
			break
		}
		if err != nil {
			return err
		}
		// 防止 Zip Slip 路徑穿越攻擊
		cleanName := filepath.Clean(hdr.Name)
		if strings.HasPrefix(cleanName, "..") || filepath.IsAbs(cleanName) {
			continue
		}
		outPath := filepath.Join(destDir, cleanName)
		if hdr.Typeflag == tar.TypeDir {
			if err := os.MkdirAll(outPath, 0o755); err != nil {
				return err
			}
			continue
		}
		if err := os.MkdirAll(filepath.Dir(outPath), 0o755); err != nil {
			return err
		}
		outFile, err := os.Create(outPath)
		if err != nil {
			return err
		}
		if _, err := io.Copy(outFile, tr); err != nil {
			_ = outFile.Close()
			return err
		}
		_ = outFile.Close()
	}
	return nil
}
