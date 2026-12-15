@0xd8f1c7a49b2e5511;

# =============================================================================
# CandyPilot osm_mapd Cap'n Proto 介面規格（對齊 CandyPilot 現有 LiveMapDataSP）
# Author: Candy
#
# 使用說明：
# 1. gpsLocationIns 沿用 openpilot 標準 GpsLocationData 欄位結構。
# 2. LiveMapDataSP 完全保留 CandyPilot 既有欄位 @0 ~ @5（含 roadName @5），
#    並從 @6 起依序向後相容擴充彎道速限、紅綠燈、停止牌、測速照相、即時路況與曲率。
# 3. 直接將下方 @6 ~ @26 貼入 CandyPilot 的 cereal/custom.capnp（或 log.capnp）
#    之 struct LiveMapDataSP @0xf416ec09499d9d19 中，執行 `scons -u cereal/` 即可。
# =============================================================================

struct LiveMapDataSP @0xf416ec09499d9d19 {
  # --- CandyPilot 既有欄位（保持編號與名稱完全不變） ---
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;                  # 當前道路速限 (m/s)
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;             # 下一個速限 (m/s)
  speedLimitAheadDistance @4 :Float32;     # 距離下一個速限之距離 (m)
  roadName @5 :Text;                       # 當前道路名稱

  # --- CandyPilot osm_mapd 擴充欄位（@6 起向後相容追加） ---
  turnSpeedLimitValid @6 :Bool;
  turnSpeedLimit @7 :Float32;              # 前方彎道建議車速 (m/s)
  turnSpeedLimitEndDistance @8 :Float32;   # 彎道結束距離 (m)
  turnSpeedLimitSign @9 :Int8;             # 彎道方向 (+1 左彎, -1 右彎, 0 直線)

  trafficLightAheadValid @10 :Bool;
  trafficLightAheadDistance @11 :Float32;  # 前方最近紅綠燈距離 (m)

  stopSignAheadValid @12 :Bool;
  stopSignAheadDistance @13 :Float32;      # 前方最近停止牌距離 (m)

  speedCameraAheadValid @14 :Bool;
  speedCameraAheadDistance @15 :Float32;   # 前方最近測速照相距離 (m)
  speedCameraAheadSpeedLimit @16 :Float32; # 測速點速限 (m/s)
  speedCameraAheadType @17 :UInt8;         # 0=未知, 1=固定測速, 2=區間測速, 3=闖紅燈/科技執法

  trafficIncidentAheadValid @18 :Bool;
  trafficIncidentAheadDistance @19 :Float32; # 前方最近即時路況事件距離 (m)
  trafficIncidentAheadType @20 :Text;        # 事件類別（如 事故/壅塞/施工/掉落物）
  trafficLiveSpeedMps @21 :Float32;          # 公開即時路況路段車速 (m/s, 0=無資料)

  currentCurvature @22 :Float32;             # 當前點位曲率 (1/m, 正=左彎, 負=右彎)
  maxUpcomingCurvature @23 :Float32;         # 前方掃描區間內最大絕對曲率 (1/m)
  upcomingCurvatures @24 :List(Float32);     # 前方等距取樣曲率陣列 (1/m)
  upcomingCurvatureDistances @25 :List(Float32); # 對應距離陣列 (m)

  ref @26 :Text;                             # 道路編號（如 國1、台61）
}
