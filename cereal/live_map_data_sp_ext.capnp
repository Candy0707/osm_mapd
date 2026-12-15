@0xd8f1c7a49b2e5511;

# =============================================================================
# CandyPilot osm_mapd Cap'n Proto 介面規格（沿用 sunnypilot liveMapDataSP）
# Author: Candy
#
# 使用說明：
# 1. gpsLocationIns 沿用 openpilot 標準 GpsLocationData 欄位結構。
# 2. LiveMapDataSP 保留上游 sunnypilot 原有欄位（@0 ~ @18），
#    並於尾端向後相容擴充紅綠燈、停止牌、測速照相、即時路況與曲率陣列。
# 3. 整合至 CandyPilot 時，請核對 cereal/custom.capnp 中 LiveMapDataSP
#    既有的最後欄位編號，將下方 @19 起之擴充欄位接續其後即可。
# =============================================================================

struct LiveMapDataSP {
  # --- 上游 sunnypilot 標準欄位（保持相容） ---
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;                  # 當前道路速限 (m/s)
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;             # 下一個速限 (m/s)
  speedLimitAheadDistance @4 :Float32;     # 距離下一個速限之距離 (m)

  turnSpeedLimitValid @5 :Bool;
  turnSpeedLimit @6 :Float32;              # 前方彎道建議車速 (m/s)
  turnSpeedLimitEndDistance @7 :Float32;   # 彎道結束距離 (m)
  turnSpeedLimitSign @8 :Int8;             # 彎道方向 (+1 左彎, -1 右彎, 0 直線)

  lastGpsTimestamp @9 :Int64;              # 最後處理之 gpsLocationIns 時間戳 (ms)
  lastGpsLatitude @10 :Float64;            # 緯度 (deg)
  lastGpsLongitude @11 :Float64;           # 經度 (deg)
  lastGpsSpeed @12 :Float32;               # 車速 (m/s)
  lastGpsBearingDeg @13 :Float32;          # 航向角 (deg, 0=正北, 順時針)
  lastGpsAccuracy @14 :Float32;            # 水平精度 (m)
  lastGpsBearingAccuracyDeg @15 :Float32;  # 航向精度 (deg)

  currentRoadName @16 :Text;               # 當前道路名稱
  ref @17 :Text;                           # 道路編號（如 國1、台61）
  dataType @18 :DataType;                  # 資料來源狀態

  enum DataType {
    default @0;
    offline @1;
    online @2;
  }

  # --- CandyPilot osm_mapd 擴充欄位（向後相容追加） ---
  trafficLightAheadValid @19 :Bool;
  trafficLightAheadDistance @20 :Float32;  # 前方最近紅綠燈距離 (m)

  stopSignAheadValid @21 :Bool;
  stopSignAheadDistance @22 :Float32;      # 前方最近停止牌距離 (m)

  speedCameraAheadValid @23 :Bool;
  speedCameraAheadDistance @24 :Float32;   # 前方最近測速照相距離 (m)
  speedCameraAheadSpeedLimit @25 :Float32; # 測速點速限 (m/s)
  speedCameraAheadType @26 :UInt8;         # 0=未知, 1=固定測速, 2=區間測速, 3=闖紅燈/科技執法

  trafficIncidentAheadValid @27 :Bool;
  trafficIncidentAheadDistance @28 :Float32; # 前方最近即時路況事件距離 (m)
  trafficIncidentAheadType @29 :Text;        # 事件類別（如 事故/壅塞/施工/掉落物）
  trafficLiveSpeedMps @30 :Float32;          # 公開即時路況路段車速 (m/s, 0=無資料)

  currentCurvature @31 :Float32;             # 當前點位曲率 (1/m, 正=左彎, 負=右彎)
  maxUpcomingCurvature @32 :Float32;         # 前方掃描區間內最大絕對曲率 (1/m)
  upcomingCurvatures @33 :List(Float32);     # 前方等距取樣曲率陣列 (1/m)
  upcomingCurvatureDistances @34 :List(Float32); # 對應距離陣列 (m)
}
