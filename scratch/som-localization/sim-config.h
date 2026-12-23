#ifndef SOM_LOCALIZATION_SIM_CONFIG_H
#define SOM_LOCALIZATION_SIM_CONFIG_H

#include "ns3/core-module.h"
#include "ns3/lr-wpan-module.h"
#include "ns3/network-module.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <string>

namespace ns3
{
namespace lrwpan
{

extern NodeContainer nodes;
extern NodeContainer coordinators;

// ==========================================
// 物理層パラメータ定数（Step 1-A 改変：ns-3標準 TwoRayGround + Random モデル）
// ※旧実装コメント保持：
//   電波伝搬モデルの環境定数（旧版では LogDistance: n = 3.0, ENV_TX_POWER = 0.0, ENV_REF_LOSS = 40.0）
//   Step 1-A（方式Bカスタム版）では高さ別指数(2.6/3.2/3.8)と利得(+3dBi/0dBi)を自作モデルで実装していたが、
//   本版では植生等を無視した平坦屋外空間を想定し、ns-3標準の TwoRayGroundPropagationLossModel +
//   RandomPropagationLossModel（等方アンテナ 0dBi, SystemLoss=1.0）へ置き換える
// ==========================================
static constexpr uint32_t CHANNEL_NUM = 11;
static constexpr double CARRIER_FREQ_HZ = 2.405e9; // IEEE 802.15.4 Ch 11 中心周波数 (2.405 GHz)
static constexpr double SPEED_OF_LIGHT_MPS = 299792458.0;
static constexpr double WAVELENGTH_M = SPEED_OF_LIGHT_MPS / CARRIER_FREQ_HZ;
static const double PI_VAL = std::acos(-1.0);
static constexpr double TWO_RAY_MIN_DIST_M = 0.5;
static constexpr double TWO_RAY_SYSTEM_LOSS = 1.0;

static constexpr double COORD_HEIGHT_M = 1.5;
static constexpr double CHILD_HEIGHT_M = 0.15;
static constexpr double COORD_TX_POWER_DBM = 10.0;
static constexpr double CHILD_TX_POWER_DBM = 0.0;
static constexpr double RX_SENSITIVITY_DBM = -95.0;

static constexpr int NUM_COORDINATORS = 3;

// 親機座標（Step 1-A では 50m×50m 3親機を維持し、地上高 z = 1.5m を導入）
extern const Vector COORD_POS[NUM_COORDINATORS];

// 物理層シャドウイング設定（RandomPropagationLossModel で正規分布 N(0, sigma^2) を適用）
extern bool g_enablePhyShadowing;
extern double g_shadowingStdDb;
extern bool g_verifyLinks;
extern double g_somTriggerTime;

// SOMハイパーパラメータおよび改良機能のON/OFFスイッチ
extern int g_somIterations;
extern double g_somLearningRate;
extern double g_somNeighborRange; // ガウシアン重みの基準幅 σ_g [m]（旧SOM時は近傍半径）
extern bool g_enableBiasCorrection;
extern bool g_enableDomainClamp;
extern bool g_enableWeightedSom;

// ==========================================
// 【カプセル化】各ノードのローカルメモリ
// ==========================================
struct NodeLocalState : public SimpleRefCount<NodeLocalState>
{
    std::map<Mac16Address, int8_t> rssiTable;
};

// シミュレーション評価用のグローバル変数
extern std::string g_csvFileName;
extern bool g_enablePcap; // 検証効率化のため既定false（必要時 --enablePcap=true）
extern uint32_t g_associatedNodes;
extern double g_lastAssociationTime;
extern uint32_t g_totalTxPackets;

extern uint32_t g_positionSamples;
extern uint32_t g_lateRetryNodes;
extern double g_totalRawPositionError;
extern double g_totalClampedPositionError;
extern double g_totalSomPositionError;

extern double g_firstAssocScheduleTime;
extern double g_lastAssocConfirmTime;

extern std::map<uint32_t, uint32_t> g_nodeRetryCounts;
static constexpr uint32_t MAX_APP_RETRIES = 5;

extern bool g_somExecuted[NUM_COORDINATORS];
extern std::map<uint32_t, bool> g_nodeIsAssociated;
extern std::map<int, uint16_t> g_coorNextShortAddress;

// ==========================================
// パケット定義・キャッシュ構造体
// ==========================================

struct AnchorInfoMessage
{
    uint8_t msgType;
    int anchorId;
    double x;
    double y;
    uint8_t macAddr[2];
};

// 親機側でバイアス補正・距離重み付けを行うため、各アンカーまでの推定距離 d[3] を含める
struct NodeReportMessage
{
    uint8_t msgType;
    uint32_t nodeId;
    double x;
    double y;
    double distToAnchor[NUM_COORDINATORS];
    int targetAnchorIndex;
};

struct ScheduleCommandMessage
{
    uint8_t msgType;
    uint32_t targetNodeId;
    double delayMilliseconds;
};

struct NodeCacheInfo
{
    Vector rawPos;
    double distToAnchor[NUM_COORDINATORS];
    Mac16Address shortAddr;
    int anchorId;
};
extern std::map<int, std::map<uint32_t, NodeCacheInfo>> g_coordinatorCaches;

struct AnchorData
{
    int id;
    Vector pos;
};
extern std::map<uint32_t, std::map<Mac16Address, AnchorData>> g_nodeKnownAnchors;

struct NodeContext
{
    Ptr<LrWpanNetDevice> device;
    MlmeAssociateRequestParams assocParams;
    Vector actualPosition;
    Vector rawPos;
    int anchorId;
    EventId scheduleTimeoutEvent;
};
extern std::map<uint32_t, NodeContext> g_nodeContexts;

} // namespace lrwpan
} // namespace ns3

#endif // SOM_LOCALIZATION_SIM_CONFIG_H