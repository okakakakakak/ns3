//共通設定・データ定義
#include "sim-config.h"

namespace ns3
{
namespace lrwpan
{

NodeContainer nodes;
NodeContainer coordinators;

// 親機座標（Step 1-A では 50m×50m 3親機を維持し、地上高 z = 1.5m を導入）
const Vector COORD_POS[NUM_COORDINATORS] = {
    Vector(0.0, 0.0, COORD_HEIGHT_M),
    Vector(50.0, 0.0, COORD_HEIGHT_M),
    Vector(25.0, 50.0, COORD_HEIGHT_M)
};

// 物理層シャドウイング設定（RandomPropagationLossModel で正規分布 N(0, sigma^2) を適用）
bool g_enablePhyShadowing = true;
double g_shadowingStdDb = 3.0;
bool g_verifyLinks = true;
double g_somTriggerTime = 12.0;

// SOMハイパーパラメータおよび改良機能のON/OFFスイッチ
int g_somIterations = 20;
double g_somLearningRate = 0.4;
double g_somNeighborRange = 12.0; // ガウシアン重みの基準幅 σ_g [m]（旧SOM時は近傍半径）
bool g_enableBiasCorrection = true;
bool g_enableDomainClamp = true;
bool g_enableWeightedSom = true;

// シミュレーション評価用のグローバル変数
std::string g_csvFileName;
bool g_enablePcap = false; // 検証効率化のため既定false（必要時 --enablePcap=true）
uint32_t g_associatedNodes = 0;
double g_lastAssociationTime = 0.0;
uint32_t g_totalTxPackets = 0;

uint32_t g_positionSamples = 0;
uint32_t g_lateRetryNodes = 0;
double g_totalRawPositionError = 0.0;
double g_totalClampedPositionError = 0.0;
double g_totalSomPositionError = 0.0;

double g_firstAssocScheduleTime = -1.0;
double g_lastAssocConfirmTime = 0.0;

std::map<uint32_t, uint32_t> g_nodeRetryCounts;

bool g_somExecuted[NUM_COORDINATORS] = {false, false, false};
std::map<uint32_t, bool> g_nodeIsAssociated;
std::map<int, uint16_t> g_coorNextShortAddress;

std::map<int, std::map<uint32_t, NodeCacheInfo>> g_coordinatorCaches;
std::map<uint32_t, std::map<Mac16Address, AnchorData>> g_nodeKnownAnchors;
std::map<uint32_t, NodeContext> g_nodeContexts;

} // namespace lrwpan
} // namespace ns3