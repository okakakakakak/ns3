#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/lr-wpan-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <sstream>
#include <vector>

// ==========================================
// 【Step 1-A】方式B：高さ・リンク種別カスタム伝搬損失モデル
// ==========================================
namespace ns3
{

class AgriculturalLinkLossModel : public PropagationLossModel
{
  public:
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::AgriculturalLinkLossModel")
                                .SetParent<PropagationLossModel>()
                                .SetGroupName("Propagation")
                                .AddConstructor<AgriculturalLinkLossModel>();
        return tid;
    }

    AgriculturalLinkLossModel()
        : m_refLossDb(40.2),
          m_coordHeightThresholdM(0.8),
          m_coordGainDb(3.0),
          m_childGainDb(0.0),
          m_expC2C(2.6),
          m_sigC2C(2.5),
          m_expC2N(3.2),
          m_sigC2N(3.0),
          m_expN2N(3.8),
          m_sigN2N(3.5),
          m_enableShadowing(true),
          m_enableTxCheckLog(false),
          m_loggedCoordTx(false),
          m_loggedChildTx(false)
    {
        m_shadowRng = CreateObject<NormalRandomVariable>();
    }

    void SetEnableShadowing(bool enable) { m_enableShadowing = enable; }
    void SetEnableTxCheckLog(bool enable) { m_enableTxCheckLog = enable; }
    void SetSigmaC2N(double sigmaDb) { m_sigC2N = sigmaDb; }
    void SetRefLossDb(double refLossDb) { m_refLossDb = refLossDb; }

    double GetExponentC2N() const { return m_expC2N; }
    double GetSigmaC2N() const { return m_enableShadowing ? m_sigC2N : 0.0; }

  private:
    double DoCalcRxPower(double txPowerDbm,
                         Ptr<MobilityModel> a,
                         Ptr<MobilityModel> b) const override
    {
        bool txIsCoord = (a->GetPosition().z >= m_coordHeightThresholdM);
        bool rxIsCoord = (b->GetPosition().z >= m_coordHeightThresholdM);

        double gt = txIsCoord ? m_coordGainDb : m_childGainDb;
        double gr = rxIsCoord ? m_coordGainDb : m_childGainDb;

        double n = m_expC2N;
        double sigma = m_sigC2N;
        if (txIsCoord && rxIsCoord)
        {
            n = m_expC2C;
            sigma = m_sigC2C;
        }
        else if (!txIsCoord && !rxIsCoord)
        {
            n = m_expN2N;
            sigma = m_sigN2N;
        }

        if (m_enableTxCheckLog)
        {
            if (txIsCoord && !m_loggedCoordTx)
            {
                m_loggedCoordTx = true;
                std::cout << "[PHY-CHECK] Observed Coordinator TX power = " << txPowerDbm
                          << " dBm (Gt=" << gt << " dBi, z=" << a->GetPosition().z << " m)\n";
            }
            else if (!txIsCoord && !m_loggedChildTx)
            {
                m_loggedChildTx = true;
                std::cout << "[PHY-CHECK] Observed Child TX power       = " << txPowerDbm
                          << " dBm (Gt=" << gt << " dBi, z=" << a->GetPosition().z << " m)\n";
            }
        }

        double dist = std::max(a->GetDistanceFrom(b), 1.0);
        double pathLossDb = m_refLossDb + 10.0 * n * std::log10(dist);
        double shadowDb = 0.0;
        if (m_enableShadowing && sigma > 0.0)
        {
            shadowDb = m_shadowRng->GetValue(0.0, sigma * sigma);
        }

        return txPowerDbm + gt + gr - pathLossDb + shadowDb;
    }

    int64_t DoAssignStreams(int64_t stream) override
    {
        m_shadowRng->SetStream(stream);
        return 1;
    }

    double m_refLossDb;
    double m_coordHeightThresholdM;
    double m_coordGainDb;
    double m_childGainDb;
    double m_expC2C;
    double m_sigC2C;
    double m_expC2N;
    double m_sigC2N;
    double m_expN2N;
    double m_sigN2N;
    bool m_enableShadowing;
    bool m_enableTxCheckLog;
    mutable bool m_loggedCoordTx;
    mutable bool m_loggedChildTx;
    Ptr<NormalRandomVariable> m_shadowRng;
};

NS_OBJECT_ENSURE_REGISTERED(AgriculturalLinkLossModel);

} // namespace ns3

using namespace ns3;
using namespace ns3::lrwpan;

NodeContainer nodes;
NodeContainer coordinators;

// ==========================================
// 方式B 物理層パラメータ定数
// ==========================================
static const uint32_t CHANNEL_NUM = 11;
static const double COORD_HEIGHT_M = 1.5;
static const double CHILD_HEIGHT_M = 0.15;
static const double COORD_TX_POWER_DBM = 10.0;
static const double CHILD_TX_POWER_DBM = 0.0;
static const double COORD_ANTENNA_GAIN_DB = 3.0;
static const double CHILD_ANTENNA_GAIN_DB = 0.0;
static const double RX_SENSITIVITY_DBM = -95.0;
static const double ENV_REF_LOSS = 40.2;
static const double ENV_EXPONENT_C2N = 3.2;

// 親機座標（Step 1-A では 50m×50m 3親機を維持し、地上高 z = 1.5m を導入）
static const Vector COORD_POS[3] = {
    Vector(0.0, 0.0, COORD_HEIGHT_M),
    Vector(50.0, 0.0, COORD_HEIGHT_M),
    Vector(25.0, 50.0, COORD_HEIGHT_M)
};

// 物理層シャドウイング設定
static bool g_enablePhyShadowing = true;
static double g_sigmaC2N = 3.0;
static bool g_verifyLinks = true;
static double g_somTriggerTime = 12.0;

// 座標補正ハイパーパラメータおよびON/OFFスイッチ
static int g_somIterations = 20;
static double g_somLearningRate = 0.4;
static double g_somNeighborRange = 12.0;
static bool g_enableBiasCorrection = true;
static bool g_enableDomainClamp = true;
static bool g_enableWeightedSom = true;

// ==========================================
// 【カプセル化】各ノードのローカルメモリ
// ==========================================
struct NodeLocalState : public SimpleRefCount<NodeLocalState>
{
    std::map<Mac16Address, int8_t> rssiTable;
};

// シミュレーション評価用のグローバル変数
static std::string g_csvFileName;
static bool g_enablePcap = false; // 検証効率化のため既定false（必要時 --enablePcap=true）
static uint32_t g_associatedNodes = 0;
static double g_lastAssociationTime = 0.0;
static uint32_t g_totalTxPackets = 0;

static uint32_t g_positionSamples = 0;
static uint32_t g_lateRetryNodes = 0;
static double g_totalRawPositionError = 0.0;
static double g_totalClampedPositionError = 0.0;
static double g_totalSomPositionError = 0.0;

static double g_firstAssocScheduleTime = -1.0;
static double g_lastAssocConfirmTime = 0.0;

static std::map<uint32_t, uint32_t> g_nodeRetryCounts;
static const uint32_t MAX_APP_RETRIES = 5;

static bool g_somExecuted[3] = {false, false, false};
static std::map<uint32_t, bool> g_nodeIsAssociated;
static std::map<int, uint16_t> g_coorNextShortAddress;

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
    double distToAnchor[3];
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
    double distToAnchor[3];
    Mac16Address shortAddr;
    int anchorId;
};
static std::map<int, std::map<uint32_t, NodeCacheInfo>> g_coordinatorCaches;

struct AnchorData
{
    int id;
    Vector pos;
};
static std::map<uint32_t, std::map<Mac16Address, AnchorData>> g_nodeKnownAnchors;

struct NodeContext
{
    Ptr<LrWpanNetDevice> device;
    MlmeAssociateRequestParams assocParams;
    Vector actualPosition;
    Vector rawPos;
    int anchorId;
    EventId scheduleTimeoutEvent;
};
static std::map<uint32_t, NodeContext> g_nodeContexts;

// ==========================================
// Step 1-A 検証用：方式Bの4種リンク到達距離チェック
// ==========================================
static void VerifyMethodBLinkBudget()
{
    Ptr<AgriculturalLinkLossModel> testModel = CreateObject<AgriculturalLinkLossModel>();
    testModel->SetEnableShadowing(g_enablePhyShadowing);
    testModel->SetSigmaC2N(g_sigmaC2N);
    testModel->AssignStreams(9999);

    Ptr<ConstantPositionMobilityModel> txMob = CreateObject<ConstantPositionMobilityModel>();
    Ptr<ConstantPositionMobilityModel> rxMob = CreateObject<ConstantPositionMobilityModel>();

    struct LinkSpec
    {
        const char* name;
        double txPower;
        double zTx;
        double zRx;
    };

    LinkSpec specs[4] = {
        {"Coord <-> Coord (1.5m->1.5m) ", COORD_TX_POWER_DBM, COORD_HEIGHT_M, COORD_HEIGHT_M},
        {"Coord ->  Child (1.5m->0.15m)", COORD_TX_POWER_DBM, COORD_HEIGHT_M, CHILD_HEIGHT_M},
        {"Child ->  Coord (0.15m->1.5m)", CHILD_TX_POWER_DBM, CHILD_HEIGHT_M, COORD_HEIGHT_M},
        {"Child <-> Child (0.15->0.15m)", CHILD_TX_POWER_DBM, CHILD_HEIGHT_M, CHILD_HEIGHT_M},
    };

    const double testDists[7] = {15.0, 20.0, 25.0, 30.0, 50.0, 100.0, 150.0};
    const int N_SAMPLES = 1000;

    std::cout << "\n=== [Step 1-A LINK VERIFICATION] Method B Empirical Rx Rate (Rx >= "
              << RX_SENSITIVITY_DBM << " dBm, Shadowing=" << (g_enablePhyShadowing ? "ON" : "OFF")
              << ") ===\n";
    std::cout << std::left << std::setw(31) << "Link Type";
    for (double d : testDists)
    {
        std::ostringstream oss;
        oss << static_cast<int>(d) << "m";
        std::cout << std::right << std::setw(8) << oss.str();
    }
    std::cout << "\n" << std::string(87, '-') << "\n";

    for (const auto& sp : specs)
    {
        std::cout << std::left << std::setw(31) << sp.name;
        for (double d : testDists)
        {
            txMob->SetPosition(Vector(0.0, 0.0, sp.zTx));
            rxMob->SetPosition(Vector(d, 0.0, sp.zRx));
            int ok = 0;
            for (int k = 0; k < N_SAMPLES; ++k)
            {
                double rxDbm = testModel->CalcRxPower(sp.txPower, txMob, rxMob);
                if (rxDbm >= RX_SENSITIVITY_DBM)
                {
                    ok++;
                }
            }
            double pct = (ok * 100.0) / N_SAMPLES;
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(0) << pct << "%";
            std::cout << std::right << std::setw(8) << oss.str();
        }
        std::cout << "\n";
    }
    std::cout << std::string(87, '-') << "\n\n";
}

// ==========================================
// PHY 送信電力・受信感度設定ヘルパ
// ==========================================
static void ApplyPhyConfig(Ptr<LrWpanNetDevice> dev, double txPowerDbm, double rxSensDbm)
{
    //PHY PIB属性 phyTransmitPower を正式更新（チャネル切替等で 0 dBm に戻るのを防止）
    PhyPibAttributes pib;
    int8_t pwrInt = static_cast<int8_t>(std::round(txPowerDbm));
    pib.phyTransmitPower = static_cast<uint8_t>(pwrInt & 0x3F);
    dev->GetPhy()->PlmeSetAttributeRequest(phyTransmitPower, &pib);

    LrWpanSpectrumValueHelper svh;
    Ptr<SpectrumValue> txPsd = svh.CreateTxPowerSpectralDensity(txPowerDbm, CHANNEL_NUM);
    dev->GetPhy()->SetTxPowerSpectralDensity(txPsd);
    dev->GetPhy()->SetRxSensitivity(rxSensDbm);
}

// ==========================================
// 補助関数群（測距・三辺測量・領域制約・バイアス補正）
// ==========================================

static double Distance2d(const Vector& a, const Vector& b)
{
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

// 【Step 1-A 変更】擬似ノイズを削除し、方式Bの物理層実測RSSI（親機→子機）から2D水平距離を逆算
static double EstimateDistanceFromRssi(int8_t rssi)
{
    double rssiAt1m = COORD_TX_POWER_DBM + COORD_ANTENNA_GAIN_DB + CHILD_ANTENNA_GAIN_DB - ENV_REF_LOSS;
    double d3d = std::pow(10.0, (rssiAt1m - static_cast<double>(rssi)) / (10.0 * ENV_EXPONENT_C2N));

    // 親機(1.5m)と子機(0.15m)の高低差 dz = 1.35m を差し引いて水平距離へ変換
    double dz = COORD_HEIGHT_M - CHILD_HEIGHT_M;
    return (d3d > dz) ? std::sqrt(d3d * d3d - dz * dz) : 0.0;
}

// 対数正規シャドウイングによる距離の過大評価バイアスを割り引く係数（方式Bの n=3.2, sigma=3.0dB に対応）
static double GetBiasCorrectionFactor()
{
    if (!g_enableBiasCorrection || !g_enablePhyShadowing || g_sigmaC2N <= 0.0)
    {
        return 1.0;
    }
    double k = (std::log(10.0) / (10.0 * ENV_EXPONENT_C2N)) * g_sigmaC2N;
    return std::exp(-0.5 * k * k);
}

static Vector TrilateratePosition(double d1, double d2, double d3)
{
    double x = (d1 * d1 - d2 * d2 + 2500.0) / 100.0;
    double y = (d1 * d1 - d3 * d3 + 3125.0 - 50.0 * x) / 100.0;
    return Vector(x, y, 0.0);
}

// 線分 AB 上で点 P に最も近い点を返す
static Vector ClosestPointOnSegment(const Vector& p, const Vector& a, const Vector& b)
{
    double abx = b.x - a.x;
    double aby = b.y - a.y;
    double abLenSq = abx * abx + aby * aby;
    if (abLenSq <= 1e-12)
    {
        return a;
    }
    double t = ((p.x - a.x) * abx + (p.y - a.y) * aby) / abLenSq;
    t = std::max(0.0, std::min(1.0, t));
    return Vector(a.x + t * abx, a.y + t * aby, 0.0);
}

// 【領域制約】点 p が三角形 ABC の外にあれば最近傍の辺上へ射影し、押し戻し距離 outClampDist を返す
static Vector ClampToTriangle(const Vector& p, const Vector& a, const Vector& b, const Vector& c, double& outClampDist)
{
    double v0x = c.x - a.x;
    double v0y = c.y - a.y;
    double v1x = b.x - a.x;
    double v1y = b.y - a.y;
    double v2x = p.x - a.x;
    double v2y = p.y - a.y;

    double d00 = v0x * v0x + v0y * v0y;
    double d01 = v0x * v1x + v0y * v1y;
    double d02 = v0x * v2x + v0y * v2y;
    double d11 = v1x * v1x + v1y * v1y;
    double d12 = v1x * v2x + v1y * v2y;

    double denom = d00 * d11 - d01 * d01;
    if (std::abs(denom) > 1e-12)
    {
        double u = (d11 * d02 - d01 * d12) / denom;
        double v = (d00 * d12 - d01 * d02) / denom;
        if (u >= 0.0 && v >= 0.0 && (u + v) <= 1.0)
        {
            outClampDist = 0.0;
            return p;
        }
    }

    Vector q1 = ClosestPointOnSegment(p, a, b);
    Vector q2 = ClosestPointOnSegment(p, b, c);
    Vector q3 = ClosestPointOnSegment(p, c, a);

    double dist1 = Distance2d(p, q1);
    double dist2 = Distance2d(p, q2);
    double dist3 = Distance2d(p, q3);

    Vector best = q1;
    double bestDist = dist1;
    if (dist2 < bestDist)
    {
        best = q2;
        bestDist = dist2;
    }
    if (dist3 < bestDist)
    {
        best = q3;
        bestDist = dist3;
    }

    outClampDist = bestDist;
    return best;
}

static void MacTxCount(std::string context, Ptr<const Packet> packet)
{
    g_totalTxPackets++;
}

// 物理層フック：MAC層へ渡る前に物理層シャドウイング込みの生RSSI(dBm)を記録
static void RecordPdDataIndication(Ptr<NodeLocalState> state, uint32_t nodeId, Ptr<LrWpanMac> mac, uint32_t psduLength, Ptr<Packet> p, uint8_t lqi, int8_t rssi)
{
    LrWpanMacHeader hdr;
    Ptr<Packet> packetCopy = p->Copy();

    if (packetCopy->PeekHeader(hdr))
    {
        if (hdr.GetType() == LrWpanMacHeader::LRWPAN_MAC_BEACON &&
            hdr.GetSrcAddrMode() == LrWpanMacHeader::SHORTADDR)
        {
            Mac16Address srcMac = hdr.GetShortSrcAddr();
            state->rssiTable[srcMac] = rssi;

            // 初回3件だけ実測RSSIと理論RSSI(親機+10dBm想定)を照合
            static int rssiCheckCount = 0;
            if (rssiCheckCount < 3 && g_nodeKnownAnchors[nodeId].count(srcMac))
            {
                rssiCheckCount++;
                int aId = g_nodeKnownAnchors[nodeId][srcMac].id;
                Ptr<MobilityModel> mob = nodes.Get(nodeId)->GetObject<MobilityModel>();
                double d3d = std::max(mob->GetDistanceFrom(coordinators.Get(aId)->GetObject<MobilityModel>()), 1.0);
                double expectedRssi = (COORD_TX_POWER_DBM + COORD_ANTENNA_GAIN_DB + CHILD_ANTENNA_GAIN_DB - ENV_REF_LOSS)
                                      - 10.0 * ENV_EXPONENT_C2N * std::log10(d3d);
                std::cout << "[RSSI-CHECK] Node " << nodeId << " <- Coord " << aId
                          << " (d3d=" << std::fixed << std::setprecision(2) << d3d
                          << "m): actual rssi=" << static_cast<int>(rssi)
                          << " dBm, expected(+10dBm)=" << expectedRssi
                          << " dBm, diff=" << (static_cast<double>(rssi) - expectedRssi) << " dB\n";
            }
        }
    }
    mac->PdDataIndication(psduLength, p, lqi, rssi);
}

// ==========================================
// リカバリ・再送制御ロジック
// ==========================================

static void RetryConnection(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device)
{
    uint32_t nodeId = device->GetNode()->GetId();

    if (g_nodeIsAssociated[nodeId])
    {
        return;
    }

    if (g_nodeRetryCounts[nodeId] < MAX_APP_RETRIES)
    {
        g_nodeRetryCounts[nodeId]++;
        Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
        double backoff = uv->GetValue(1.0, 4.0);

        std::cout << Simulator::Now().GetSeconds() << "s [Node " << nodeId
                  << "] App-Layer Retry (Attempt " << g_nodeRetryCounts[nodeId]
                  << "/" << MAX_APP_RETRIES << ") after " << backoff << "s...\n";

        state->rssiTable.clear();

        MlmeScanRequestParams scanParams;
        scanParams.m_chPage = 0;
        scanParams.m_scanChannels = 0x0800;
        scanParams.m_scanDuration = 3;
        scanParams.m_scanType = MLMESCAN_ACTIVE;

        Simulator::ScheduleWithContext(nodeId, Seconds(backoff), &LrWpanMac::MlmeScanRequest, device->GetMac(), scanParams);
    }
    else
    {
        std::cout << Simulator::Now().GetSeconds() << "s [Node " << nodeId << "] Max retries reached. Giving up.\n";
    }
}

static void ScheduleCommandTimeout(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device)
{
    uint32_t nodeId = device->GetNode()->GetId();

    if (g_nodeIsAssociated[nodeId])
    {
        return;
    }

    std::cout << Simulator::Now().GetSeconds() << "s [Node " << nodeId
              << "] Schedule Command Timeout! Retrying...\n";

    RetryConnection(state, device);
}

// ==========================================
// 【Step 1】アンカーからノードへの座標共有
// ==========================================

static void BroadcastAnchorInfo(Ptr<LrWpanNetDevice> coorDevice, int anchorId, Vector pos)
{
    AnchorInfoMessage msg;
    msg.msgType = 0;
    msg.anchorId = anchorId;
    msg.x = pos.x;
    msg.y = pos.y;
    Mac16Address mac = coorDevice->GetMac()->GetShortAddress();
    uint8_t buffer[2];
    mac.CopyTo(buffer);
    msg.macAddr[0] = buffer[0];
    msg.macAddr[1] = buffer[1];

    Ptr<Packet> p = Create<Packet>(reinterpret_cast<const uint8_t*>(&msg), sizeof(AnchorInfoMessage));

    McpsDataRequestParams dataParams;
    dataParams.m_dstAddrMode = SHORT_ADDR;
    dataParams.m_dstPanId = 0xFFFF;
    dataParams.m_dstAddr = Mac16Address("ff:ff");
    dataParams.m_srcAddrMode = SHORT_ADDR;
    dataParams.m_txOptions = 0;

    coorDevice->GetMac()->McpsDataRequest(dataParams, p);
}

// ==========================================
// 【パケット受信処理】ノード側・アンカー側
// ==========================================

static void NodeDataIndication(uint32_t nodeId, Ptr<LrWpanNetDevice> device, McpsDataIndicationParams params, Ptr<Packet> p)
{
    if (g_nodeIsAssociated[nodeId])
    {
        return;
    }

    uint8_t msgType;
    p->CopyData(&msgType, 1);

    if (msgType == 0 && p->GetSize() >= sizeof(AnchorInfoMessage))
    {
        AnchorInfoMessage msg;
        p->CopyData(reinterpret_cast<uint8_t*>(&msg), sizeof(AnchorInfoMessage));
        Mac16Address mac;
        mac.CopyFrom(msg.macAddr);
        g_nodeKnownAnchors[nodeId][mac] = {msg.anchorId, Vector(msg.x, msg.y, 0.0)};
    }
    else if (msgType == 2 && p->GetSize() >= sizeof(ScheduleCommandMessage))
    {
        ScheduleCommandMessage msg;
        p->CopyData(reinterpret_cast<uint8_t*>(&msg), sizeof(ScheduleCommandMessage));

        if (msg.targetNodeId == nodeId)
        {
            if (g_nodeContexts.find(nodeId) != g_nodeContexts.end())
            {
                auto& ctx = g_nodeContexts[nodeId];
                Simulator::Cancel(ctx.scheduleTimeoutEvent);

                if (g_firstAssocScheduleTime < 0.0)
                {
                    g_firstAssocScheduleTime = Simulator::Now().GetSeconds() + (msg.delayMilliseconds / 1000.0);
                }

                std::cout << Simulator::Now().GetSeconds() << "s [Node " << nodeId
                          << "] Received Schedule Command. Wait " << msg.delayMilliseconds << "ms.\n";

                Simulator::Schedule(MilliSeconds(msg.delayMilliseconds),
                                    &LrWpanMac::MlmeAssociateRequest, ctx.device->GetMac(), ctx.assocParams);
            }
        }
    }
}

static void CoordinatorDataIndication(int anchorId, Ptr<LrWpanNetDevice> coorDevice, McpsDataIndicationParams params, Ptr<Packet> p)
{
    uint8_t msgType;
    p->CopyData(&msgType, 1);

    if (msgType == 1 && p->GetSize() >= sizeof(NodeReportMessage))
    {
        NodeReportMessage msg;
        p->CopyData(reinterpret_cast<uint8_t*>(&msg), sizeof(NodeReportMessage));

        NodeCacheInfo info;
        info.rawPos = Vector(msg.x, msg.y, 0.0);
        for (int k = 0; k < 3; ++k)
        {
            info.distToAnchor[k] = msg.distToAnchor[k];
        }
        info.shortAddr = params.m_srcAddr;
        info.anchorId = anchorId;

        g_coordinatorCaches[anchorId][msg.nodeId] = info;

        std::cout << Simulator::Now().GetSeconds() << "s [Coordinator " << anchorId
                  << "] Received Raw Position from Node " << msg.nodeId << "\n";

        // 遅れて再送されてきた座標データに対する個別の即時スケジュール指示返信
        if (g_somExecuted[anchorId])
        {
            g_lateRetryNodes++;
            double biasFactor = GetBiasCorrectionFactor();
            Vector pos = TrilateratePosition(msg.distToAnchor[0] * biasFactor,
                                             msg.distToAnchor[1] * biasFactor,
                                             msg.distToAnchor[2] * biasFactor);
            if (g_enableDomainClamp)
            {
                double dummyDist = 0.0;
                pos = ClampToTriangle(pos, COORD_POS[0], COORD_POS[1], COORD_POS[2], dummyDist);
            }

            double distance = Distance2d(pos, COORD_POS[anchorId]);
            double delayMs = (0.1 * distance) * 1000.0;

            ScheduleCommandMessage cmd;
            cmd.msgType = 2;
            cmd.targetNodeId = msg.nodeId;
            cmd.delayMilliseconds = delayMs;

            Ptr<Packet> replyP = Create<Packet>(reinterpret_cast<const uint8_t*>(&cmd), sizeof(ScheduleCommandMessage));
            McpsDataRequestParams dataParams;
            dataParams.m_dstAddrMode = SHORT_ADDR;
            dataParams.m_dstPanId = 0xFFFF;
            dataParams.m_dstAddr = params.m_srcAddr;
            dataParams.m_srcAddrMode = SHORT_ADDR;
            dataParams.m_txOptions = 0;

            coorDevice->GetMac()->McpsDataRequest(dataParams, replyP);
            std::cout << "Coordinator " << anchorId << " -> [RETRY] Dispatching Schedule to Node "
                      << msg.nodeId << " (Wait: " << delayMs << "ms)\n";
        }
    }
}

// ==========================================
// 【Step 2 & 3】ネットワーク探索と初期測位報告
// ==========================================

static void ScanConfirm(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device, MlmeScanConfirmParams params)
{
    uint32_t nodeId = device->GetNode()->GetId();

    if (g_nodeIsAssociated[nodeId])
    {
        return;
    }

    if (params.m_status != MacStatus::SUCCESS || params.m_panDescList.empty())
    {
        std::cout << Simulator::Now().GetSeconds() << "s Node " << nodeId << " MLME-scan.confirm: FAILED (No Beacons)\n";
        RetryConnection(state, device);
        return;
    }

    //各アンカーの推定距離を算出し、最寄り親機選択と三辺測量の両方で使い回す
    std::map<Mac16Address, double> macToDist;
    std::map<int, double> anchorDistances;
    for (auto const& [mac, rssi] : state->rssiTable)
    {
        double estDist = EstimateDistanceFromRssi(rssi);
        macToDist[mac] = estDist;

        auto knownIt = g_nodeKnownAnchors[nodeId].find(mac);
        if (knownIt != g_nodeKnownAnchors[nodeId].end())
        {
            anchorDistances[knownIt->second.id] = estDist;
        }
    }

    double minDistance = std::numeric_limits<double>::infinity();
    int panDescIndex = -1;

    for (uint32_t i = 0; i < params.m_panDescList.size(); i++)
    {
        SuperframeField superframe(params.m_panDescList[i].m_superframeSpec);
        if (!superframe.IsAssocPermit())
        {
            continue;
        }
        if (params.m_panDescList[i].m_coorAddrMode == SHORT_ADDR)
        {
            auto it = macToDist.find(params.m_panDescList[i].m_coorShortAddr);
            if (it != macToDist.end())
            {
                if (it->second < minDistance)
                {
                    minDistance = it->second;
                    panDescIndex = static_cast<int>(i);
                }
            }
        }
    }

    if (panDescIndex < 0)
    {
        RetryConnection(state, device);
        return;
    }

    if (anchorDistances.count(0) && anchorDistances.count(1) && anchorDistances.count(2))
    {
        double d1 = anchorDistances[0];
        double d2 = anchorDistances[1];
        double d3 = anchorDistances[2];

        Mac16Address targetMac = params.m_panDescList[panDescIndex].m_coorShortAddr;
        int anchorId = -1;
        if (g_nodeKnownAnchors[nodeId].find(targetMac) != g_nodeKnownAnchors[nodeId].end())
        {
            anchorId = g_nodeKnownAnchors[nodeId][targetMac].id;
        }

        if (anchorId == -1)
        {
            RetryConnection(state, device);
            return;
        }

        MlmeAssociateRequestParams assocParams;
        assocParams.m_chNum = params.m_panDescList[panDescIndex].m_logCh;
        assocParams.m_chPage = params.m_panDescList[panDescIndex].m_logChPage;
        assocParams.m_coordPanId = params.m_panDescList[panDescIndex].m_coorPanId;
        assocParams.m_coordAddrMode = AddressMode::SHORT_ADDR;
        assocParams.m_coordShortAddr = targetMac;
        CapabilityField capability;
        capability.SetShortAddrAllocOn(true);
        assocParams.m_capabilityInfo = capability.GetCapability();

        // 補正前の生座標（比較評価用）
        Vector rawPos = TrilateratePosition(d1, d2, d3);
        Ptr<ConstantPositionMobilityModel> actualMobility = device->GetNode()->GetObject<ConstantPositionMobilityModel>();
        Vector actualPosition = actualMobility ? actualMobility->GetPosition() : Vector(0.0, 0.0, 0.0);

        // SOM起動時刻に合わせてタイムアウトを十分に確保
        double timeoutSec = std::max(6.0, (g_somTriggerTime - Simulator::Now().GetSeconds()) + 3.0);
        EventId timeoutEvent = Simulator::Schedule(Seconds(timeoutSec), &ScheduleCommandTimeout, state, device);
        g_nodeContexts[nodeId] = {device, assocParams, actualPosition, rawPos, anchorId, timeoutEvent};

        NodeReportMessage msg;
        msg.msgType = 1;
        msg.nodeId = nodeId;
        msg.x = rawPos.x;
        msg.y = rawPos.y;
        msg.distToAnchor[0] = d1;
        msg.distToAnchor[1] = d2;
        msg.distToAnchor[2] = d3;
        msg.targetAnchorIndex = anchorId;

        Ptr<Packet> p = Create<Packet>(reinterpret_cast<const uint8_t*>(&msg), sizeof(NodeReportMessage));

        McpsDataRequestParams dataParams;
        dataParams.m_dstAddrMode = SHORT_ADDR;
        dataParams.m_dstPanId = params.m_panDescList[panDescIndex].m_coorPanId;
        dataParams.m_dstAddr = targetMac;
        dataParams.m_srcAddrMode = SHORT_ADDR;
        dataParams.m_txOptions = 0;

        device->GetMac()->McpsDataRequest(dataParams, p);
    }
    else
    {
        RetryConnection(state, device);
    }
}

// ==========================================
// 【Step 4】全端末一括：バイアス補正 ＋ 領域制約 ＋ 重み付き反復補正
// ==========================================

static void ExecuteGlobalSomAndSchedule()
{
    for (int a = 0; a < 3; ++a)
    {
        g_somExecuted[a] = true;
    }

    struct NodeItem
    {
        uint32_t id;
        int anchorId;
        Mac16Address shortAddr;
        Vector raw;
        Vector clamped;
        Vector som;
        double corrDist[3];
        double clampDist;
    };

    double biasFactor = GetBiasCorrectionFactor();
    std::vector<NodeItem> items;

    // 全親機のキャッシュを統合（重複nodeIdがある場合は最新キャッシュで上書き）
    std::map<uint32_t, NodeCacheInfo> mergedCache;
    for (int a = 0; a < 3; ++a)
    {
        for (auto const& [nodeId, info] : g_coordinatorCaches[a])
        {
            mergedCache[nodeId] = info;
        }
    }

    if (mergedCache.empty())
    {
        return;
    }

    for (auto const& [nodeId, info] : mergedCache)
    {
        NodeItem item;
        item.id = nodeId;
        item.anchorId = info.anchorId;
        item.shortAddr = info.shortAddr;
        item.raw = info.rawPos;

        // 1. 距離バイアス補正を適用して再三辺測量
        for (int k = 0; k < 3; ++k)
        {
            item.corrDist[k] = info.distToAnchor[k] * biasFactor;
        }
        Vector initPos = TrilateratePosition(item.corrDist[0], item.corrDist[1], item.corrDist[2]);

        // 2. 領域制約（三角形エリア外への飛び出しを辺上へ射影）
        item.clampDist = 0.0;
        if (g_enableDomainClamp)
        {
            initPos = ClampToTriangle(initPos, COORD_POS[0], COORD_POS[1], COORD_POS[2], item.clampDist);
        }

        item.clamped = initPos;
        item.som = initPos;
        items.push_back(item);
    }

    std::cout << "\n=== [Global Main Coordinator] Starting Batch Correction at t="
              << Simulator::Now().GetSeconds() << "s with " << items.size()
              << " nodes (Bias=" << g_enableBiasCorrection
              << ", Clamp=" << g_enableDomainClamp
              << ", Weighted=" << g_enableWeightedSom << ") ===\n";

    int maxIter = g_somIterations;
    double initAlpha = g_somLearningRate;
    double sigmaG = g_somNeighborRange;
    int numItems = static_cast<int>(items.size());

    if (numItems > 1)
    {
        for (int iter = 1; iter <= maxIter; ++iter)
        {
            double alpha = initAlpha * (1.0 - static_cast<double>(iter - 1) / maxIter);
            std::vector<Vector> nextCoords(numItems);

            for (int i = 0; i < numItems; ++i)
            {
                if (g_enableWeightedSom)
                {
                    // (A) アンカー距離に応じた重み付き引き戻し（近い親機ほど測距誤差が小さいため高重み）
                    double gradX = 0.0;
                    double gradY = 0.0;
                    double wAnchorSum = 0.0;

                    for (int k = 0; k < 3; ++k)
                    {
                        double dx = items[i].som.x - COORD_POS[k].x;
                        double dy = items[i].som.y - COORD_POS[k].y;
                        double curDist = std::sqrt(dx * dx + dy * dy) + 1e-6;

                        double targetX = COORD_POS[k].x + (dx / curDist) * items[i].corrDist[k];
                        double targetY = COORD_POS[k].y + (dy / curDist) * items[i].corrDist[k];

                        double wk = 1.0 / (items[i].corrDist[k] * items[i].corrDist[k] + 25.0);
                        gradX += wk * (targetX - items[i].som.x);
                        gradY += wk * (targetY - items[i].som.y);
                        wAnchorSum += wk;
                    }
                    double anchorStepX = gradX / wAnchorSum;
                    double anchorStepY = gradY / wAnchorSum;

                    // (B) 近傍距離のガウシアン重み ＋ 領域外だった外れ値候補の重み低減
                    double sumWX = 0.0;
                    double sumWY = 0.0;
                    double sumW = 0.0;
                    double twoSigmaSq = 2.0 * sigmaG * sigmaG;

                    for (int j = 0; j < numItems; ++j)
                    {
                        if (i == j)
                        {
                            continue;
                        }
                        double d = Distance2d(items[i].som, items[j].som);
                        double wDist = std::exp(-(d * d) / twoSigmaSq);
                        double wRel = (items[j].clampDist > 0.0) ? 0.2 : 1.0;
                        double w = wDist * wRel;

                        sumWX += w * items[j].som.x;
                        sumWY += w * items[j].som.y;
                        sumW += w;
                    }

                    double somStepX = 0.0;
                    double somStepY = 0.0;
                    if (sumW > 1e-9)
                    {
                        double cenX = sumWX / sumW;
                        double cenY = sumWY / sumW;
                        // 外れ値候補は周囲の正常端末へ強めに寄せ、内部端末は過度な収縮を防ぐ
                        double somGain = (items[i].clampDist > 0.0) ? 0.20 : 0.05;
                        somStepX = somGain * (cenX - items[i].som.x);
                        somStepY = somGain * (cenY - items[i].som.y);
                    }

                    Vector cand(items[i].som.x + alpha * (anchorStepX + somStepX),
                                items[i].som.y + alpha * (anchorStepY + somStepY),
                                0.0);

                    if (g_enableDomainClamp)
                    {
                        double dummy = 0.0;
                        cand = ClampToTriangle(cand, COORD_POS[0], COORD_POS[1], COORD_POS[2], dummy);
                    }
                    nextCoords[i] = cand;
                }
                else
                {
                    // 比較用：従来の均等平均SOM
                    double sumX = items[i].som.x;
                    double sumY = items[i].som.y;
                    int neighborCount = 1;

                    for (int j = 0; j < numItems; ++j)
                    {
                        if (i == j)
                        {
                            continue;
                        }
                        if (Distance2d(items[i].som, items[j].som) < sigmaG)
                        {
                            sumX += items[j].som.x;
                            sumY += items[j].som.y;
                            neighborCount++;
                        }
                    }

                    if (neighborCount > 1)
                    {
                        double cenX = sumX / neighborCount;
                        double cenY = sumY / neighborCount;
                        double pullX = items[i].clamped.x - items[i].som.x;
                        double pullY = items[i].clamped.y - items[i].som.y;

                        nextCoords[i] = Vector(
                            items[i].som.x + alpha * (cenX - items[i].som.x) + (alpha * 0.5) * pullX,
                            items[i].som.y + alpha * (cenY - items[i].som.y) + (alpha * 0.5) * pullY,
                            0.0);
                    }
                    else
                    {
                        nextCoords[i] = items[i].som;
                    }
                }
            }

            for (int i = 0; i < numItems; ++i)
            {
                items[i].som = nextCoords[i];
            }
        }
    }

    // 確定した補正座標を用いて、各担当親機からスケジュール指示を送信
    std::ofstream csvFile(g_csvFileName, std::ios::app);
    for (auto const& item : items)
    {
        uint32_t nodeId = item.id;
        if (g_nodeContexts.find(nodeId) == g_nodeContexts.end())
        {
            continue;
        }

        auto& ctx = g_nodeContexts[nodeId];
        int aId = item.anchorId;
        Ptr<LrWpanNetDevice> coorDevice = DynamicCast<LrWpanNetDevice>(coordinators.Get(aId)->GetDevice(0));

        double somDistance = Distance2d(item.som, COORD_POS[aId]);
        double delayMs = (0.1 * somDistance) * 1000.0;

        ScheduleCommandMessage cmd;
        cmd.msgType = 2;
        cmd.targetNodeId = nodeId;
        cmd.delayMilliseconds = delayMs;

        Ptr<Packet> p = Create<Packet>(reinterpret_cast<const uint8_t*>(&cmd), sizeof(ScheduleCommandMessage));

        McpsDataRequestParams dataParams;
        dataParams.m_dstAddrMode = SHORT_ADDR;
        dataParams.m_dstPanId = 0xFFFF;
        dataParams.m_dstAddr = item.shortAddr;
        dataParams.m_srcAddrMode = SHORT_ADDR;
        dataParams.m_txOptions = 0;

        coorDevice->GetMac()->McpsDataRequest(dataParams, p);

        double rawError = Distance2d(ctx.rawPos, ctx.actualPosition);
        double clampedError = Distance2d(item.clamped, ctx.actualPosition);
        double somError = Distance2d(item.som, ctx.actualPosition);

        g_positionSamples++;
        g_totalRawPositionError += rawError;
        g_totalClampedPositionError += clampedError;
        g_totalSomPositionError += somError;

        csvFile << nodeId << "," << ctx.actualPosition.x << "," << ctx.actualPosition.y << ","
                << ctx.rawPos.x << "," << ctx.rawPos.y << ","
                << item.clamped.x << "," << item.clamped.y << ","
                << item.som.x << "," << item.som.y << ","
                << (aId + 1) << "\n";
    }
    csvFile.close();
}

// ==========================================
// 【Step 5】アソシエーション（接続実行と確認）
// ==========================================

static void AssociateIndication(int anchorId, Ptr<LrWpanNetDevice> device, MlmeAssociateIndicationParams params)
{
    MlmeAssociateResponseParams assocRespParams;
    assocRespParams.m_extDevAddr = params.m_extDevAddr;
    assocRespParams.m_status = MacStatus::SUCCESS;

    if (g_coorNextShortAddress.find(anchorId) == g_coorNextShortAddress.end())
    {
        g_coorNextShortAddress[anchorId] = ((anchorId + 1) << 12) | 0x0001;
    }

    uint16_t allocatedAddr = g_coorNextShortAddress[anchorId]++;

    uint8_t buffer16MacAddr[2];
    buffer16MacAddr[0] = (allocatedAddr >> 8) & 0xFF;
    buffer16MacAddr[1] = allocatedAddr & 0xFF;

    Mac16Address shortAddr;
    shortAddr.CopyFrom(buffer16MacAddr);
    assocRespParams.m_assocShortAddr = shortAddr;

    Simulator::ScheduleNow(&LrWpanMac::MlmeAssociateResponse, device->GetMac(), assocRespParams);
}

static void AssociateConfirm(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device, MlmeAssociateConfirmParams params)
{
    uint32_t nodeId = device->GetNode()->GetId();
    double currentTime = Simulator::Now().GetSeconds();

    if (params.m_status == MacStatus::SUCCESS)
    {
        if (g_nodeIsAssociated[nodeId])
        {
            return;
        }

        g_nodeIsAssociated[nodeId] = true;
        g_associatedNodes++;

        if (currentTime > g_lastAssociationTime)
        {
            g_lastAssociationTime = currentTime;
        }
        g_lastAssocConfirmTime = currentTime;
        std::cout << currentTime << "s Node " << nodeId << " MLME-assoc: SUCCESS\n";
    }
    else
    {
        std::cout << currentTime << "s Node " << nodeId
                  << " MLME-assoc: FAILED (Status: " << params.m_status << ")\n";
        RetryConnection(state, device);
    }
}

// ==========================================
// シミュレーション結果出力およびメイン関数
// ==========================================

static void PrintSimulationResults(uint32_t totalNodes)
{
    std::cout << "\n=== STEP 1-A (METHOD B PHY) SUMMARY ===\n";
    std::cout << "PHY Model: Method B (Coord +10dBm/+3dBi z=1.5m, Child 0dBm/0dBi z=0.15m, RxSens="
              << RX_SENSITIVITY_DBM << "dBm)\n";
    std::cout << "C2N Exponent: " << ENV_EXPONENT_C2N
              << " | PHY Shadowing: " << (g_enablePhyShadowing ? ("ON (sigma=" + std::to_string(g_sigmaC2N) + "dB)") : "OFF")
              << "\n";
    std::cout << "Attempted: " << totalNodes << " | Success: " << g_associatedNodes
              << " (" << (g_associatedNodes * 100.0 / totalNodes) << "%)\n";
    std::cout << "Batch Correction Samples: " << g_positionSamples
              << " | Late Retry Replies: " << g_lateRetryNodes << "\n";
    std::cout << "Completion Time: " << g_lastAssociationTime << "s | Total Packets: " << g_totalTxPackets << "\n";

    if (g_firstAssocScheduleTime >= 0.0 && g_lastAssocConfirmTime >= g_firstAssocScheduleTime)
    {
        double totalProcessSpan = g_lastAssocConfirmTime - g_firstAssocScheduleTime;
        std::cout << "Total Association Process Span: " << totalProcessSpan << "s\n";
    }

    if (g_positionSamples > 0)
    {
        double avgRaw = g_totalRawPositionError / g_positionSamples;
        double avgClamp = g_totalClampedPositionError / g_positionSamples;
        double avgSom = g_totalSomPositionError / g_positionSamples;
        double impClamp = (1.0 - avgClamp / avgRaw) * 100.0;
        double impSom = (1.0 - avgSom / avgRaw) * 100.0;

        std::cout << "Average Raw Position Error:          " << avgRaw << "m\n";
        std::cout << "Average Bias+Clamp Position Error:   " << avgClamp << "m (" << impClamp << "% vs Raw)\n";
        std::cout << "Average Weighted SOM Position Error: " << avgSom << "m (" << impSom << "% vs Raw)\n";
    }
}

int main(int argc, char* argv[])
{
    uint32_t numNodes = 50;
    uint32_t seed = 3;
    uint32_t run = 4;

    CommandLine cmd(__FILE__);
    cmd.AddValue("numNodes", "Number of nodes", numNodes);
    cmd.AddValue("enablePhyShadowing", "Enable physical-layer log-normal shadowing", g_enablePhyShadowing);
    cmd.AddValue("sigmaC2N", "Coord-Child shadowing std dev in dB", g_sigmaC2N);
    cmd.AddValue("verifyLinks", "Run Method B link budget verification before sim", g_verifyLinks);
    cmd.AddValue("somTime", "Trigger time [s] for global batch correction", g_somTriggerTime);
    cmd.AddValue("somIter", "Number of correction iterations", g_somIterations);
    cmd.AddValue("somAlpha", "Initial learning rate", g_somLearningRate);
    cmd.AddValue("somRange", "Gaussian sigma / neighbor range [m]", g_somNeighborRange);
    cmd.AddValue("biasCorr", "Enable log-normal distance bias correction", g_enableBiasCorrection);
    cmd.AddValue("domainClamp", "Enable triangle domain constraint", g_enableDomainClamp);
    cmd.AddValue("weightedSom", "Enable distance-weighted correction", g_enableWeightedSom);
    cmd.AddValue("seed", "Random seed", seed);
    cmd.AddValue("run", "Random run number", run);
    cmd.AddValue("csvFile", "Output CSV file path (empty for default)", g_csvFileName);
    cmd.AddValue("enablePcap", "Enable PCAP file generation", g_enablePcap);
    cmd.Parse(argc, argv);

    std::string nodeStr = std::to_string(numNodes) + "Node";
    if (g_csvFileName.empty())
    {
        g_csvFileName = "Step1A_MethodB_results_" + nodeStr + ".csv";
    }
    std::string pcapPrefix = "Step1A-MethodB-lr-wpan-" + nodeStr;

    RngSeedManager::SetSeed(seed);
    RngSeedManager::SetRun(run);

    if (g_verifyLinks)
    {
        VerifyMethodBLinkBudget();
    }

    GlobalValue::Bind("ChecksumEnabled", BooleanValue(true));

    nodes.Create(numNodes);
    coordinators.Create(3);

    std::ofstream csvFileInit(g_csvFileName);
    csvFileInit << "NodeID,ActualX,ActualY,RawX,RawY,ClampedX,ClampedY,SomX,SomY,AnchorID\n";
    csvFileInit.close();

    Ptr<ListPositionAllocator> coordAlloc = CreateObject<ListPositionAllocator>();
    for (int i = 0; i < 3; ++i)
    {
        coordAlloc->Add(COORD_POS[i]);
    }
    MobilityHelper coordMobility;
    coordMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    coordMobility.SetPositionAllocator(coordAlloc);
    coordMobility.Install(coordinators);

    Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
    auto RandomPointInTriangle = [&](const Vector& a, const Vector& b, const Vector& c) {
        double u = uv->GetValue(0.0, 1.0);
        double v = uv->GetValue(0.0, 1.0);
        if (u + v > 1.0)
        {
            u = 1.0 - u;
            v = 1.0 - v;
        }
        return Vector(a.x + u * (b.x - a.x) + v * (c.x - a.x),
                      a.y + u * (b.y - a.y) + v * (c.y - a.y),
                      CHILD_HEIGHT_M);
    };

    Ptr<ListPositionAllocator> nodePosAlloc = CreateObject<ListPositionAllocator>();
    for (uint32_t i = 0; i < nodes.GetN(); ++i)
    {
        nodePosAlloc->Add(RandomPointInTriangle(COORD_POS[0], COORD_POS[1], COORD_POS[2]));
    }

    MobilityHelper nodeMobility;
    nodeMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    nodeMobility.SetPositionAllocator(nodePosAlloc);
    nodeMobility.Install(nodes);

    // 【Step 1-A】方式Bカスタム伝搬モデルをチャネルへ直接接続
    Ptr<SingleModelSpectrumChannel> channel = CreateObject<SingleModelSpectrumChannel>();
    Ptr<AgriculturalLinkLossModel> propModel = CreateObject<AgriculturalLinkLossModel>();
    propModel->SetEnableShadowing(g_enablePhyShadowing);
    propModel->SetSigmaC2N(g_sigmaC2N);
    propModel->SetEnableTxCheckLog(true);
    Ptr<ConstantSpeedPropagationDelayModel> delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
    channel->AddPropagationLossModel(propModel);
    channel->SetPropagationDelayModel(delayModel);

    LrWpanHelper lrWpanHelper;
    lrWpanHelper.SetChannel(channel);

    NetDeviceContainer lrwpanDevices = lrWpanHelper.Install(nodes);
    lrwpanDevices.Add(lrWpanHelper.Install(coordinators));

    if (g_enablePcap)
    {
        lrWpanHelper.EnablePcapAll(pcapPrefix, true);
    }
    Config::Connect("/NodeList/*/DeviceList/*/Mac/MacTx", MakeCallback(&MacTxCount));

    // 子機のPHY設定・コールバック・スキャン予約
    for (uint32_t i = 0; i < nodes.GetN(); ++i)
    {
        Ptr<LrWpanNetDevice> nodeDevice = DynamicCast<LrWpanNetDevice>(nodes.Get(i)->GetDevice(0));
        uint32_t nodeId = nodes.Get(i)->GetId();

        ApplyPhyConfig(nodeDevice, CHILD_TX_POWER_DBM, RX_SENSITIVITY_DBM);

        Ptr<NodeLocalState> localState = Create<NodeLocalState>();
        g_nodeIsAssociated[nodeId] = false;
        g_nodeRetryCounts[nodeId] = 0;

        Mac64Address extAddr;
        uint8_t addrBuffer[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, static_cast<uint8_t>(i + 1)};
        extAddr.CopyFrom(addrBuffer);
        nodeDevice->GetMac()->SetExtendedAddress(extAddr);

        nodeDevice->GetMac()->SetMlmeScanConfirmCallback(MakeBoundCallback(&ScanConfirm, localState, nodeDevice));
        nodeDevice->GetMac()->SetMlmeAssociateConfirmCallback(MakeBoundCallback(&AssociateConfirm, localState, nodeDevice));
        nodeDevice->GetPhy()->SetPdDataIndicationCallback(MakeBoundCallback(&RecordPdDataIndication, localState, nodeId, nodeDevice->GetMac()));
        nodeDevice->GetMac()->SetMcpsDataIndicationCallback(MakeBoundCallback(&NodeDataIndication, nodeId, nodeDevice));

        MlmeScanRequestParams scanParams;
        scanParams.m_chPage = 0;
        scanParams.m_scanChannels = 0x0800;
        scanParams.m_scanDuration = 3;
        scanParams.m_scanType = MLMESCAN_ACTIVE;

        Simulator::ScheduleWithContext(nodeId, Seconds(3.0) + MilliSeconds(i * 50), &LrWpanMac::MlmeScanRequest, nodeDevice->GetMac(), scanParams);
    }

    // 親機のPHY設定・PAN起動・座標ブロードキャスト予約
    for (uint32_t i = 0; i < coordinators.GetN(); ++i)
    {
        Ptr<LrWpanNetDevice> coorDevice = DynamicCast<LrWpanNetDevice>(coordinators.Get(i)->GetDevice(0));
        ApplyPhyConfig(coorDevice, COORD_TX_POWER_DBM, RX_SENSITIVITY_DBM);

        coorDevice->GetMac()->SetMlmeAssociateIndicationCallback(MakeBoundCallback(&AssociateIndication, static_cast<int>(i), coorDevice));
        coorDevice->GetMac()->SetMcpsDataIndicationCallback(MakeBoundCallback(&CoordinatorDataIndication, static_cast<int>(i), coorDevice));

        uint8_t id = static_cast<uint8_t>(i + 1);
        uint8_t addrBufferC[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, id};
        Mac64Address extAddrC;
        extAddrC.CopyFrom(addrBufferC);
        std::string sId = std::to_string(id);
        std::string shortAddrStr = sId + sId + ":" + sId + sId;

        coorDevice->GetMac()->SetExtendedAddress(extAddrC);
        coorDevice->GetMac()->SetShortAddress(Mac16Address(shortAddrStr.c_str()));

        MlmeStartRequestParams params;
        params.m_panCoor = true;
        params.m_PanId = 0x0005;
        params.m_bcnOrd = 15;
        params.m_sfrmOrd = 15;
        params.m_logCh = CHANNEL_NUM;
        Simulator::ScheduleWithContext(coorDevice->GetNode()->GetId(), Seconds(2.0), &LrWpanMac::MlmeStartRequest, coorDevice->GetMac(), params);
        coorDevice->GetMac()->m_macAssociationPermit = true;

        // MlmeStartRequest 後のチャネル確定タイミングで +10 dBm を再適用
        Simulator::ScheduleWithContext(coorDevice->GetNode()->GetId(), Seconds(2.1), &ApplyPhyConfig, coorDevice, COORD_TX_POWER_DBM, RX_SENSITIVITY_DBM);

        Simulator::ScheduleWithContext(coorDevice->GetNode()->GetId(), Seconds(2.5) + MilliSeconds(i * 50), &BroadcastAnchorInfo, coorDevice, static_cast<int>(i), COORD_POS[i]);
    }

    Simulator::Schedule(Seconds(g_somTriggerTime), &ExecuteGlobalSomAndSchedule);

    Simulator::Schedule(Seconds(29.9), &PrintSimulationResults, numNodes);
    Simulator::Stop(Seconds(30.0));
    Simulator::Run();
    Simulator::Destroy();
    return 0;
}