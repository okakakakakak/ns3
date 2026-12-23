//通信プロトコル・再送制御
#include "protocol.h"
#include "localization.h"
#include "phy-setup.h"

#include "ns3/mobility-module.h"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <limits>

namespace ns3
{
namespace lrwpan
{

void MacTxCount(std::string context, Ptr<const Packet> packet)
{
    g_totalTxPackets++;
}

// 物理層フック：MAC層へ渡る前に物理層シャドウイング込みの生RSSI(dBm)を横取りして記録する
void RecordPdDataIndication(Ptr<NodeLocalState> state,
                            uint32_t nodeId,
                            Ptr<LrWpanMac> mac,
                            uint32_t psduLength,
                            Ptr<Packet> p,
                            uint8_t lqi,
                            int8_t rssi)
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

            // 初回3件だけ実測RSSIとTwoRayGround理論RSSI(親機+10dBm想定)を照合
            static int rssiCheckCount = 0;
            if (rssiCheckCount < 3 && g_nodeKnownAnchors[nodeId].count(srcMac))
            {
                rssiCheckCount++;
                int aId = g_nodeKnownAnchors[nodeId][srcMac].id;
                Ptr<MobilityModel> mob = nodes.Get(nodeId)->GetObject<MobilityModel>();
                double d3d = mob->GetDistanceFrom(coordinators.Get(aId)->GetObject<MobilityModel>());
                double expectedRssi =
                    CalcExpectedTwoRayRxDbm(COORD_TX_POWER_DBM, d3d, COORD_HEIGHT_M, CHILD_HEIGHT_M);
                std::cout << "[RSSI-CHECK] Node " << nodeId << " <- Coord " << aId
                          << " (d3d=" << std::fixed << std::setprecision(2) << d3d
                          << "m): actual rssi=" << static_cast<int>(rssi)
                          << " dBm, expected(TwoRay +10dBm)=" << expectedRssi
                          << " dBm, diff=" << (static_cast<double>(rssi) - expectedRssi) << " dB\n";
            }
        }
    }
    mac->PdDataIndication(psduLength, p, lqi, rssi);
}

// ==========================================
// リカバリ・再送制御ロジック
// ==========================================

void RetryConnection(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device)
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

        Simulator::ScheduleWithContext(nodeId,
                                       Seconds(backoff),
                                       &LrWpanMac::MlmeScanRequest,
                                       device->GetMac(),
                                       scanParams);
    }
    else
    {
        std::cout << Simulator::Now().GetSeconds() << "s [Node " << nodeId
                  << "] Max retries reached. Giving up.\n";
    }
}

void ScheduleCommandTimeout(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device)
{
    uint32_t nodeId = device->GetNode()->GetId();

    if (g_nodeIsAssociated[nodeId])
    {
        return;
    }

    std::cout << Simulator::Now().GetSeconds() << "s [Node " << nodeId
              << "] Schedule Command Timeout! Request/Command packet lost. Retrying...\n";

    RetryConnection(state, device);
}

// ==========================================
// 【Step 1】アンカーからノードへの座標共有
// ==========================================

void BroadcastAnchorInfo(Ptr<LrWpanNetDevice> coorDevice, int anchorId, Vector pos)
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

void NodeDataIndication(uint32_t nodeId,
                        Ptr<LrWpanNetDevice> device,
                        McpsDataIndicationParams params,
                        Ptr<Packet> p)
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
                          << "] Received Schedule Command. Wait " << msg.delayMilliseconds << "ms relative time.\n";

                Simulator::Schedule(MilliSeconds(msg.delayMilliseconds),
                                    &LrWpanMac::MlmeAssociateRequest,
                                    ctx.device->GetMac(),
                                    ctx.assocParams);
            }
        }
    }
}

void CoordinatorDataIndication(int anchorId,
                               Ptr<LrWpanNetDevice> coorDevice,
                               McpsDataIndicationParams params,
                               Ptr<Packet> p)
{
    uint8_t msgType;
    p->CopyData(&msgType, 1);

    if (msgType == 1 && p->GetSize() >= sizeof(NodeReportMessage))
    {
        NodeReportMessage msg;
        p->CopyData(reinterpret_cast<uint8_t*>(&msg), sizeof(NodeReportMessage));

        NodeCacheInfo info;
        info.rawPos = Vector(msg.x, msg.y, 0.0);
        for (int k = 0; k < NUM_COORDINATORS; ++k)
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
            double d0 = msg.distToAnchor[0] * GetBiasCorrectionFactorForDistance(msg.distToAnchor[0]);
            double d1 = msg.distToAnchor[1] * GetBiasCorrectionFactorForDistance(msg.distToAnchor[1]);
            double d2 = msg.distToAnchor[2] * GetBiasCorrectionFactorForDistance(msg.distToAnchor[2]);
            Vector pos = TrilateratePosition(d0, d1, d2);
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

            Ptr<Packet> replyP =
                Create<Packet>(reinterpret_cast<const uint8_t*>(&cmd), sizeof(ScheduleCommandMessage));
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
// 【Step 2 & 3】ネットワーク探索と初期測位報告（二重乱数バグ修正済み）
// ==========================================

void ScanConfirm(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device, MlmeScanConfirmParams params)
{
    uint32_t nodeId = device->GetNode()->GetId();

    if (g_nodeIsAssociated[nodeId])
    {
        return;
    }

    if (params.m_status != MacStatus::SUCCESS || params.m_panDescList.empty())
    {
        std::cout << Simulator::Now().GetSeconds() << "s Node " << nodeId
                  << " MLME-scan.confirm: FAILED (No Beacons)\n";
        RetryConnection(state, device);
        return;
    }

    // 【修正】各アンカーの推定距離を1回だけ算出し、最寄り親機選択と三辺測量の両方で使い回す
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
        Ptr<ConstantPositionMobilityModel> actualMobility =
            device->GetNode()->GetObject<ConstantPositionMobilityModel>();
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
// 【Step 5】アソシエーション（接続実行と確認）
// ==========================================

void AssociateIndication(int anchorId,
                         Ptr<LrWpanNetDevice> device,
                         MlmeAssociateIndicationParams params)
{
    MlmeAssociateResponseParams assocRespParams;
    assocRespParams.m_extDevAddr = params.m_extDevAddr;
    assocRespParams.m_status = MacStatus::SUCCESS;

    if (g_coorNextShortAddress.find(anchorId) == g_coorNextShortAddress.end())
    {
        g_coorNextShortAddress[anchorId] = static_cast<uint16_t>(((anchorId + 1) << 12) | 0x0001);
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

void AssociateConfirm(Ptr<NodeLocalState> state,
                      Ptr<LrWpanNetDevice> device,
                      MlmeAssociateConfirmParams params)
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

} // namespace lrwpan
} // namespace ns3