#include "localization.h"
#include "phy-setup.h"
#include "protocol.h"
#include "sim-config.h"

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/lr-wpan-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

using namespace ns3;
using namespace ns3::lrwpan;

// ==========================================
// シミュレーション結果出力およびメイン関数
// ==========================================

static void PrintSimulationResults(uint32_t totalNodes)
{
    std::cout << "\n=== STEP 1-A (TwoRayGround + Random PHY) SUMMARY ===\n";
    std::cout << "PHY Model: TwoRayGround (f=" << (CARRIER_FREQ_HZ / 1e9) << "GHz, Coord +10dBm z="
              << COORD_HEIGHT_M << "m, Child 0dBm z=" << CHILD_HEIGHT_M << "m, RxSens="
              << RX_SENSITIVITY_DBM << "dBm)\n";
    std::cout << "PHY Shadowing (RandomPropagationLossModel): "
              << (g_enablePhyShadowing ? ("ON (Normal sigma=" + std::to_string(g_shadowingStdDb) + "dB)")
                                       : "OFF")
              << "\n";
    std::cout << "Attempted: " << totalNodes << " | Success: " << g_associatedNodes << " ("
              << std::fixed << std::setprecision(2) << (g_associatedNodes * 100.0 / totalNodes) << "%)\n";
    std::cout << "Batch Correction Samples: " << g_positionSamples
              << " | Late Retry Replies: " << g_lateRetryNodes << "\n";
    std::cout << "Completion Time: " << g_lastAssociationTime << "s | Total Packets: " << g_totalTxPackets
              << "\n";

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
    cmd.AddValue("enablePhyShadowing",
                 "Enable physical-layer RandomPropagationLossModel shadowing",
                 g_enablePhyShadowing);
    cmd.AddValue("sigma", "Shadowing standard deviation in dB (Normal)", g_shadowingStdDb);
    cmd.AddValue("verifyLinks", "Run TwoRayGround link budget verification before sim", g_verifyLinks);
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
        g_csvFileName = "Step1A_TwoRay_results_" + nodeStr + ".csv";
    }
    std::string pcapPrefix = "Step1A-TwoRay-lr-wpan-" + nodeStr;

    RngSeedManager::SetSeed(seed);
    RngSeedManager::SetRun(run);

    if (g_verifyLinks)
    {
        VerifyTwoRayLinkBudget();
    }

    GlobalValue::Bind("ChecksumEnabled", BooleanValue(true));

    nodes.Create(numNodes);
    coordinators.Create(NUM_COORDINATORS);

    std::ofstream csvFileInit(g_csvFileName);
    csvFileInit << "NodeID,ActualX,ActualY,RawX,RawY,ClampedX,ClampedY,SomX,SomY,AnchorID\n";
    csvFileInit.close();

    Ptr<ListPositionAllocator> coordAlloc = CreateObject<ListPositionAllocator>();
    for (int i = 0; i < NUM_COORDINATORS; ++i)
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

    // 【Step 1-A 改変】ns-3標準 TwoRayGroundPropagationLossModel + RandomPropagationLossModel をチャネルへ接続
    Ptr<SingleModelSpectrumChannel> channel = CreateObject<SingleModelSpectrumChannel>();
    Ptr<PropagationLossModel> propModel =
        CreateTwoRayWithShadowingModel(g_enablePhyShadowing, g_shadowingStdDb);
    Ptr<ConstantSpeedPropagationDelayModel> delayModel =
        CreateObject<ConstantSpeedPropagationDelayModel>();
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

        nodeDevice->GetMac()->SetMlmeScanConfirmCallback(
            MakeBoundCallback(&ScanConfirm, localState, nodeDevice));
        nodeDevice->GetMac()->SetMlmeAssociateConfirmCallback(
            MakeBoundCallback(&AssociateConfirm, localState, nodeDevice));
        nodeDevice->GetPhy()->SetPdDataIndicationCallback(
            MakeBoundCallback(&RecordPdDataIndication, localState, nodeId, nodeDevice->GetMac()));
        nodeDevice->GetMac()->SetMcpsDataIndicationCallback(
            MakeBoundCallback(&NodeDataIndication, nodeId, nodeDevice));

        MlmeScanRequestParams scanParams;
        scanParams.m_chPage = 0;
        scanParams.m_scanChannels = 0x0800;
        scanParams.m_scanDuration = 3;
        scanParams.m_scanType = MLMESCAN_ACTIVE;

        Simulator::ScheduleWithContext(nodeId,
                                       Seconds(3.0) + MilliSeconds(i * 50),
                                       &LrWpanMac::MlmeScanRequest,
                                       nodeDevice->GetMac(),
                                       scanParams);
    }

    // 親機のPHY設定・PAN起動・座標ブロードキャスト予約
    for (uint32_t i = 0; i < coordinators.GetN(); ++i)
    {
        Ptr<LrWpanNetDevice> coorDevice = DynamicCast<LrWpanNetDevice>(coordinators.Get(i)->GetDevice(0));
        ApplyPhyConfig(coorDevice, COORD_TX_POWER_DBM, RX_SENSITIVITY_DBM);

        coorDevice->GetMac()->SetMlmeAssociateIndicationCallback(
            MakeBoundCallback(&AssociateIndication, static_cast<int>(i), coorDevice));
        coorDevice->GetMac()->SetMcpsDataIndicationCallback(
            MakeBoundCallback(&CoordinatorDataIndication, static_cast<int>(i), coorDevice));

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
        Simulator::ScheduleWithContext(coorDevice->GetNode()->GetId(),
                                       Seconds(2.0),
                                       &LrWpanMac::MlmeStartRequest,
                                       coorDevice->GetMac(),
                                       params);
        coorDevice->GetMac()->m_macAssociationPermit = true;

        // MlmeStartRequest 後のチャネル確定タイミングで +10 dBm を再適用
        Simulator::ScheduleWithContext(coorDevice->GetNode()->GetId(),
                                       Seconds(2.1),
                                       &ApplyPhyConfig,
                                       coorDevice,
                                       COORD_TX_POWER_DBM,
                                       RX_SENSITIVITY_DBM);

        Simulator::ScheduleWithContext(coorDevice->GetNode()->GetId(),
                                       Seconds(2.5) + MilliSeconds(i * 50),
                                       &BroadcastAnchorInfo,
                                       coorDevice,
                                       static_cast<int>(i),
                                       COORD_POS[i]);
    }

    // 全50台の報告が揃ったタイミングで一括補正を実行
    Simulator::Schedule(Seconds(g_somTriggerTime), &ExecuteGlobalSomAndSchedule);

    Simulator::Schedule(Seconds(29.9), &PrintSimulationResults, numNodes);
    Simulator::Stop(Seconds(30.0));
    Simulator::Run();
    Simulator::Destroy();
    return 0;
}