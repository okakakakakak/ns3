#ifndef SOM_LOCALIZATION_PROTOCOL_H
#define SOM_LOCALIZATION_PROTOCOL_H

#include "sim-config.h"

#include <string>

namespace ns3
{
namespace lrwpan
{

void MacTxCount(std::string context, Ptr<const Packet> packet);

// 物理層フック：MAC層へ渡る前に物理層シャドウイング込みの生RSSI(dBm)を横取りして記録する
void RecordPdDataIndication(Ptr<NodeLocalState> state,
                            uint32_t nodeId,
                            Ptr<LrWpanMac> mac,
                            uint32_t psduLength,
                            Ptr<Packet> p,
                            uint8_t lqi,
                            int8_t rssi);

// リカバリ・再送制御ロジック
void RetryConnection(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device);
void ScheduleCommandTimeout(Ptr<NodeLocalState> state, Ptr<LrWpanNetDevice> device);

// 【Step 1】アンカーからノードへの座標共有
void BroadcastAnchorInfo(Ptr<LrWpanNetDevice> coorDevice, int anchorId, Vector pos);

// 【パケット受信処理】ノード側・アンカー側
void NodeDataIndication(uint32_t nodeId,
                        Ptr<LrWpanNetDevice> device,
                        McpsDataIndicationParams params,
                        Ptr<Packet> p);
void CoordinatorDataIndication(int anchorId,
                               Ptr<LrWpanNetDevice> coorDevice,
                               McpsDataIndicationParams params,
                               Ptr<Packet> p);

// 【Step 2 & 3】ネットワーク探索と初期測位報告
void ScanConfirm(Ptr<NodeLocalState> state,
                 Ptr<LrWpanNetDevice> device,
                 MlmeScanConfirmParams params);

// 【Step 5】アソシエーション（接続実行と確認）
void AssociateIndication(int anchorId,
                         Ptr<LrWpanNetDevice> device,
                         MlmeAssociateIndicationParams params);
void AssociateConfirm(Ptr<NodeLocalState> state,
                      Ptr<LrWpanNetDevice> device,
                      MlmeAssociateConfirmParams params);

} // namespace lrwpan
} // namespace ns3

#endif // SOM_LOCALIZATION_PROTOCOL_H