#ifndef SOM_LOCALIZATION_PHY_SETUP_H
#define SOM_LOCALIZATION_PHY_SETUP_H

#include "sim-config.h"

#include "ns3/propagation-module.h"

namespace ns3
{
namespace lrwpan
{

// 標準伝搬モデル（TwoRayGround + Random）構築ヘルパおよび理論式
Ptr<PropagationLossModel> CreateTwoRayWithShadowingModel(bool enableShadowing,
                                                         double sigmaDb,
                                                         int64_t randomStream = -1);

// 親機(1.5m) -> 子機(0.15m) における TwoRayGround の交差距離 dCross [m]
double GetCoordToChildCrossDistance();

// 無雑音時の TwoRayGround 理論受信電力 [dBm]（RSSIチェック用）
double CalcExpectedTwoRayRxDbm(double txPowerDbm, double d3d, double ht, double hr);

// Step 1-A 検証用：TwoRayGround + Random における4種リンク到達距離チェック
void VerifyTwoRayLinkBudget();

// PHY 送信電力・受信感度設定ヘルパ
void ApplyPhyConfig(Ptr<LrWpanNetDevice> dev, double txPowerDbm, double rxSensDbm);

} // namespace lrwpan
} // namespace ns3

#endif // SOM_LOCALIZATION_PHY_SETUP_H