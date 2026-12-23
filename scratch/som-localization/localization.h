#ifndef SOM_LOCALIZATION_LOCALIZATION_H
#define SOM_LOCALIZATION_LOCALIZATION_H

#include "sim-config.h"

namespace ns3
{
namespace lrwpan
{

// 補助関数群（測距・三辺測量・領域制約・バイアス補正）
double Distance2d(const Vector& a, const Vector& b);
double EstimateDistanceFromRssi(int8_t rssi);
double GetBiasCorrectionFactorForDistance(double estDist2d);
Vector TrilateratePosition(double d1, double d2, double d3);
Vector ClosestPointOnSegment(const Vector& p, const Vector& a, const Vector& b);
Vector ClampToTriangle(const Vector& p,
                       const Vector& a,
                       const Vector& b,
                       const Vector& c,
                       double& outClampDist);

// 【Step 4】全端末一括：バイアス補正 ＋ 領域制約 ＋ 重み付き反復補正
void ExecuteGlobalSomAndSchedule();

} // namespace lrwpan
} // namespace ns3

#endif // SOM_LOCALIZATION_LOCALIZATION_H