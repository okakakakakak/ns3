//測位・座標補正アルゴリズム
#include "localization.h"
#include "phy-setup.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <vector>

namespace ns3
{
namespace lrwpan
{

double Distance2d(const Vector& a, const Vector& b)
{
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

// 【Step 1-A 改変】擬似ノイズを削除し、TwoRayGround の物理層実測RSSI（親機→子機）から2D水平距離を逆算
// 交差距離 dCross (約22.68m, rssiCross 約-57.18dBm) を境に Friis(n=2) と Two-Ray(n=4) の逆算式を切り替える
double EstimateDistanceFromRssi(int8_t rssi)
{
    double rssiVal = static_cast<double>(rssi);
    double dCross = GetCoordToChildCrossDistance();
    double rssiCross = CalcExpectedTwoRayRxDbm(COORD_TX_POWER_DBM, dCross, COORD_HEIGHT_M, CHILD_HEIGHT_M);

    double d3d = 0.0;
    if (rssiVal >= rssiCross)
    {
        // 近距離領域 (d <= dCross): Friis 自由空間式の逆算 (n = 2.0)
        d3d = (WAVELENGTH_M / (4.0 * PI_VAL * std::sqrt(TWO_RAY_SYSTEM_LOSS))) *
              std::pow(10.0, (COORD_TX_POWER_DBM - rssiVal) / 20.0);
    }
    else
    {
        // 遠距離領域 (d > dCross): Two-Ray Ground 式の逆算 (n = 4.0)
        d3d = std::sqrt(COORD_HEIGHT_M * CHILD_HEIGHT_M / std::sqrt(TWO_RAY_SYSTEM_LOSS)) *
              std::pow(10.0, (COORD_TX_POWER_DBM - rssiVal) / 40.0);
    }

    // 親機(1.5m)と子機(0.15m)の高低差 dz = 1.35m を差し引いて水平距離へ変換
    double dz = COORD_HEIGHT_M - CHILD_HEIGHT_M;
    return (d3d > dz) ? std::sqrt(d3d * d3d - dz * dz) : 0.0;
}

// 対数正規シャドウイングによる距離の過大評価バイアスを割り引く係数
// TwoRayGround は dCross を境に実効減衰指数が 2.0 (Friis) と 4.0 (Two-Ray) で切り替わるため距離に応じて算出する
double GetBiasCorrectionFactorForDistance(double estDist2d)
{
    if (!g_enableBiasCorrection || !g_enablePhyShadowing || g_shadowingStdDb <= 0.0)
    {
        return 1.0;
    }
    double dz = COORD_HEIGHT_M - CHILD_HEIGHT_M;
    double estDist3d = std::sqrt(estDist2d * estDist2d + dz * dz);
    double effExponent = (estDist3d <= GetCoordToChildCrossDistance()) ? 2.0 : 4.0;
    double k = (std::log(10.0) / (10.0 * effExponent)) * g_shadowingStdDb;
    return std::exp(-0.5 * k * k);
}

Vector TrilateratePosition(double d1, double d2, double d3)
{
    double x = (d1 * d1 - d2 * d2 + 2500.0) / 100.0;
    double y = (d1 * d1 - d3 * d3 + 3125.0 - 50.0 * x) / 100.0;
    return Vector(x, y, 0.0);
}

// 線分 AB 上で点 P に最も近い点を返す
Vector ClosestPointOnSegment(const Vector& p, const Vector& a, const Vector& b)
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
Vector ClampToTriangle(const Vector& p,
                       const Vector& a,
                       const Vector& b,
                       const Vector& c,
                       double& outClampDist)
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

// ==========================================
// 【Step 4】全端末一括：バイアス補正 ＋ 領域制約 ＋ 重み付き反復補正
// ==========================================
void ExecuteGlobalSomAndSchedule()
{
    for (int a = 0; a < NUM_COORDINATORS; ++a)
    {
        g_somExecuted[a] = true;
    }

    struct NodeItem
    {
        uint32_t id;
        int anchorId;
        Mac16Address shortAddr;
        Vector raw;           // 補正前の生三辺測量座標
        Vector clamped;       // バイアス補正＋領域制約後の初期座標
        Vector som;           // SOM更新中の座標
        double corrDist[NUM_COORDINATORS]; // バイアス補正後のアンカー推定距離
        double clampDist;     // 領域外から押し戻された距離（>0 なら外れ値候補）
    };

    std::vector<NodeItem> items;

    // 全親機のキャッシュを統合（重複nodeIdがある場合は最新キャッシュで上書き）
    std::map<uint32_t, NodeCacheInfo> mergedCache;
    for (int a = 0; a < NUM_COORDINATORS; ++a)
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

        // 1. 距離バイアス補正を適用して再三辺測量（TwoRayGroundの領域別指数に対応）
        for (int k = 0; k < NUM_COORDINATORS; ++k)
        {
            double biasFactor = GetBiasCorrectionFactorForDistance(info.distToAnchor[k]);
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

                    for (int k = 0; k < NUM_COORDINATORS; ++k)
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

} // namespace lrwpan
} // namespace ns3