//物理層・電波伝搬
#include "phy-setup.h"

#include "ns3/mobility-module.h"
#include "ns3/spectrum-module.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace ns3
{
namespace lrwpan
{

Ptr<PropagationLossModel> CreateTwoRayWithShadowingModel(bool enableShadowing,
                                                         double sigmaDb,
                                                         int64_t randomStream)
{
    Ptr<TwoRayGroundPropagationLossModel> twoRay = CreateObject<TwoRayGroundPropagationLossModel>();
    twoRay->SetAttribute("Frequency", DoubleValue(CARRIER_FREQ_HZ));
    twoRay->SetAttribute("SystemLoss", DoubleValue(TWO_RAY_SYSTEM_LOSS));
    twoRay->SetAttribute("MinDistance", DoubleValue(TWO_RAY_MIN_DIST_M));
    // MobilityModel に設定した親機(1.5m)・子機(0.15m)の z 座標をそのまま使用するため 0.0 を指定
    twoRay->SetAttribute("HeightAboveZ", DoubleValue(0.0));

    if (enableShadowing && sigmaDb > 0.0)
    {
        Ptr<NormalRandomVariable> shadowRng = CreateObject<NormalRandomVariable>();
        shadowRng->SetAttribute("Mean", DoubleValue(0.0));
        shadowRng->SetAttribute("Variance", DoubleValue(sigmaDb * sigmaDb));
        if (randomStream >= 0)
        {
            shadowRng->SetStream(randomStream);
        }

        // RandomPropagationLossModel は rxPower = txPower - Variable として適用する（平均0の正規分布は対称）
        Ptr<RandomPropagationLossModel> randomLoss = CreateObject<RandomPropagationLossModel>();
        randomLoss->SetAttribute("Variable", PointerValue(shadowRng));
        twoRay->SetNext(randomLoss);
    }

    return twoRay;
}

double GetCoordToChildCrossDistance()
{
    return (4.0 * PI_VAL * COORD_HEIGHT_M * CHILD_HEIGHT_M) / WAVELENGTH_M;
}

double CalcExpectedTwoRayRxDbm(double txPowerDbm, double d3d, double ht, double hr)
{
    if (d3d <= TWO_RAY_MIN_DIST_M)
    {
        return txPowerDbm;
    }
    double dCross = (4.0 * PI_VAL * ht * hr) / WAVELENGTH_M;
    if (d3d <= dCross)
    {
        double num = WAVELENGTH_M * WAVELENGTH_M;
        double den = 16.0 * PI_VAL * PI_VAL * d3d * d3d * TWO_RAY_SYSTEM_LOSS;
        return txPowerDbm + 10.0 * std::log10(num / den);
    }
    double num = ht * ht * hr * hr;
    double den = d3d * d3d * d3d * d3d * TWO_RAY_SYSTEM_LOSS;
    return txPowerDbm + 10.0 * std::log10(num / den);
}

void VerifyTwoRayLinkBudget()
{
    Ptr<PropagationLossModel> testModel =
        CreateTwoRayWithShadowingModel(g_enablePhyShadowing, g_shadowingStdDb, 9999);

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

    std::cout << "\n=== [Step 1-A LINK VERIFICATION] TwoRayGround + Random Empirical Rx Rate (Rx >= "
              << RX_SENSITIVITY_DBM << " dBm, Shadowing=" << (g_enablePhyShadowing ? "ON" : "OFF")
              << ", sigma=" << g_shadowingStdDb << " dB) ===\n";
    std::cout << "    Coord->Child dCross = " << std::fixed << std::setprecision(2)
              << GetCoordToChildCrossDistance() << " m (rssiCross = "
              << CalcExpectedTwoRayRxDbm(COORD_TX_POWER_DBM,
                                         GetCoordToChildCrossDistance(),
                                         COORD_HEIGHT_M,
                                         CHILD_HEIGHT_M)
              << " dBm)\n";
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

void ApplyPhyConfig(Ptr<LrWpanNetDevice> dev, double txPowerDbm, double rxSensDbm)
{
    // 1. PHY PIB属性 phyTransmitPower を正式更新（チャネル切替等で 0 dBm に戻るのを防止）
    PhyPibAttributes pib;
    int8_t pwrInt = static_cast<int8_t>(std::round(txPowerDbm));
    pib.phyTransmitPower = static_cast<uint8_t>(pwrInt & 0x3F);
    dev->GetPhy()->PlmeSetAttributeRequest(phyTransmitPower, &pib);

    // 2. 念のため現行PSDと受信感度も反映
    LrWpanSpectrumValueHelper svh;
    Ptr<SpectrumValue> txPsd = svh.CreateTxPowerSpectralDensity(txPowerDbm, CHANNEL_NUM);
    dev->GetPhy()->SetTxPowerSpectralDensity(txPsd);
    dev->GetPhy()->SetRxSensitivity(rxSensDbm);
}

} // namespace lrwpan
} // namespace ns3