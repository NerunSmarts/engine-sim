#include "../include/forced_induction.h"

#include "../include/constants.h"

#include <algorithm>
#include <cmath>

namespace {
    constexpr double kAirSpecificHeatMass = 1005.0; // J / (kg * K)
    constexpr double kAirGamma = 1.4;
    constexpr double kGammaExp = (kAirGamma - 1.0) / kAirGamma; // 0.2857142857
    constexpr double kAmbientPressure = units::pressure(1.0, units::atm);
    constexpr double kAmbientTemp = units::celcius(25.0);
    constexpr double kCentrifugalHeadCoeff = 0.62;
    const GasSystem::Mix kPureAirMix(0.0, 0.75, 0.25);
    const GasSystem::Mix kExhaustAirMix(0.0, 1.0, 0.0);

    inline double smoothFactor(double dt, double tau) {
        return (tau > 0.0) ? (1.0 - std::exp(-dt / tau)) : 1.0;
    }

    void coolChargePipe(GasSystem &chargePipe, double dt, double effectiveness) {
        if (effectiveness <= 0.0) return;

        const double T = chargePipe.temperature();
        const double T_target = kAmbientTemp + (1.0 - effectiveness) * std::max(0.0, T - kAmbientTemp);
        const double dT = T_target - T;
        if (std::abs(dT) > 1e-4) {
            chargePipe.changeTemperature(dT * smoothFactor(dt, 0.015), chargePipe.n());
        }
    }
} /* namespace */

Supercharger::Supercharger() {
    /* void */
}

Supercharger::~Supercharger() {
    /* void */
}

void Supercharger::initialize(const Parameters &params) {
    m_params = params;
    m_intake = params.intake;
    m_crankshaft = params.crankshaft;

    m_rotorRpm = 0.0;
    m_boostPressure = 0.0;
    m_crankLoadTorque = 0.0;
    m_powerDraw = 0.0;
    m_bypassOpen = 0.0;
    m_outletTemperature = kAmbientTemp;

    m_atmosphere.initialize(
        kAmbientPressure,
        units::volume(1000.0, units::m3),
        kAmbientTemp,
        kPureAirMix);
    m_atmosphere.setGeometry(
        units::distance(100.0, units::m),
        units::distance(100.0, units::m),
        1.0,
        0.0);

    if (m_intake != nullptr) {
        m_intake->enableForcedInduction(params.chargePipeVolume);
    }
}

void Supercharger::destroy() {
    m_intake = nullptr;
    m_crankshaft = nullptr;
}

void Supercharger::process(double dt) {
    if (m_intake == nullptr || m_crankshaft == nullptr || dt <= 0.0) {
        return;
    }

    GasSystem &chargePipe = m_intake->m_chargePipe;
    const double P_charge = chargePipe.pressure();
    const double T_charge = chargePipe.temperature();

    const double omegaEng = std::abs(m_crankshaft->m_body.v_theta);
    const double omegaSc = omegaEng * std::max(0.1, m_params.pulleyRatio);
    m_rotorRpm = units::toRpm(omegaSc);

    const double pressureRatio = std::max(1.0, P_charge / kAmbientPressure);
    const double etaC = std::clamp(m_params.adiabaticEfficiency, 0.30, 0.95);
    const double T_comp = kAmbientTemp * (1.0 + (std::pow(pressureRatio, kGammaExp) - 1.0) / etaC);
    const double icEff = std::clamp(m_params.intercoolerEffectiveness, 0.0, 0.98);
    const double T_cooled = T_comp - icEff * (T_comp - kAmbientTemp);
    m_outletTemperature = T_cooled;

    const int dof = chargePipe.degreesOfFreedom();
    const double hcr = chargePipe.heatCapacityRatio();
    const double cpMolar = 0.5 * (dof + 2) * constants::R;

    double dnPump = 0.0;

    if (m_params.type == Type::Centrifugal) {
        const double tipSpeed = omegaSc * (0.5 * m_params.impellerDiameter);
        const double headRatio = kCentrifugalHeadCoeff * (tipSpeed * tipSpeed) / (kAirSpecificHeatMass * kAmbientTemp);
        const double piCap = std::pow(1.0 + std::max(0.0, headRatio), kAirGamma / (kAirGamma - 1.0));
        const double P_cap = kAmbientPressure * piCap;

        if (P_cap > P_charge) {
            const double rate = GasSystem::flowRate(
                m_params.compressorFlowK,
                P_cap,
                P_charge,
                T_comp,
                T_charge,
                hcr,
                GasSystem::chokedFlowLimit(dof),
                GasSystem::chokedFlowRate(dof));
            const double nTarget = (P_cap * chargePipe.volume()) / (constants::R * std::max(150.0, T_charge));
            const double dnMax = std::max(0.0, nTarget - chargePipe.n());
            dnPump = std::min(std::max(0.0, rate * dt), dnMax);
        }
    }
    else {
        const double revPerSec = omegaSc / (2.0 * constants::pi);
        const double slipFactor = (m_params.type == Type::Roots) ? 0.14 : 0.06;
        const double effectiveVe = std::max(
            0.15,
            m_params.volumetricEfficiency - slipFactor * std::max(0.0, pressureRatio - 1.0));
        const double volFlow = m_params.displacement * revPerSec * effectiveVe;
        const double molarFlow = (kAmbientPressure * volFlow) / (constants::R * kAmbientTemp);
        dnPump = std::max(0.0, molarFlow * dt);
    }

    if (dnPump > 0.0) {
        chargePipe.gainN(
            dnPump,
            GasSystem::kineticEnergyPerMol(T_cooled, dof),
            kPureAirMix);
    }

    const double P_afterPump = chargePipe.pressure();
    const double throttleOpen = m_intake->getThrottleOpenFraction();
    double throttleBypass = 0.0;
    if (m_params.bypassThreshold > 0.0 && throttleOpen < m_params.bypassThreshold) {
        throttleBypass = (m_params.bypassThreshold - throttleOpen) / m_params.bypassThreshold;
    }

    double boostBypass = 0.0;
    const double P_target = kAmbientPressure + m_params.maxBoost;
    if (P_afterPump > P_target) {
        boostBypass = std::min(
            1.0,
            (P_afterPump - P_target) / units::pressure(1.5, units::psi));
    }

    const double bypassTarget = std::clamp(std::max(throttleBypass, boostBypass), 0.0, 1.0);
    m_bypassOpen += (bypassTarget - m_bypassOpen) * smoothFactor(dt, 0.004);

    if (m_bypassOpen > 1e-4 && m_params.bypassFlowK > 0.0) {
        m_atmosphere.reset(kAmbientPressure, kAmbientTemp, kPureAirMix);
        GasSystem::FlowParameters flowParams;
        flowParams.crossSectionArea_0 = m_intake->getPlenumCrossSectionArea();
        flowParams.crossSectionArea_1 = units::area(10.0, units::m2);
        flowParams.direction_x = -1.0;
        flowParams.direction_y = 0.0;
        flowParams.dt = dt;
        flowParams.system_0 = &m_atmosphere;
        flowParams.system_1 = &chargePipe;
        flowParams.k_flow = m_params.bypassFlowK * m_bypassOpen;
        chargePipe.flow(flowParams);
    }

    coolChargePipe(chargePipe, dt, icEff);

    const double molarPumpRate = dnPump / dt;
    const double thermoPower = molarPumpRate * cpMolar * std::max(0.0, T_comp - kAmbientTemp);
    const double speedRamp = std::min(1.0, omegaEng / 8.0);
    const double mechPower = m_params.mechanicalLossTorque * omegaEng * speedRamp;

    m_powerDraw = thermoPower + mechPower;
    m_crankLoadTorque = (omegaEng > 1.0)
        ? (thermoPower / omegaEng) + m_params.mechanicalLossTorque * speedRamp
        : 0.0;
    m_boostPressure = chargePipe.pressure() - kAmbientPressure;
}

void Supercharger::apply(atg_scs::SystemState *system) {
    if (m_crankshaft == nullptr || m_crankLoadTorque <= 0.0) {
        return;
    }

    const double vTheta = m_crankshaft->m_body.v_theta;
    if (std::abs(vTheta) < 0.25) {
        return;
    }

    const double sign = (vTheta > 0.0) ? -1.0 : 1.0;
    system->t[m_crankshaft->m_body.index] += sign * m_crankLoadTorque;
}

Turbocharger::Turbocharger() {
    /* void */
}

Turbocharger::~Turbocharger() {
    /* void */
}

void Turbocharger::initialize(const Parameters &params) {
    m_params = params;
    m_intake = params.intake;
    m_exhaustSystems = params.exhaustSystems;

    m_shaftSpeed = 50.0;
    m_boostPressure = 0.0;
    m_wastegateOpen = 0.0;
    m_bovOpen = 0.0;
    m_turbinePower = 0.0;
    m_compressorPower = 0.0;
    m_outletTemperature = kAmbientTemp;

    m_atmosphere.initialize(
        kAmbientPressure,
        units::volume(1000.0, units::m3),
        kAmbientTemp,
        kExhaustAirMix);
    m_atmosphere.setGeometry(
        units::distance(100.0, units::m),
        units::distance(100.0, units::m),
        1.0,
        0.0);

    if (m_intake != nullptr) {
        m_intake->enableForcedInduction(params.chargePipeVolume);
    }

    for (ExhaustSystem *exhaust : m_exhaustSystems) {
        if (exhaust != nullptr) {
            exhaust->setDrivenByTurbo(true);
        }
    }
}

void Turbocharger::destroy() {
    m_intake = nullptr;
    m_exhaustSystems.clear();
}

void Turbocharger::process(double dt) {
    if (m_intake == nullptr || m_exhaustSystems.empty() || dt <= 0.0) {
        return;
    }

    GasSystem &chargePipe = m_intake->m_chargePipe;
    const double P_charge = chargePipe.pressure();
    const double T_charge = chargePipe.temperature();
    const double P_plenum = m_intake->m_system.pressure();

    const int nExhaust = static_cast<int>(m_exhaustSystems.size());
    const double wgPerBankK = (m_wastegateOpen * m_params.wastegateFlowK) / nExhaust;
    const double turbPerBankK = m_params.turbineFlowK / nExhaust;
    const double etaT = std::clamp(m_params.turbineEfficiency, 0.30, 0.95);

    double totalTurbinePower = 0.0;
    for (ExhaustSystem *exhaust : m_exhaustSystems) {
        if (exhaust == nullptr) continue;

        GasSystem *exhGas = exhaust->getSystem();
        const double P_exh = exhGas->pressure();
        const double T_exh = std::max(200.0, exhGas->temperature());
        const double hcrExh = exhGas->heatCapacityRatio();
        const double cpExhMolar = 0.5 * (exhGas->degreesOfFreedom() + 2) * constants::R;

        m_atmosphere.reset(kAmbientPressure, kAmbientTemp, kExhaustAirMix);
        GasSystem::FlowParameters flowParams;
        flowParams.crossSectionArea_0 = exhaust->getCollectorCrossSectionArea();
        flowParams.crossSectionArea_1 = units::area(10.0, units::m2);
        flowParams.direction_x = 1.0;
        flowParams.direction_y = 0.0;
        flowParams.dt = dt;
        flowParams.system_0 = &m_atmosphere;
        flowParams.system_1 = exhGas;

        double totalOutFlow = 0.0;
        if (wgPerBankK > 1e-9) {
            flowParams.k_flow = wgPerBankK;
            totalOutFlow += exhGas->flow(flowParams);
        }

        flowParams.k_flow = turbPerBankK;
        const double turbFlow = exhGas->flow(flowParams);
        totalOutFlow += turbFlow;
        exhaust->setFlow(totalOutFlow);

        const double dnTurb = std::max(0.0, -turbFlow);
        if (dnTurb > 0.0 && P_exh > kAmbientPressure) {
            const double prTurb = P_exh / kAmbientPressure;
            const double exhExp = (hcrExh - 1.0) / hcrExh;
            const double lowPrScale = std::clamp((prTurb - 1.0) / 0.25, 0.25, 1.0);
            const double deltaH = cpExhMolar * T_exh * (1.0 - std::pow(prTurb, -exhExp)) * etaT * lowPrScale;
            totalTurbinePower += (dnTurb / dt) * deltaH;
        }
    }

    const int dof = chargePipe.degreesOfFreedom();
    const double hcrComp = chargePipe.heatCapacityRatio();
    const double cpAirMolar = 0.5 * (dof + 2) * constants::R;
    const double etaC = std::clamp(m_params.compressorEfficiency, 0.30, 0.95);
    const double icEff = std::clamp(m_params.intercoolerEffectiveness, 0.0, 0.98);

    const double tipSpeed = m_shaftSpeed * (0.5 * m_params.compressorDiameter);
    const double headRatio = kCentrifugalHeadCoeff * (tipSpeed * tipSpeed) / (kAirSpecificHeatMass * kAmbientTemp);
    const double piCap = std::pow(1.0 + std::max(0.0, headRatio), kAirGamma / (kAirGamma - 1.0));
    const double P_cap = kAmbientPressure * piCap;

    const double prActual = std::max(1.02, P_charge / kAmbientPressure);
    const double T_comp = kAmbientTemp * (1.0 + (std::pow(prActual, kGammaExp) - 1.0) / etaC);
    const double T_cooled = T_comp - icEff * (T_comp - kAmbientTemp);
    m_outletTemperature = T_cooled;

    double dnComp = 0.0;
    if (P_cap > P_charge) {
        const double rate = GasSystem::flowRate(
            m_params.compressorFlowK,
            P_cap,
            P_charge,
            T_comp,
            T_charge,
            hcrComp,
            GasSystem::chokedFlowLimit(dof),
            GasSystem::chokedFlowRate(dof));
        const double nTarget = (P_cap * chargePipe.volume()) / (constants::R * std::max(150.0, T_charge));
        const double dnMax = std::max(0.0, nTarget - chargePipe.n());
        dnComp = std::min(std::max(0.0, rate * dt), dnMax);

        if (dnComp > 0.0) {
            chargePipe.gainN(
                dnComp,
                GasSystem::kineticEnergyPerMol(T_cooled, dof),
                kPureAirMix);
        }
    }
    else if (P_charge > P_cap + units::pressure(0.25, units::psi)) {
        // Relieve pressure back through compressor diffuser if shaft speed drops below boost
        m_atmosphere.reset(P_cap, kAmbientTemp, kPureAirMix);
        GasSystem::FlowParameters surgeParams;
        surgeParams.crossSectionArea_0 = m_intake->getPlenumCrossSectionArea();
        surgeParams.crossSectionArea_1 = units::area(10.0, units::m2);
        surgeParams.direction_x = -1.0;
        surgeParams.direction_y = 0.0;
        surgeParams.dt = dt;
        surgeParams.system_0 = &m_atmosphere;
        surgeParams.system_1 = &chargePipe;
        surgeParams.k_flow = m_params.compressorFlowK * 0.20;
        chargePipe.flow(surgeParams);
    }

    const double P_afterComp = chargePipe.pressure();
    const double throttleOpen = m_intake->getThrottleOpenFraction();
    const double deltaChargePlenum = P_afterComp - P_plenum;
    double bovTarget = 0.0;
    if (throttleOpen < 0.35 &&
        deltaChargePlenum > m_params.bovThreshold &&
        P_afterComp > kAmbientPressure + units::pressure(0.5, units::psi))
    {
        bovTarget = std::min(
            1.0,
            (deltaChargePlenum - m_params.bovThreshold) / units::pressure(3.0, units::psi));
    }
    m_bovOpen += (bovTarget - m_bovOpen) * smoothFactor(dt, 0.003);

    if (m_bovOpen > 1e-4 && m_params.bovFlowK > 0.0) {
        m_atmosphere.reset(kAmbientPressure, kAmbientTemp, kPureAirMix);
        GasSystem::FlowParameters flowParams;
        flowParams.crossSectionArea_0 = m_intake->getPlenumCrossSectionArea();
        flowParams.crossSectionArea_1 = units::area(10.0, units::m2);
        flowParams.direction_x = -1.0;
        flowParams.direction_y = 0.0;
        flowParams.dt = dt;
        flowParams.system_0 = &m_atmosphere;
        flowParams.system_1 = &chargePipe;
        flowParams.k_flow = m_params.bovFlowK * m_bovOpen;
        chargePipe.flow(flowParams);
    }

    coolChargePipe(chargePipe, dt, icEff);

    const double P_sense = std::max(chargePipe.pressure(), P_plenum);
    const double wgGain = std::max(units::pressure(0.5, units::psi), m_params.wastegateGain);
    const double wgStart = kAmbientPressure + m_params.maxBoost - 0.5 * wgGain;
    const double wgTarget = std::clamp((P_sense - wgStart) / wgGain, 0.0, 1.0);
    m_wastegateOpen += (wgTarget - m_wastegateOpen) * smoothFactor(dt, 0.008);

    const double molarCompRate = dnComp / dt;
    const double compPower = molarCompRate * cpAirMolar * std::max(0.0, T_comp - kAmbientTemp);

    const double omega = std::max(50.0, m_shaftSpeed);
    const double tauTurb = totalTurbinePower / omega;
    const double tauComp = (compPower / omega) + m_params.bearingFriction + 1.5e-11 * omega * omega;
    const double inertia = std::max(1e-6, m_params.rotorInertia);
    const double alpha = (tauTurb - tauComp) / inertia;

    m_shaftSpeed = std::clamp(m_shaftSpeed + alpha * dt, 50.0, m_params.maxSpeed);
    m_turbinePower = totalTurbinePower;
    m_compressorPower = compPower;
    m_boostPressure = chargePipe.pressure() - kAmbientPressure;
}
