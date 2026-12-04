#ifndef ATG_ENGINE_SIM_FORCED_INDUCTION_H
#define ATG_ENGINE_SIM_FORCED_INDUCTION_H

#include "crankshaft.h"
#include "exhaust_system.h"
#include "gas_system.h"
#include "intake.h"
#include "scs.h"
#include "units.h"

#include <vector>

class Supercharger : public atg_scs::ForceGenerator {
public:
    enum class Type {
        TwinScrew = 0,
        Roots = 1,
        Centrifugal = 2
    };

    struct Parameters {
        Type type = Type::TwinScrew;
        Intake *intake = nullptr;
        Crankshaft *crankshaft = nullptr;

        double pulleyRatio = 2.36;
        double displacement = units::volume(2.4, units::L);
        double volumetricEfficiency = 0.90;
        double adiabaticEfficiency = 0.72;
        double maxBoost = units::pressure(11.6, units::psi);
        double bypassThreshold = 0.35;
        double bypassFlowK = 0.015;
        double intercoolerEffectiveness = 0.80;
        double impellerDiameter = 0.095;
        double compressorFlowK = GasSystem::k_carb(950.0);
        double mechanicalLossTorque = units::torque(2.0, units::ft_lb);
        double chargePipeVolume = units::volume(4.0, units::L);
    };

public:
    Supercharger();
    virtual ~Supercharger();

    void initialize(const Parameters &params);
    virtual void destroy();

    void process(double dt);
    virtual void apply(atg_scs::SystemState *system) override;

    inline double getRpm() const { return m_rotorRpm; }
    inline double getBoost() const { return m_boostPressure; }
    inline double getCrankLoadTorque() const { return m_crankLoadTorque; }
    inline double getPowerDraw() const { return m_powerDraw; }
    inline double getBypassOpen() const { return m_bypassOpen; }
    inline double getOutletTemperature() const { return m_outletTemperature; }
    inline Intake *getIntake() const { return m_intake; }

protected:
    Parameters m_params;
    Intake *m_intake = nullptr;
    Crankshaft *m_crankshaft = nullptr;
    GasSystem m_atmosphere;

    double m_rotorRpm = 0.0;
    double m_boostPressure = 0.0;
    double m_crankLoadTorque = 0.0;
    double m_powerDraw = 0.0;
    double m_bypassOpen = 0.0;
    double m_outletTemperature = units::celcius(25.0);
};

class Turbocharger {
public:
    struct Parameters {
        Intake *intake = nullptr;
        std::vector<ExhaustSystem *> exhaustSystems;

        double turbineDiameter = 0.068;
        double compressorDiameter = 0.070;
        double rotorInertia = 3.0e-5;
        double compressorEfficiency = 0.75;
        double turbineEfficiency = 0.76;
        double bearingFriction = 0.012;
        double turbineFlowK = GasSystem::k_carb(260.0);
        double wastegateFlowK = GasSystem::k_carb(950.0);
        double compressorFlowK = GasSystem::k_carb(900.0);
        double maxBoost = units::pressure(18.0, units::psi);
        double wastegateGain = units::pressure(2.0, units::psi);
        double bovThreshold = units::pressure(2.0, units::psi);
        double bovFlowK = 0.018;
        double intercoolerEffectiveness = 0.82;
        double maxSpeed = units::rpm(160000.0);
        double chargePipeVolume = units::volume(4.5, units::L);
    };

public:
    Turbocharger();
    ~Turbocharger();

    void initialize(const Parameters &params);
    void destroy();

    void process(double dt);

    inline double getRpm() const { return units::toRpm(m_shaftSpeed); }
    inline double getShaftSpeed() const { return m_shaftSpeed; }
    inline double getBoost() const { return m_boostPressure; }
    inline double getWastegateOpen() const { return m_wastegateOpen; }
    inline double getBovOpen() const { return m_bovOpen; }
    inline double getTurbinePower() const { return m_turbinePower; }
    inline double getCompressorPower() const { return m_compressorPower; }
    inline double getOutletTemperature() const { return m_outletTemperature; }
    inline Intake *getIntake() const { return m_intake; }

protected:
    Parameters m_params;
    Intake *m_intake = nullptr;
    std::vector<ExhaustSystem *> m_exhaustSystems;
    GasSystem m_atmosphere;

    double m_shaftSpeed = 50.0;
    double m_boostPressure = 0.0;
    double m_wastegateOpen = 0.0;
    double m_bovOpen = 0.0;
    double m_turbinePower = 0.0;
    double m_compressorPower = 0.0;
    double m_outletTemperature = units::celcius(25.0);
};

#endif /* ATG_ENGINE_SIM_FORCED_INDUCTION_H */
