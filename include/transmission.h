#ifndef ATG_ENGINE_SIM_TRANSMISSION_H
#define ATG_ENGINE_SIM_TRANSMISSION_H

#include "vehicle.h"
#include "engine.h"
#include "scs.h"

class Transmission {
    public:
        struct Parameters {
            int GearCount;
            const double *GearRatios;
            double MaxClutchTorque;
            bool IsCvt = false;
            double CvtMinRatio = 0.378;
            double CvtMaxRatio = 2.631;
            double CvtMinRpm = 0.0;
            double CvtMaxRpm = 0.0;
            double CvtStepShiftThrottle = 0.55;
            int CvtStepCount = 6;
            double CvtKickdownDelay = 0.5;
            double CvtLowSpeedLimit = 0.0;
            double CvtLowSpeedTorqueFactor = 0.55;
            double CvtStallRpm = 0.0;
            double CvtLockupSpeed = 0.0;
            double CvtRevHangDuration = 0.0;
            double CvtCoastTau = 0.0;
        };

    public:
        Transmission();
        ~Transmission();

        void initialize(const Parameters &params);
        void update(double dt);
        void addToSystem(
            atg_scs::RigidBodySystem *system,
            atg_scs::RigidBody *rotatingMass,
            Vehicle *vehicle,
            Engine *engine);
        void changeGear(int newGear);
        inline int getGear() const { return m_gear; }
        inline bool isCvt() const { return m_isCvt; }
        inline double getCvtRatio() const { return m_currentCvtRatio; }
        inline double getCvtMinRatio() const { return m_cvtMinRatio; }
        inline double getCvtMaxRatio() const { return m_cvtMaxRatio; }
        inline bool isCvtStepActive() const { return m_isCvt && m_cvtStepActive; }
        inline int getCvtStep() const { return m_cvtStepIndex; }
        inline bool isCvtKickdownWaiting() const { return m_isCvt && m_cvtKickdownWaiting; }
        inline bool isCvtRevHangActive() const { return m_isCvt && m_cvtRevHangTimer > 0.0; }
        inline void setClutchPressure(double pressure) { m_clutchPressure = pressure; }
        inline double getClutchPressure() const { return m_clutchPressure; }

    protected:
        atg_scs::ClutchConstraint m_clutchConstraint;
        atg_scs::RigidBody *m_rotatingMass;
        Vehicle *m_vehicle;
        Engine *m_engine = nullptr;

        int m_gear;
        int m_newGear;
        int m_gearCount;
        double *m_gearRatios;
        double m_maxClutchTorque;
        double m_clutchPressure;

        bool m_isCvt = false;
        double m_cvtMinRatio = 0.378;
        double m_cvtMaxRatio = 2.631;
        double m_cvtMinRpm = 0.0;
        double m_cvtMaxRpm = 0.0;
        double m_cvtStepShiftThrottle = 0.55;
        int m_cvtStepCount = 6;
        bool m_cvtStepActive = false;
        int m_cvtStepIndex = 0;
        double m_currentCvtRatio = 2.631;
        double m_cvtKickdownDelay = 0.5;
        double m_cvtLowSpeedLimit = 0.0;
        double m_cvtLowSpeedTorqueFactor = 0.55;
        double m_cvtStallRpm = 0.0;
        double m_cvtLockupSpeed = 0.0;
        bool m_cvtKickdownWaiting = false;
        bool m_cvtKickingDown = false;
        double m_cvtKickdownTimer = 0.0;
        double m_cvtHeldRatio = 2.631;
        double m_cvtStepCooldown = 0.0;
        double m_cvtRevHangDuration = 0.0;
        double m_cvtCoastTau = 0.0;
        double m_cvtThrottleEnvelope = 0.0;
        double m_cvtRevHangTimer = 0.0;
        double m_cvtRevHangRatio = 2.631;
        double m_cvtRevHangStartThrottle = 0.0;
        double m_cvtDashpotOpen = 0.0;
};

#endif /* ATG_ENGINE_SIM_TRANSMISSION_H */
