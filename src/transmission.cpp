#include "../include/transmission.h"

#include "../include/constants.h"
#include "../include/units.h"

#include <algorithm>
#include <cmath>
#include <cstring>

Transmission::Transmission() {
    m_gear = -1;
    m_newGear = -1;
    m_gearCount = 0;
    m_gearRatios = nullptr;
    m_maxClutchTorque = units::torque(1000.0, units::ft_lb);
    m_rotatingMass = nullptr;
    m_vehicle = nullptr;
    m_clutchPressure = 0.0;
}

Transmission::~Transmission() {
    if (m_gearRatios != nullptr) {
        delete[] m_gearRatios;
    }

    m_gearRatios = nullptr;
}

void Transmission::initialize(const Parameters &params) {
    m_gearCount = params.GearCount;
    m_maxClutchTorque = params.MaxClutchTorque;
    m_gearRatios = new double[params.GearCount];
    memcpy(m_gearRatios, params.GearRatios, sizeof(double) * m_gearCount);

    m_isCvt = params.IsCvt;
    m_cvtMinRatio = params.CvtMinRatio;
    m_cvtMaxRatio = params.CvtMaxRatio;
    m_cvtMinRpm = (params.CvtMinRpm > 0.0) ? params.CvtMinRpm : units::rpm(1500.0);
    m_cvtMaxRpm = (params.CvtMaxRpm > 0.0) ? params.CvtMaxRpm : units::rpm(6000.0);
    m_cvtStepShiftThrottle = params.CvtStepShiftThrottle;
    m_cvtStepCount = std::max(0, params.CvtStepCount);
    m_cvtKickdownDelay = std::max(0.0, params.CvtKickdownDelay);
    m_cvtLowSpeedLimit = std::max(0.0, params.CvtLowSpeedLimit);
    m_cvtLowSpeedTorqueFactor = std::clamp(params.CvtLowSpeedTorqueFactor, 0.1, 1.0);
    m_cvtStallRpm = std::max(0.0, params.CvtStallRpm);
    m_cvtLockupSpeed = std::max(0.0, params.CvtLockupSpeed);
    m_cvtRevHangDuration = std::max(0.0, params.CvtRevHangDuration);
    m_cvtCoastTau = std::max(0.0, params.CvtCoastTau);
    m_cvtStepActive = false;
    m_cvtStepIndex = 0;
    m_currentCvtRatio = m_cvtMaxRatio;
    m_cvtKickdownWaiting = false;
    m_cvtKickingDown = false;
    m_cvtKickdownTimer = 0.0;
    m_cvtHeldRatio = m_cvtMaxRatio;
    m_cvtStepCooldown = 0.0;
    m_cvtThrottleEnvelope = 0.0;
    m_cvtRevHangTimer = 0.0;
    m_cvtRevHangRatio = m_cvtMaxRatio;
    m_cvtRevHangStartThrottle = 0.0;
    m_cvtDashpotOpen = 0.0;
}

void Transmission::update(double dt) {
    if (m_gear == -1) {
        m_clutchConstraint.m_minTorque = 0;
        m_clutchConstraint.m_maxTorque = 0;
        if (m_isCvt) {
            m_currentCvtRatio = m_cvtMaxRatio;
            m_cvtStepActive = false;
            m_cvtStepIndex = 0;
            m_cvtKickdownWaiting = false;
            m_cvtKickingDown = false;
            m_cvtKickdownTimer = 0.0;
            m_cvtHeldRatio = m_cvtMaxRatio;
            m_cvtStepCooldown = 0.0;
            m_cvtThrottleEnvelope = 0.0;
            m_cvtRevHangTimer = 0.0;
            m_cvtRevHangRatio = m_cvtMaxRatio;
            m_cvtRevHangStartThrottle = 0.0;
            m_cvtDashpotOpen = 0.0;
        }
    }
    else {
        m_clutchConstraint.m_minTorque = -m_maxClutchTorque * m_clutchPressure;
        m_clutchConstraint.m_maxTorque = m_maxClutchTorque * m_clutchPressure;

        if (m_isCvt && m_vehicle != nullptr && m_engine != nullptr && m_rotatingMass != nullptr) {
            // Engine::update() sets m_engine throttle from driver input right before Transmission::update().
            const double driverThrottleOpen = std::clamp(1.0 - m_engine->getThrottle(), 0.0, 1.0);
            const double vCar = m_vehicle->getSpeed();
            const double tireRadius = m_vehicle->getTireRadius();
            const double diffRatio = m_vehicle->getDiffRatio();

            // Subtle DBW throttle dashpot on snap release above idle to smooth overrun transition
            if (m_cvtRevHangDuration > 0.0) {
                if (driverThrottleOpen >= m_cvtDashpotOpen) {
                    m_cvtDashpotOpen = driverThrottleOpen;
                }
                else {
                    const double engineRpm = std::abs(m_engine->getRpm());
                    constexpr double dashpotCap = 0.022;
                    if (engineRpm > 1250.0 && m_cvtDashpotOpen > driverThrottleOpen) {
                        m_cvtDashpotOpen = std::min(m_cvtDashpotOpen, std::max(driverThrottleOpen, dashpotCap));
                        const double dashpotAlpha = 1.0 - std::exp(-dt / 0.12);
                        m_cvtDashpotOpen += (driverThrottleOpen - m_cvtDashpotOpen) * dashpotAlpha;
                        if (m_cvtDashpotOpen > driverThrottleOpen) {
                            m_engine->setThrottle(1.0 - m_cvtDashpotOpen);
                        }
                    }
                    else {
                        m_cvtDashpotOpen = driverThrottleOpen;
                    }
                }
            }

            // Low-speed DBW torque/HP management beneath cvt_low_speed_limit (e.g. 30 mph)
            if (m_cvtLowSpeedLimit > 0.0 && vCar < m_cvtLowSpeedLimit) {
                const double rampRaw = std::clamp(
                    (vCar - 0.30 * m_cvtLowSpeedLimit) / (0.70 * m_cvtLowSpeedLimit),
                    0.0,
                    1.0);
                const double rampSmooth = rampRaw * rampRaw * (3.0 - 2.0 * rampRaw);
                const double allowedTorqueFrac =
                    m_cvtLowSpeedTorqueFactor + (1.0 - m_cvtLowSpeedTorqueFactor) * rampSmooth;
                const double maxFlow = std::clamp(0.10 + 0.90 * std::pow(allowedTorqueFrac, 1.4), 0.12, 1.0);
                const double minClosedThrottle = std::clamp(std::acos(maxFlow) / (0.5 * constants::pi), 0.0, 1.0);
                const double maxOpen = 1.0 - minClosedThrottle;
                if (driverThrottleOpen > maxOpen) {
                    m_engine->setThrottle(1.0 - maxOpen);
                }
            }

            // Lightweight fluid-coupling slip at launch & smooth lockup by cvt_lockup_speed
            if (m_cvtStallRpm > 0.0 && m_cvtLockupSpeed > 0.0) {
                const double lockStart = 0.60 * m_cvtLockupSpeed;
                const double lockRaw = std::clamp(
                    (vCar - lockStart) / std::max(0.1, m_cvtLockupSpeed - lockStart),
                    0.0,
                    1.0);
                const double lockBlend = lockRaw * lockRaw * (3.0 - 2.0 * lockRaw);

                if (lockBlend < 1.0) {
                    const double rawOmegaE = m_engine->getOutputCrankshaft()->m_body.v_theta;
                    const double omegaE = std::abs(rawOmegaE);
                    const double omegaT = std::abs(m_rotatingMass->v_theta);
                    const double sr = (omegaE > 1.0) ? std::clamp(omegaT / omegaE, 0.0, 1.0) : 0.0;
                    const double idleFloor = std::min(units::rpm(950.0), 0.5 * m_cvtStallRpm);
                    const double effectiveSpan = std::max(1.0, m_cvtStallRpm - idleFloor);
                    const double omegaExcess = std::max(0.0, omegaE - idleFloor) / effectiveSpan;
                    const double stallRefTorque = std::min(m_maxClutchTorque, units::torque(145.0, units::ft_lb));
                    const double tcDrive = stallRefTorque * (omegaExcess * omegaExcess) * (1.0 - sr * sr);
                    const double tcCoast = units::torque(15.0, units::ft_lb);

                    const double unlockedDrive = std::clamp(tcDrive, 0.0, m_maxClutchTorque) * m_clutchPressure;
                    const double unlockedCoast = std::min(m_maxClutchTorque, tcCoast) * m_clutchPressure;

                    const double lockedTorque = m_maxClutchTorque * m_clutchPressure;
                    const double driveLimit = unlockedDrive + (lockedTorque - unlockedDrive) * lockBlend;
                    const double coastLimit = unlockedCoast + (lockedTorque - unlockedCoast) * lockBlend;

                    // CW crankshafts spin with v_theta <= 0: driving the car (v_theta_car < 0) requires lambda < 0 (m_minTorque).
                    if (rawOmegaE <= 0.0) {
                        m_clutchConstraint.m_minTorque = -driveLimit;
                        m_clutchConstraint.m_maxTorque = coastLimit;
                    }
                    else {
                        m_clutchConstraint.m_minTorque = -coastLimit;
                        m_clutchConstraint.m_maxTorque = driveLimit;
                    }
                }
            }

            auto stepRatioFor = [&](int idx) {
                const double t = static_cast<double>(idx) / static_cast<double>(m_cvtStepCount - 1);
                return m_cvtMaxRatio * std::pow(m_cvtMinRatio / m_cvtMaxRatio, t);
            };
            auto stepRpmAtSpeed = [&](int idx) {
                return units::toRpm((vCar * diffRatio * stepRatioFor(idx)) / std::max(0.05, tireRadius));
            };

            const bool stepsEnabled =
                (m_cvtStepCount >= 2) &&
                (m_cvtStepShiftThrottle > 0.0) &&
                (m_cvtStepShiftThrottle < 1.0);

            const double tNorm = stepsEnabled
                ? std::clamp(
                    (driverThrottleOpen - m_cvtStepShiftThrottle) /
                        std::max(0.05, 1.0 - m_cvtStepShiftThrottle),
                    0.0,
                    1.0)
                : 0.0;
            const double maxRpmVal = units::toRpm(m_cvtMaxRpm);
            const double upshiftRpm = maxRpmVal * (0.76 + 0.22 * tNorm);
            const double downshiftRpm = maxRpmVal * (0.38 + 0.16 * tNorm);

            auto pickBestStepForKickdown = [&]() {
                int best = m_cvtStepCount - 1;
                for (int i = 0; i < m_cvtStepCount; ++i) {
                    if (stepRpmAtSpeed(i) <= upshiftRpm * 0.94) {
                        best = i;
                        break;
                    }
                }
                return best;
            };

            const double targetOmega = m_cvtMinRpm + driverThrottleOpen * (m_cvtMaxRpm - m_cvtMinRpm);
            const double variatorIdeal = (vCar > 0.5)
                ? (targetOmega * tireRadius) / (diffRatio * vCar)
                : m_cvtMaxRatio;
            const double variatorDesired = std::clamp(variatorIdeal, m_cvtMinRatio, m_cvtMaxRatio);

            if (driverThrottleOpen >= m_cvtThrottleEnvelope) {
                m_cvtThrottleEnvelope = driverThrottleOpen;
            }
            else {
                const double envAlpha = 1.0 - std::exp(-dt / 0.30);
                m_cvtThrottleEnvelope += (driverThrottleOpen - m_cvtThrottleEnvelope) * envAlpha;
            }

            if (m_cvtRevHangTimer > 0.0) {
                m_cvtRevHangTimer = std::max(0.0, m_cvtRevHangTimer - dt);
                m_cvtRevHangStartThrottle = std::min(m_cvtRevHangStartThrottle, driverThrottleOpen);
                const bool throttleReapplied =
                    (driverThrottleOpen >= m_cvtRevHangStartThrottle + 0.06) &&
                    (driverThrottleOpen >= 0.08);
                if (throttleReapplied || variatorDesired >= m_cvtRevHangRatio * 0.99) {
                    m_cvtRevHangTimer = 0.0;
                }
            }
            else if (m_cvtRevHangDuration > 0.0 &&
                     !m_cvtKickdownWaiting &&
                     vCar > 1.0)
            {
                const double throttleDrop = m_cvtThrottleEnvelope - driverThrottleOpen;
                const bool throttleReleased =
                    (driverThrottleOpen < 0.08 || driverThrottleOpen < m_cvtThrottleEnvelope * 0.35) &&
                    (throttleDrop >= 0.025);
                const bool wouldDropRpm =
                    (variatorDesired < m_currentCvtRatio * 0.97) ||
                    (m_cvtStepActive && driverThrottleOpen < std::max(0.0, m_cvtStepShiftThrottle - 0.08));

                if (throttleReleased && wouldDropRpm) {
                    const double dropScale = std::clamp(0.60 + 0.40 * (throttleDrop / 0.40), 0.60, 1.0);
                    m_cvtRevHangTimer = m_cvtRevHangDuration * dropScale;
                    m_cvtRevHangRatio = m_currentCvtRatio;
                    m_cvtRevHangStartThrottle = driverThrottleOpen;
                    m_cvtThrottleEnvelope = driverThrottleOpen;
                }
            }

            const bool wantsStepEntry =
                stepsEnabled && !m_cvtStepActive && (driverThrottleOpen >= m_cvtStepShiftThrottle);
            const double candidateDesired = wantsStepEntry
                ? stepRatioFor(pickBestStepForKickdown())
                : variatorDesired;

            if (m_cvtStepCooldown > 0.0) {
                m_cvtStepCooldown = std::max(0.0, m_cvtStepCooldown - dt);
            }

            // Real Xtronic loads down in the current tall ratio for ~0.5s before kicking down into low
            if (m_cvtKickdownWaiting) {
                m_cvtKickdownTimer -= dt;
                if (driverThrottleOpen < 0.12 || candidateDesired <= m_cvtHeldRatio * 1.05) {
                    m_cvtKickdownWaiting = false;
                    m_cvtKickdownTimer = 0.0;
                }
                else if (m_cvtKickdownTimer <= 0.0) {
                    m_cvtKickdownWaiting = false;
                    m_cvtKickdownTimer = 0.0;
                    m_cvtKickingDown = true;
                }
            }
            else if (!m_cvtKickingDown &&
                     m_cvtKickdownDelay > 0.0 &&
                     vCar > 4.0 &&
                     m_currentCvtRatio < m_cvtMaxRatio * 0.88 &&
                     !m_cvtStepActive &&
                     candidateDesired > m_currentCvtRatio * 1.15)
            {
                m_cvtKickdownWaiting = true;
                m_cvtKickdownTimer = m_cvtKickdownDelay;
                m_cvtHeldRatio = m_currentCvtRatio;
            }

            double desiredRatio = m_currentCvtRatio;
            double responseTau = 0.18;

            if (m_cvtKickdownWaiting) {
                desiredRatio = m_cvtHeldRatio;
                responseTau = 0.08;
            }
            else if (m_cvtRevHangTimer > 0.0) {
                desiredRatio = std::max(variatorDesired, m_cvtRevHangRatio);
                responseTau = 0.08;
            }
            else {
                if (stepsEnabled) {
                    if (!m_cvtStepActive && driverThrottleOpen >= m_cvtStepShiftThrottle) {
                        m_cvtStepActive = true;
                        m_cvtStepIndex = pickBestStepForKickdown();
                        m_cvtStepCooldown = 0.25;
                    }
                    else if (m_cvtStepActive &&
                             driverThrottleOpen < std::max(0.0, m_cvtStepShiftThrottle - 0.08))
                    {
                        m_cvtStepActive = false;
                    }
                }
                else {
                    m_cvtStepActive = false;
                }

                if (m_cvtStepActive) {
                    const double currentStepRatio = stepRatioFor(m_cvtStepIndex);
                    const double engineRpm = std::abs(m_engine->getRpm());
                    const double wheelDriveRpm =
                        units::toRpm((vCar * diffRatio * currentStepRatio) / std::max(0.05, tireRadius));

                    if (m_cvtStepCooldown <= 0.0) {
                        if (m_cvtStepIndex + 1 < m_cvtStepCount &&
                            engineRpm >= upshiftRpm &&
                            wheelDriveRpm >= upshiftRpm * 0.88)
                        {
                            ++m_cvtStepIndex;
                            m_cvtStepCooldown = 0.25;
                        }
                        else if (m_cvtStepIndex > 0 &&
                                 engineRpm < downshiftRpm &&
                                 stepRpmAtSpeed(m_cvtStepIndex - 1) <= upshiftRpm * 0.94)
                        {
                            --m_cvtStepIndex;
                            m_cvtStepCooldown = 0.25;
                        }
                    }

                    desiredRatio = stepRatioFor(m_cvtStepIndex);
                    responseTau = (desiredRatio > m_currentCvtRatio) ? 0.28 : 0.18;
                }
                else {
                    desiredRatio = variatorDesired;
                    if (desiredRatio > m_currentCvtRatio) {
                        responseTau = 0.30;
                    }
                    else {
                        const double coastTau = (m_cvtCoastTau > 0.0)
                            ? m_cvtCoastTau
                            : ((m_cvtRevHangDuration > 0.0) ? 0.75 : 0.20);
                        const double liftFactor = 1.0 - std::clamp(driverThrottleOpen / 0.25, 0.0, 1.0);
                        responseTau = (coastTau > 0.28)
                            ? (0.28 + (coastTau - 0.28) * liftFactor)
                            : coastTau;
                    }
                }

                if (m_cvtKickingDown && m_currentCvtRatio >= desiredRatio * 0.96) {
                    m_cvtKickingDown = false;
                }
            }

            const double alpha = 1.0 - std::exp(-dt / responseTau);
            m_currentCvtRatio += (desiredRatio - m_currentCvtRatio) * alpha;

            const double mCar = m_vehicle->getMass();
            const double f = tireRadius / (diffRatio * m_currentCvtRatio);
            const double newI = mCar * f * f;
            if (newI > 1e-6) {
                const double eRot =
                    0.5 * m_rotatingMass->I * m_rotatingMass->v_theta * m_rotatingMass->v_theta;
                const double newVTheta = (m_rotatingMass->v_theta < 0.0)
                    ? -std::sqrt(2.0 * eRot / newI)
                    : std::sqrt(2.0 * eRot / newI);
                m_rotatingMass->I = newI;
                m_rotatingMass->v_theta = newVTheta;
            }
        }
    }
}

void Transmission::addToSystem(
    atg_scs::RigidBodySystem *system,
    atg_scs::RigidBody *rotatingMass,
    Vehicle *vehicle,
    Engine *engine)
{
    m_rotatingMass = rotatingMass;
    m_vehicle = vehicle;
    m_engine = engine;

    m_clutchConstraint.setBody1(&engine->getOutputCrankshaft()->m_body);
    m_clutchConstraint.setBody2(m_rotatingMass);

    system->addConstraint(&m_clutchConstraint);
}

void Transmission::changeGear(int newGear) {
    if (newGear < -1 || newGear >= m_gearCount) return;
    else if (newGear != -1) {
        const double m_car = m_vehicle->getMass();
        const double gear_ratio = m_isCvt ? m_currentCvtRatio : m_gearRatios[newGear];
        const double diff_ratio = m_vehicle->getDiffRatio();
        const double tire_radius = m_vehicle->getTireRadius();
        const double f = tire_radius / (diff_ratio * gear_ratio);

        const double new_I = m_car * f * f;
        const double E_r =
            0.5 * m_rotatingMass->I * m_rotatingMass->v_theta * m_rotatingMass->v_theta;
        const double new_v_theta = m_rotatingMass->v_theta < 0
            ? -std::sqrt(E_r * 2 / new_I)
            : std::sqrt(E_r * 2 / new_I);

        m_rotatingMass->I = new_I;
        m_rotatingMass->p_x = m_rotatingMass->p_y = 0;
        m_rotatingMass->m = m_car;
        m_rotatingMass->v_theta = new_v_theta;
    }

    m_gear = newGear;
}
