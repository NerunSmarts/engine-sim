#ifndef ATG_ENGINE_SIM_TRANSMISSION_NODE_H
#define ATG_ENGINE_SIM_TRANSMISSION_NODE_H

#include "object_reference_node.h"

#include "engine_sim.h"

#include <vector>

namespace es_script {

    class TransmissionNode : public ObjectReferenceNode<TransmissionNode> {
    public:
        TransmissionNode() { /* void */ }
        virtual ~TransmissionNode() { /* void */ }

        void generate(Transmission *transmission) const {
            Transmission::Parameters parameters = m_parameters;
            parameters.GearCount = static_cast<int>(m_gears.size());
            parameters.GearRatios = m_gears.data();

            transmission->initialize(parameters);
        }

        void addGear(double ratio) {
            m_gears.push_back(ratio);
        }

    protected:
        virtual void registerInputs() {
            addInput("max_clutch_torque", &m_parameters.MaxClutchTorque);
            addInput("is_cvt", &m_parameters.IsCvt);
            addInput("cvt_min_ratio", &m_parameters.CvtMinRatio);
            addInput("cvt_max_ratio", &m_parameters.CvtMaxRatio);
            addInput("cvt_min_rpm", &m_parameters.CvtMinRpm);
            addInput("cvt_max_rpm", &m_parameters.CvtMaxRpm);
            addInput("cvt_step_shift_throttle", &m_parameters.CvtStepShiftThrottle);
            addInput("cvt_step_count", &m_parameters.CvtStepCount);
            addInput("cvt_kickdown_delay", &m_parameters.CvtKickdownDelay);
            addInput("cvt_low_speed_limit", &m_parameters.CvtLowSpeedLimit);
            addInput("cvt_low_speed_torque_factor", &m_parameters.CvtLowSpeedTorqueFactor);
            addInput("cvt_stall_rpm", &m_parameters.CvtStallRpm);
            addInput("cvt_lockup_speed", &m_parameters.CvtLockupSpeed);
            addInput("cvt_rev_hang_duration", &m_parameters.CvtRevHangDuration);
            addInput("cvt_coast_tau", &m_parameters.CvtCoastTau);

            // Optional Community Edition parameters accepted for compatibility
            addInput("max_clutch_flex", &m_unusedFloat);
            addInput("limit_clutch_flex", &m_unusedBool);
            addInput("clutch_stiffness", &m_unusedFloat);
            addInput("clutch_damping", &m_unusedFloat);
            addInput("simulate_flex", &m_unusedBool);

            ObjectReferenceNode<TransmissionNode>::registerInputs();
        }

        virtual void _evaluate() {
            setOutput(this);

            // Read inputs
            readAllInputs();
        }

        Transmission::Parameters m_parameters;
        std::vector<double> m_gears;
        double m_unusedFloat = 0.0;
        bool m_unusedBool = false;
    };

} /* namespace es_script */

#endif /* ATG_ENGINE_SIM_TRANSMISSION_NODE_H */
