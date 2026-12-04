#ifndef ATG_ENGINE_SIM_VEHICLE_NODE_H
#define ATG_ENGINE_SIM_VEHICLE_NODE_H

#include "object_reference_node.h"

#include "engine_sim.h"

namespace es_script {

    class VehicleNode : public ObjectReferenceNode<VehicleNode> {
    public:
        VehicleNode() { /* void */ }
        virtual ~VehicleNode() { /* void */ }

        void generate(Vehicle *vehicle) const
        {
            vehicle->initialize(m_parameters);
        }

    protected:
        virtual void registerInputs() {
            addInput("mass", &m_parameters.mass);
            addInput("drag_coefficient", &m_parameters.dragCoefficient);
            addInput("cross_sectional_area", &m_parameters.crossSectionArea);
            addInput("diff_ratio", &m_parameters.diffRatio);
            addInput("tire_radius", &m_parameters.tireRadius);
            addInput("rolling_resistance", &m_parameters.rollingResistance);
            addInput("max_brake_force", &m_parameters.maxBrakeForce);

            // Optional Community Edition parameters accepted for compatibility
            addInput("stiffness", &m_unusedFloat);
            addInput("damping", &m_unusedFloat);
            addInput("max_flex", &m_unusedFloat);
            addInput("limit_flex", &m_unusedBool);
            addInput("simulate_flex", &m_unusedBool);
            addInput("coeff_static_friction", &m_unusedFloat);
            addInput("coeff_dynamic_friction", &m_unusedFloat);
            addInput("wheel_base", &m_unusedFloat);
            addInput("track", &m_unusedFloat);
            addInput("max_brake_torque", &m_unusedFloat);
            addInput("center_of_mass", &m_unusedFloat);
            addInput("weight_transfer_bias", &m_unusedFloat);
            addInput("vehicle_asset_file", &m_unusedString);

            ObjectReferenceNode<VehicleNode>::registerInputs();
        }

        virtual void _evaluate() {           
            setOutput(this);
            // Read inputs
            readAllInputs();

        }

        Vehicle::Parameters m_parameters;
        double m_unusedFloat = 0.0;
        bool m_unusedBool = false;
        std::string m_unusedString;
    };

} /* namespace es_script */

#endif /* ATG_ENGINE_SIM_VEHICLE_NODE_H */
