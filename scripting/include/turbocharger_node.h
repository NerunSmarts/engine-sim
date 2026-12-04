#ifndef ATG_ENGINE_SIM_TURBOCHARGER_NODE_H
#define ATG_ENGINE_SIM_TURBOCHARGER_NODE_H

#include "object_reference_node.h"

#include "engine_context.h"
#include "engine_sim.h"

#include <vector>

namespace es_script {

    class IntakeNode;
    class ExhaustSystemNode;

    class TurbochargerNode : public ObjectReferenceNode<TurbochargerNode> {
    public:
        TurbochargerNode() { /* void */ }
        virtual ~TurbochargerNode() { /* void */ }

        void addExhaustSystem(ExhaustSystemNode *exhaust) {
            if (exhaust != nullptr) {
                m_exhaustNodes.push_back(exhaust);
            }
        }

        Turbocharger *generate(Engine *engine, IntakeNode *intakeNode, EngineContext *context) {
            if (engine == nullptr || intakeNode == nullptr || context == nullptr) {
                return nullptr;
            }

            Intake *intake = context->getIntake(intakeNode);
            if (intake == nullptr) {
                return nullptr;
            }

            Turbocharger::Parameters params = m_parameters;
            params.intake = intake;
            params.exhaustSystems.clear();
            for (ExhaustSystemNode *exhaustNode : m_exhaustNodes) {
                ExhaustSystem *exhaust = context->getExhaust(exhaustNode);
                if (exhaust != nullptr) {
                    params.exhaustSystems.push_back(exhaust);
                }
            }

            if (params.exhaustSystems.empty()) {
                return nullptr;
            }

            Turbocharger *turbo = new Turbocharger;
            turbo->initialize(params);
            engine->addTurbocharger(turbo);
            return turbo;
        }

    protected:
        virtual void registerInputs() {
            addInput("turbine_diameter", &m_parameters.turbineDiameter);
            addInput("compressor_diameter", &m_parameters.compressorDiameter);
            addInput("rotor_inertia", &m_parameters.rotorInertia);
            addInput("compressor_efficiency", &m_parameters.compressorEfficiency);
            addInput("turbine_efficiency", &m_parameters.turbineEfficiency);
            addInput("bearing_friction", &m_parameters.bearingFriction);
            addInput("turbine_flow_rate", &m_parameters.turbineFlowK);
            addInput("wastegate_flow_rate", &m_parameters.wastegateFlowK);
            addInput("compressor_flow_rate", &m_parameters.compressorFlowK);
            addInput("max_boost", &m_parameters.maxBoost);
            addInput("wastegate_gain", &m_parameters.wastegateGain);
            addInput("bov_threshold", &m_parameters.bovThreshold);
            addInput("bov_flow_rate", &m_parameters.bovFlowK);
            addInput("intercooler_effectiveness", &m_parameters.intercoolerEffectiveness);
            addInput("max_speed", &m_parameters.maxSpeed);
            addInput("charge_pipe_volume", &m_parameters.chargePipeVolume);

            ObjectReferenceNode<TurbochargerNode>::registerInputs();
        }

        virtual void _evaluate() {
            setOutput(this);
            readAllInputs();
        }

        std::vector<ExhaustSystemNode *> m_exhaustNodes;
        Turbocharger::Parameters m_parameters;
    };

} /* namespace es_script */

#endif /* ATG_ENGINE_SIM_TURBOCHARGER_NODE_H */
