#ifndef ATG_ENGINE_SIM_SUPERCHARGER_NODE_H
#define ATG_ENGINE_SIM_SUPERCHARGER_NODE_H

#include "object_reference_node.h"

#include "engine_context.h"
#include "engine_sim.h"

#include <string>

namespace es_script {

    class IntakeNode;

    class SuperchargerNode : public ObjectReferenceNode<SuperchargerNode> {
    public:
        SuperchargerNode() { /* void */ }
        virtual ~SuperchargerNode() { /* void */ }

        Supercharger *generate(Engine *engine, IntakeNode *intakeNode, EngineContext *context) {
            if (engine == nullptr || intakeNode == nullptr || context == nullptr) {
                return nullptr;
            }

            Intake *intake = context->getIntake(intakeNode);
            Crankshaft *crank = engine->getOutputCrankshaft();
            if (intake == nullptr || crank == nullptr) {
                return nullptr;
            }

            Supercharger::Parameters params = m_parameters;
            if (m_type == "roots") {
                params.type = Supercharger::Type::Roots;
            }
            else if (m_type == "centrifugal") {
                params.type = Supercharger::Type::Centrifugal;
            }
            else {
                params.type = Supercharger::Type::TwinScrew;
            }

            params.intake = intake;
            params.crankshaft = crank;

            Supercharger *supercharger = new Supercharger;
            supercharger->initialize(params);
            engine->addSupercharger(supercharger);
            return supercharger;
        }

    protected:
        virtual void registerInputs() {
            addInput("type", &m_type);
            addInput("pulley_ratio", &m_parameters.pulleyRatio);
            addInput("displacement", &m_parameters.displacement);
            addInput("volumetric_efficiency", &m_parameters.volumetricEfficiency);
            addInput("adiabatic_efficiency", &m_parameters.adiabaticEfficiency);
            addInput("max_boost", &m_parameters.maxBoost);
            addInput("bypass_threshold", &m_parameters.bypassThreshold);
            addInput("bypass_flow_rate", &m_parameters.bypassFlowK);
            addInput("intercooler_effectiveness", &m_parameters.intercoolerEffectiveness);
            addInput("impeller_diameter", &m_parameters.impellerDiameter);
            addInput("compressor_flow_rate", &m_parameters.compressorFlowK);
            addInput("mechanical_loss_torque", &m_parameters.mechanicalLossTorque);
            addInput("charge_pipe_volume", &m_parameters.chargePipeVolume);

            ObjectReferenceNode<SuperchargerNode>::registerInputs();
        }

        virtual void _evaluate() {
            setOutput(this);
            readAllInputs();
        }

        std::string m_type = "twin_screw";
        Supercharger::Parameters m_parameters;
    };

} /* namespace es_script */

#endif /* ATG_ENGINE_SIM_SUPERCHARGER_NODE_H */
