#ifndef ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H
#define ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H

#include "simulator.h"

#include "engine.h"
#include "transmission.h"
#include "combustion_chamber.h"
#include "vehicle.h"
#include "synthesizer.h"
#include "dynamometer.h"
#include "starter_motor.h"
#include "derivative_filter.h"
#include "vehicle_drag_constraint.h"
#include "delay_filter.h"

#include "scs.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

class PistonEngineSimulator : public Simulator {
    public:
        PistonEngineSimulator();
        virtual ~PistonEngineSimulator() override;

        void loadSimulation(Engine *engine, Vehicle *vehicle, Transmission *transmission);

        virtual void startFrame(double dt) override;
        virtual double getTotalExhaustFlow() const override;
        virtual void endFrame() override;
        virtual void destroy() override;

        void setFluidSimulationSteps(int steps) { m_fluidSimulationSteps = steps; }
        int getFluidSimulationSteps() const { return m_fluidSimulationSteps; }
        int getFluidSimulationFrequency() const { return m_fluidSimulationSteps * getSimulationFrequency(); }
        void setMultithreadingEnabled(bool enabled);

        virtual double getAverageOutputSignal() const override;

        DerivativeFilter m_derivativeFilter;

    protected:
        virtual void simulateStep_() override;

    protected:
        enum class CylinderTask {
            None = 0,
            UpdateChamber,
            FlowCylinderLocal
        };

        void placeAndInitialize();
        void placeCylinder(int i);
        void startCylinderWorkers(int cylinderCount);
        void stopCylinderWorkers();
        void cylinderWorkerLoop(int workerIndex, int totalParticipants);
        void dispatchCylinderTask(CylinderTask task, double dt);
        void executeCylinderRange(CylinderTask task, int startIdx, int endIdx, double dt);
        
    protected:
        virtual void writeToSynthesizer() override;

    protected:
        DelayFilter *m_delayFilters;

        atg_scs::FixedPositionConstraint *m_crankConstraints;
        atg_scs::ClutchConstraint *m_crankshaftLinks;
        atg_scs::RotationFrictionConstraint *m_crankshaftFrictionConstraints;
        atg_scs::LineConstraint *m_cylinderWallConstraints;
        atg_scs::LinkConstraint *m_linkConstraints;
        atg_scs::RigidBody m_vehicleMass;
        VehicleDragConstraint m_vehicleDrag;

        std::chrono::steady_clock::time_point m_simulationStart;
        std::chrono::steady_clock::time_point m_simulationEnd;

        Engine *m_engine;
        Transmission *m_transmission;
        Vehicle *m_vehicle;

        double *m_exhaustFlowStagingBuffer;

        int m_fluidSimulationSteps;

        std::vector<std::thread> m_cylinderWorkers;
        std::mutex m_workerMutex;
        std::condition_variable m_workerBatchCv;
        std::atomic<bool> m_workersRunning{ false };
        std::atomic<bool> m_workerBatchActive{ false };
        std::atomic<uint64_t> m_workerTaskGen{ 0 };
        std::atomic<int> m_workerDoneCount{ 0 };
        CylinderTask m_activeCylinderTask = CylinderTask::None;
        double m_activeTaskDt = 0.0;
        int m_workerCylinderCount = 0;
        bool m_multithreadingEnabled = false;
};

#endif /* ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H */
