#include "../include/piston_engine_simulator.h"

#include "../include/constants.h"
#include "../include/units.h"

#include <algorithm>
#include <cmath>
#include <assert.h>
#include <chrono>
#include <set>

PistonEngineSimulator::PistonEngineSimulator() {
    m_engine = nullptr;
    m_transmission = nullptr;
    m_vehicle = nullptr;
    m_delayFilters = nullptr;

    m_crankConstraints = nullptr;
    m_cylinderWallConstraints = nullptr;
    m_linkConstraints = nullptr;
    m_crankshaftFrictionConstraints = nullptr;
    m_crankshaftLinks = nullptr;

    m_exhaustFlowStagingBuffer = nullptr;

    m_derivativeFilter.m_dt = 1.0;
    m_fluidSimulationSteps = 8;
}

PistonEngineSimulator::~PistonEngineSimulator() {
    stopCylinderWorkers();
    assert(m_crankConstraints == nullptr);
    assert(m_cylinderWallConstraints == nullptr);
    assert(m_linkConstraints == nullptr);
    assert(m_crankshaftFrictionConstraints == nullptr);
    assert(m_exhaustFlowStagingBuffer == nullptr);
    assert(m_delayFilters == nullptr);
}

void PistonEngineSimulator::loadSimulation(Engine *engine, Vehicle *vehicle, Transmission *transmission) {
    Simulator::loadSimulation(engine, vehicle, transmission);

    m_engine = engine;
    m_vehicle = vehicle;
    m_transmission = transmission;

    const int crankCount = m_engine->getCrankshaftCount();
    const int cylinderCount = m_engine->getCylinderCount();
    const int linkCount = cylinderCount * 2;

    if (crankCount <= 0) return;

    m_crankConstraints = new atg_scs::FixedPositionConstraint[crankCount];
    m_cylinderWallConstraints = new atg_scs::LineConstraint[cylinderCount];
    m_linkConstraints = new atg_scs::LinkConstraint[linkCount];
    m_crankshaftFrictionConstraints = new atg_scs::RotationFrictionConstraint[crankCount];
    m_crankshaftLinks = new atg_scs::ClutchConstraint[crankCount - 1];
    m_delayFilters = new DelayFilter[cylinderCount];

    const double ks = 5000;
    const double kd = 10;

    for (int i = 0; i < crankCount; ++i) {
        Crankshaft *outputShaft = m_engine->getCrankshaft(0);
        Crankshaft *crankshaft = m_engine->getCrankshaft(i);

        m_crankConstraints[i].setBody(&crankshaft->m_body);
        m_crankConstraints[i].setWorldPosition(
            crankshaft->getPosX(),
            crankshaft->getPosY());
        m_crankConstraints[i].setLocalPosition(0.0, 0.0);
        m_crankConstraints[i].m_kd = kd;
        m_crankConstraints[i].m_ks = ks;

        crankshaft->m_body.p_x = crankshaft->getPosX();
        crankshaft->m_body.p_y = crankshaft->getPosY();
        crankshaft->m_body.theta = 0;
        crankshaft->m_body.m =
            crankshaft->getMass() + crankshaft->getFlywheelMass();
        crankshaft->m_body.I = crankshaft->getMomentOfInertia();

        m_crankshaftFrictionConstraints[i].m_minTorque = -crankshaft->getFrictionTorque();
        m_crankshaftFrictionConstraints[i].m_maxTorque = crankshaft->getFrictionTorque();
        m_crankshaftFrictionConstraints[i].setBody(&m_engine->getCrankshaft(i)->m_body);

        m_system->addRigidBody(&m_engine->getCrankshaft(i)->m_body);
        m_system->addConstraint(&m_crankConstraints[i]);
        m_system->addConstraint(&m_crankshaftFrictionConstraints[i]);

        if (crankshaft != outputShaft) {
            atg_scs::ClutchConstraint *crankLink = &m_crankshaftLinks[i - 1];
            crankLink->setBody1(&outputShaft->m_body);
            crankLink->setBody2(&crankshaft->m_body);

            m_system->addConstraint(crankLink);
        }
    }

    m_transmission->addToSystem(m_system, &m_vehicleMass, m_vehicle, m_engine);
    m_vehicle->addToSystem(m_system, &m_vehicleMass);

    m_vehicleDrag.initialize(&m_vehicleMass, m_vehicle);
    m_system->addConstraint(&m_vehicleDrag);

    m_vehicleBrakes.setBody(&m_vehicleMass);
    m_vehicleBrakes.m_minTorque = 0.0;
    m_vehicleBrakes.m_maxTorque = 0.0;
    m_system->addConstraint(&m_vehicleBrakes);

    m_vehicleMass.reset();
    m_vehicleMass.m = 1.0;
    m_vehicleMass.I = 1.0;
    m_system->addRigidBody(&m_vehicleMass);

    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        ConnectingRod *connectingRod = piston->getRod();

        CylinderBank *bank = piston->getCylinderBank();
        const double dx = std::cos(bank->getAngle() + constants::pi / 2);
        const double dy = std::sin(bank->getAngle() + constants::pi / 2);

        m_cylinderWallConstraints[i].setBody(&piston->m_body);
        m_cylinderWallConstraints[i].m_dx = dx;
        m_cylinderWallConstraints[i].m_dy = dy;
        m_cylinderWallConstraints[i].m_local_x = 0.0;
        m_cylinderWallConstraints[i].m_local_y = piston->getWristPinLocation();
        m_cylinderWallConstraints[i].m_p0_x = bank->getX();
        m_cylinderWallConstraints[i].m_p0_y = bank->getY();
        m_cylinderWallConstraints[i].m_ks = ks;
        m_cylinderWallConstraints[i].m_kd = kd;

        piston->setCylinderConstraint(&m_cylinderWallConstraints[i]);

        m_linkConstraints[i * 2 + 0].setBody1(&connectingRod->m_body);
        m_linkConstraints[i * 2 + 0].setBody2(&piston->m_body);
        m_linkConstraints[i * 2 + 0]
            .setLocalPosition1(0.0, connectingRod->getLittleEndLocal());
        m_linkConstraints[i * 2 + 0].setLocalPosition2(0.0, piston->getWristPinLocation());
        m_linkConstraints[i * 2 + 0].m_ks = ks;
        m_linkConstraints[i * 2 + 0].m_kd = kd;

        double journal_x = 0.0, journal_y = 0.0;
        if (connectingRod->getMasterRod() == nullptr) {
            Crankshaft *crankshaft = connectingRod->getCrankshaft();
            crankshaft->getRodJournalPositionLocal(
                connectingRod->getJournal(),
                &journal_x,
                &journal_y);
            m_linkConstraints[i * 2 + 1].setBody2(&crankshaft->m_body);
        }
        else {
            connectingRod->getMasterRod()->getRodJournalPositionLocal(
                connectingRod->getJournal(),
                &journal_x,
                &journal_y);
            m_linkConstraints[i * 2 + 1].setBody2(&connectingRod->getMasterRod()->m_body);
        }

        m_linkConstraints[i * 2 + 1].setBody1(&connectingRod->m_body);
        m_linkConstraints[i * 2 + 1]
            .setLocalPosition1(0.0, connectingRod->getBigEndLocal());
        m_linkConstraints[i * 2 + 1]
            .setLocalPosition2(journal_x, journal_y);
        m_linkConstraints[i * 2 + 1].m_ks = ks;
        m_linkConstraints[i * 2 + 0].m_kd = kd;

        piston->m_body.m = piston->getMass();
        piston->m_body.I = 1.0;

        connectingRod->m_body.m = connectingRod->getMass();
        connectingRod->m_body.I = connectingRod->getMomentOfInertia();

        m_system->addRigidBody(&piston->m_body);
        m_system->addRigidBody(&connectingRod->m_body);
        m_system->addConstraint(&m_linkConstraints[i * 2 + 0]);
        m_system->addConstraint(&m_linkConstraints[i * 2 + 1]);
        m_system->addConstraint(&m_cylinderWallConstraints[i]);
        m_system->addForceGenerator(m_engine->getChamber(i));
    }

    m_dyno.connectCrankshaft(m_engine->getOutputCrankshaft());
    m_system->addConstraint(&m_dyno);

    m_starterMotor.connectCrankshaft(m_engine->getOutputCrankshaft());
    m_starterMotor.m_maxTorque = m_engine->getStarterTorque();
    m_starterMotor.m_rotationSpeed = -m_engine->getStarterSpeed();
    m_system->addConstraint(&m_starterMotor);

    for (int i = 0; i < m_engine->getSuperchargerCount(); ++i) {
        m_system->addForceGenerator(m_engine->getSupercharger(i));
    }

    placeAndInitialize();
    initializeSynthesizer();
    startCylinderWorkers(cylinderCount);
}

void PistonEngineSimulator::setMultithreadingEnabled(bool enabled) {
    m_multithreadingEnabled = enabled;
    if (!enabled) {
        stopCylinderWorkers();
    }
    else if (m_engine != nullptr) {
        startCylinderWorkers(m_engine->getCylinderCount());
    }
}

void PistonEngineSimulator::startCylinderWorkers(int cylinderCount) {
    stopCylinderWorkers();
    m_workerCylinderCount = cylinderCount;
    if (!m_multithreadingEnabled || cylinderCount < 6) {
        return;
    }

    const unsigned hw = std::thread::hardware_concurrency();
    const int desiredWorkers = (cylinderCount >= 8) ? 3 : 1;
    const int maxWorkers = (hw > 2) ? static_cast<int>(std::min<unsigned>(hw - 2, desiredWorkers)) : 0;
    const int workerCount = std::min(cylinderCount / 2 - 1, maxWorkers);
    if (workerCount <= 0) {
        return;
    }

    m_workersRunning.store(true, std::memory_order_release);
    m_workerBatchActive.store(false, std::memory_order_release);
    m_workerTaskGen.store(0, std::memory_order_release);
    m_workerDoneCount.store(0, std::memory_order_release);

    const int totalParticipants = workerCount + 1;
    m_cylinderWorkers.reserve(static_cast<size_t>(workerCount));
    for (int i = 0; i < workerCount; ++i) {
        m_cylinderWorkers.emplace_back(
            &PistonEngineSimulator::cylinderWorkerLoop,
            this,
            i,
            totalParticipants);
    }
}

void PistonEngineSimulator::stopCylinderWorkers() {
    if (m_cylinderWorkers.empty()) {
        m_workersRunning.store(false, std::memory_order_release);
        m_workerBatchActive.store(false, std::memory_order_release);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(m_workerMutex);
        m_workersRunning.store(false, std::memory_order_release);
        m_workerBatchActive.store(false, std::memory_order_release);
    }
    m_workerTaskGen.fetch_add(1, std::memory_order_release);
    m_workerBatchCv.notify_all();

    for (std::thread &worker : m_cylinderWorkers) {
        if (worker.joinable()) {
            worker.join();
        }
    }
    m_cylinderWorkers.clear();
    m_workerCylinderCount = 0;
}

void PistonEngineSimulator::executeCylinderRange(CylinderTask task, int startIdx, int endIdx, double dt) {
    if (task == CylinderTask::UpdateChamber) {
        for (int i = startIdx; i < endIdx; ++i) {
            m_engine->getChamber(i)->update(dt);
        }
    }
    else if (task == CylinderTask::FlowCylinderLocal) {
        for (int i = startIdx; i < endIdx; ++i) {
            m_engine->getChamber(i)->flowCylinderLocal(dt);
        }
    }
}

void PistonEngineSimulator::cylinderWorkerLoop(int workerIndex, int totalParticipants) {
    uint64_t seenGen = 0;

    while (m_workersRunning.load(std::memory_order_acquire)) {
        if (!m_workerBatchActive.load(std::memory_order_acquire)) {
            std::unique_lock<std::mutex> lock(m_workerMutex);
            m_workerBatchCv.wait(lock, [this] {
                return !m_workersRunning.load(std::memory_order_acquire) ||
                       m_workerBatchActive.load(std::memory_order_acquire);
            });
            continue;
        }

        const uint64_t currentGen = m_workerTaskGen.load(std::memory_order_acquire);
        if (currentGen != seenGen) {
            seenGen = currentGen;
            if (!m_workersRunning.load(std::memory_order_acquire)) {
                break;
            }

            const CylinderTask task = m_activeCylinderTask;
            const double dt = m_activeTaskDt;
            const int nCyl = m_workerCylinderCount;

            if (task != CylinderTask::None && nCyl > 0) {
                const int participantIdx = workerIndex + 1;
                const int begin = (nCyl * participantIdx) / totalParticipants;
                const int end = (nCyl * (participantIdx + 1)) / totalParticipants;
                executeCylinderRange(task, begin, end, dt);
                m_workerDoneCount.fetch_add(1, std::memory_order_release);
            }
        }
        else {
#if defined(__x86_64__) || defined(_M_X64)
            __builtin_ia32_pause();
#else
            std::this_thread::yield();
#endif
        }
    }
}

void PistonEngineSimulator::dispatchCylinderTask(CylinderTask task, double dt) {
    const int cylinderCount = m_engine->getCylinderCount();
    if (m_cylinderWorkers.empty() || !m_workerBatchActive.load(std::memory_order_acquire)) {
        executeCylinderRange(task, 0, cylinderCount, dt);
        return;
    }

    const int workerCount = static_cast<int>(m_cylinderWorkers.size());
    const int totalParticipants = workerCount + 1;

    m_activeCylinderTask = task;
    m_activeTaskDt = dt;
    m_workerDoneCount.store(0, std::memory_order_relaxed);
    m_workerTaskGen.fetch_add(1, std::memory_order_release);

    const int callerEnd = cylinderCount / totalParticipants;
    executeCylinderRange(task, 0, callerEnd, dt);

    while (m_workerDoneCount.load(std::memory_order_acquire) < workerCount) {
#if defined(__x86_64__) || defined(_M_X64)
        __builtin_ia32_pause();
#else
        std::this_thread::yield();
#endif
    }
}

void PistonEngineSimulator::startFrame(double dt) {
    Simulator::startFrame(dt);

    if (simulationSteps() > 0 && !m_cylinderWorkers.empty()) {
        {
            std::lock_guard<std::mutex> lock(m_workerMutex);
            m_workerBatchActive.store(true, std::memory_order_release);
        }
        m_workerBatchCv.notify_all();
    }
}

double PistonEngineSimulator::getAverageOutputSignal() const {
    double sum = 0.0;
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        sum += m_engine->getExhaustSystem(i)->getSystem()->pressure();
    }

    return sum / m_engine->getExhaustSystemCount();
}

void PistonEngineSimulator::placeAndInitialize() {
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        ConnectingRod *rod = m_engine->getConnectingRod(i);

        if (rod->getRodJournalCount() != 0) {
            placeCylinder(i);
        }
    }

    for (int i = 0; i < cylinderCount; ++i) {
        placeCylinder(i);
    }

    for (int i = 0; i < cylinderCount; ++i) {
        m_engine->getChamber(i)->m_system.initialize(
            units::pressure(1.0, units::atm),
            m_engine->getChamber(i)->getVolume(),
            units::celcius(25.0)
        );

        Piston *piston = m_engine->getChamber(i)->getPiston();
        CylinderHead *head = m_engine->getChamber(i)->getCylinderHead();
        ExhaustSystem *exhaust = head->getExhaustSystem(piston->getCylinderIndex());
        const double exhaustLength =
            head->getHeaderPrimaryLength(piston->getCylinderIndex())
            + exhaust->getLength();
        const double speedOfSound = 343.0 * units::m / units::sec;
        const double delay = exhaustLength / speedOfSound;
        m_delayFilters[i].initialize(delay, 10000.0);
    }

    m_engine->getIgnitionModule()->reset();

    m_exhaustFlowStagingBuffer = new double[m_engine->getExhaustSystemCount()];
}

void PistonEngineSimulator::placeCylinder(int i) {
    ConnectingRod *rod = m_engine->getConnectingRod(i);
    Piston *piston = m_engine->getPiston(i);
    CylinderBank *bank = piston->getCylinderBank();

    double p_x, p_y;
    if (rod->getMasterRod() != nullptr) {
        rod->getMasterRod()->getRodJournalPositionGlobal(rod->getJournal(), &p_x, &p_y);
    }
    else {
        rod->getCrankshaft()->getRodJournalPositionGlobal(rod->getJournal(), &p_x, &p_y);
    }

    // (bank->m_x + bank->m_dx * s - p_x)^2 + (bank->m_y + bank->m_dy * s - p_y)^2 = (rod->m_length)^2
    const double a = bank->getDx() * bank->getDx() + bank->getDy() * bank->getDy();
    const double b = -2 * bank->getDx() * (p_x - bank->getX()) - 2 * bank->getDy() * (p_y - bank->getY());
    const double c =
        (p_x - bank->getX()) * (p_x - bank->getX())
        + (p_y - bank->getY()) * (p_y - bank->getY())
        - rod->getLength() * rod->getLength();

    const double det = b * b - 4 * a * c;
    if (det < 0) return;

    const double sqrt_det = std::sqrt(det);
    const double s0 = (-b + sqrt_det) / (2 * a);
    const double s1 = (-b - sqrt_det) / (2 * a);

    const double s = std::max(s0, s1);
    if (s < 0) return;

    const double e_x = s * bank->getDx() + bank->getX();
    const double e_y = s * bank->getDy() + bank->getY();

    const double theta = ((e_y - p_y) > 0)
        ? std::acos((e_x - p_x) / rod->getLength())
        : 2 * constants::pi - std::acos((e_x - p_x) / rod->getLength());
    rod->m_body.theta = theta - constants::pi / 2;

    double cl_x, cl_y;
    rod->m_body.localToWorld(0, rod->getBigEndLocal(), &cl_x, &cl_y);
    rod->m_body.p_x += p_x - cl_x;
    rod->m_body.p_y += p_y - cl_y;

    piston->m_body.p_x = e_x;
    piston->m_body.p_y = e_y;
    piston->m_body.theta = bank->getAngle() + constants::pi;
}

void PistonEngineSimulator::simulateStep_() {
    const double timestep = getTimestep();
    IgnitionModule *im = m_engine->getIgnitionModule();
    im->update(timestep);

    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        if (im->getIgnitionEvent(i)) {
            m_engine->getChamber(i)->ignite();
        }
    }
    dispatchCylinderTask(CylinderTask::UpdateChamber, timestep);

    for (int i = 0; i < cylinderCount; ++i) {
        m_engine->getChamber(i)->resetLastTimestepExhaustFlow();
        m_engine->getChamber(i)->resetLastTimestepIntakeFlow();
    }

    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    const int intakeCount = m_engine->getIntakeCount();
    const int turboCount = m_engine->getTurbochargerCount();
    const int superchargerCount = m_engine->getSuperchargerCount();
    const double fluidTimestep = timestep / m_fluidSimulationSteps;
    for (int i = 0; i < m_fluidSimulationSteps; ++i) {
        for (int j = 0; j < exhaustSystemCount; ++j) {
            m_engine->getExhaustSystem(j)->process(fluidTimestep);
        }

        for (int j = 0; j < turboCount; ++j) {
            m_engine->getTurbocharger(j)->process(fluidTimestep);
        }

        for (int j = 0; j < superchargerCount; ++j) {
            m_engine->getSupercharger(j)->process(fluidTimestep);
        }

        for (int j = 0; j < intakeCount; ++j) {
            m_engine->getIntake(j)->process(fluidTimestep);
            m_engine->getIntake(j)->m_flowRate += m_engine->getIntake(j)->m_flow;
        }

        for (int j = 0; j < cylinderCount; ++j) {
            m_engine->getChamber(j)->flowManifolds(fluidTimestep);
        }

        dispatchCylinderTask(CylinderTask::FlowCylinderLocal, fluidTimestep);
    }

    im->resetIgnitionEvents();
}

double PistonEngineSimulator::getTotalExhaustFlow() const {
    double totalFlow = 0.0;
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        totalFlow += m_engine->getChamber(i)->getLastTimestepExhaustFlow();
    }

    return totalFlow;
}

void PistonEngineSimulator::endFrame() {
    m_workerBatchActive.store(false, std::memory_order_release);

    Simulator::endFrame();

    if (m_engine == nullptr) {
        return;
    }

    const double frameTimestep = simulationSteps() * getTimestep();
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        m_engine->getIntake(i)->m_flowRate /= frameTimestep;
    }
}

void PistonEngineSimulator::destroy() {
    stopCylinderWorkers();

    if (m_system != nullptr) m_system->reset();

    if (m_crankConstraints != nullptr) delete[] m_crankConstraints;
    if (m_cylinderWallConstraints != nullptr) delete[] m_cylinderWallConstraints;
    if (m_linkConstraints != nullptr) delete[] m_linkConstraints;
    if (m_crankshaftFrictionConstraints != nullptr) delete[] m_crankshaftFrictionConstraints;
    if (m_exhaustFlowStagingBuffer != nullptr) delete[] m_exhaustFlowStagingBuffer;
    if (m_system != nullptr) delete m_system;
    if (m_delayFilters != nullptr) delete[] m_delayFilters;

    m_crankConstraints = nullptr;
    m_cylinderWallConstraints = nullptr;
    m_linkConstraints = nullptr;
    m_crankshaftFrictionConstraints = nullptr;
    m_exhaustFlowStagingBuffer = nullptr;
    m_system = nullptr;

    m_vehicle = nullptr;
    m_transmission = nullptr;
    m_engine = nullptr;
    m_delayFilters = nullptr;

    Simulator::destroy();
}

void PistonEngineSimulator::writeToSynthesizer() {
    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    for (int i = 0; i < exhaustSystemCount; ++i) {
        m_exhaustFlowStagingBuffer[i] = 0;
    }

    const double attenuation = std::min(std::abs(filteredEngineSpeed()), 40.0) / 40.0;
    const double attenuation_3 = attenuation * attenuation * attenuation;

    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        CylinderBank *bank = piston->getCylinderBank();
        CylinderHead *head = m_engine->getHead(bank->getIndex());
        ExhaustSystem *exhaust = head->getExhaustSystem(piston->getCylinderIndex());
        CombustionChamber *chamber = m_engine->getChamber(i);

        const double exhaustLength =
            head->getHeaderPrimaryLength(piston->getCylinderIndex())
            + exhaust->getLength();

        double exhaustFlow =
            attenuation_3 * 1600 * (
                1.0 * (chamber->m_exhaustRunnerAndPrimary.pressure() - units::pressure(1.0, units::atm))
                + 0.1 * chamber->m_exhaustRunnerAndPrimary.dynamicPressure(1.0, 0.0)
                + 0.1 * chamber->m_exhaustRunnerAndPrimary.dynamicPressure(-1.0, 0.0));

        const double delayedExhaustPulse =
            m_delayFilters[i].fast_f(exhaustFlow);

        ExhaustSystem *exhaustSystem = head->getExhaustSystem(piston->getCylinderIndex());
        m_exhaustFlowStagingBuffer[exhaustSystem->getIndex()] +=
            head->getSoundAttenuation(piston->getCylinderIndex())
            * (exhaustSystem->getAudioVolume() * delayedExhaustPulse / cylinderCount)
            * (1 / (exhaustLength * exhaustLength));
    }

    if (m_engine->hasForcedInduction()) {
        Synthesizer::ForcedInductionState fiState{};
        for (int i = 0; i < m_engine->getSuperchargerCount(); ++i) {
            Supercharger *sc = m_engine->getSupercharger(i);
            const double rpm = sc->getRpm();
            const double boostPsi = std::max(0.0, units::convert(sc->getBoost(), units::psi));
            const double bypass = sc->getBypassOpen();
            const double throttleOpen = (sc->getIntake() != nullptr) ? sc->getIntake()->getThrottleOpenFraction() : 0.0;

            // 3-lobe equivalent fundamental pitch for realistic twin-screw whine frequency
            fiState.superchargerFreq = std::max(
                fiState.superchargerFreq,
                static_cast<float>((rpm / 60.0) * 3.0));
            const double rpmFactor = std::clamp(rpm / 14000.0, 0.15, 1.15);
            const double boostFactor = std::clamp(boostPsi / 12.0, 0.0, 1.0);
            const double throttlePunch = std::pow(throttleOpen, 0.65);
            const double loadFactor = std::clamp(
                throttlePunch * (0.65 + 0.35 * rpmFactor) + boostFactor * 0.25 + (rpm / 20000.0) * 0.04,
                0.0, 1.30);
            fiState.superchargerAmplitude = std::max(fiState.superchargerAmplitude, static_cast<float>(loadFactor));
            fiState.airRushAmplitude = std::max(
                fiState.airRushAmplitude,
                static_cast<float>(std::clamp(bypass * (boostPsi / 8.0), 0.0, 0.8)));
        }

        for (int i = 0; i < m_engine->getTurbochargerCount(); ++i) {
            Turbocharger *turbo = m_engine->getTurbocharger(i);
            const double rpm = turbo->getRpm();
            const double boostPsi = std::max(0.0, units::convert(turbo->getBoost(), units::psi));
            const double bov = turbo->getBovOpen();
            const double wg = turbo->getWastegateOpen();

            // Compressor whistle tone sweeps ~500 Hz - 5 kHz across 15k - 120k RPM
            fiState.turboFreq = std::max(
                fiState.turboFreq,
                static_cast<float>(std::clamp(rpm * 0.042, 180.0, 8500.0)));
            const double spoolNorm = std::clamp((rpm - 12000.0) / 90000.0, 0.0, 1.2);
            const double boostFactor = std::clamp((boostPsi / 16.0) * 0.70 + spoolNorm * 0.35, 0.0, 1.25);
            fiState.turboAmplitude = std::max(fiState.turboAmplitude, static_cast<float>(boostFactor));

            const double bovFactor = std::clamp(bov * std::max(0.35, boostPsi / 8.0), 0.0, 1.6);
            fiState.bovAmplitude = std::max(fiState.bovAmplitude, static_cast<float>(bovFactor));

            const double wgRush = std::clamp(wg * (boostPsi / 18.0) * 0.35, 0.0, 0.6);
            fiState.airRushAmplitude = std::max(fiState.airRushAmplitude, static_cast<float>(wgRush));
        }

        synthesizer().setForcedInductionState(fiState);
    }

    synthesizer().writeInput(m_exhaustFlowStagingBuffer);
}
