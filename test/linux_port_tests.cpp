#include <gtest/gtest.h>

#include "../include/piston_engine_simulator.h"
#include "../include/vehicle.h"
#include "../include/transmission.h"
#include "../include/engine.h"

#ifdef ATG_ENGINE_SIM_PIRANHA_ENABLED
#include "../scripting/include/compiler.h"
#endif /* ATG_ENGINE_SIM_PIRANHA_ENABLED */

#include "../dependencies/submodules/delta-studio/include/yds_audio_system.h"
#include "../dependencies/submodules/delta-studio/include/yds_audio_device.h"
#include "../dependencies/submodules/delta-studio/include/yds_audio_buffer.h"
#include "../dependencies/submodules/delta-studio/include/yds_audio_source.h"
#include "../dependencies/submodules/delta-studio/include/yds_sdl_audio_wave_file.h"

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace {

std::string resolveRepoPath(const std::string &relPath) {
    if (std::filesystem::exists(relPath)) {
        return relPath;
    }
    const std::string parentPath = "../" + relPath;
    if (std::filesystem::exists(parentPath)) {
        return parentPath;
    }
#ifdef ENGINE_SIM_TEST_SOURCE_DIR
    return (std::filesystem::path(ENGINE_SIM_TEST_SOURCE_DIR) / relPath).string();
#else
    return relPath;
#endif
}

} /* namespace */

TEST(LinuxPortTests, VehicleBrakePressureClampingAndMaxForce) {
    Vehicle::Parameters params{};
    params.mass = 1500.0;
    params.dragCoefficient = 0.3;
    params.crossSectionArea = 2.0;
    params.diffRatio = 3.9;
    params.tireRadius = 0.32;
    params.rollingResistance = 200.0;

    Vehicle vehicle;
    vehicle.initialize(params);

    EXPECT_DOUBLE_EQ(vehicle.getBrakePressure(), 0.0);

    vehicle.setBrakePressure(-0.5);
    EXPECT_DOUBLE_EQ(vehicle.getBrakePressure(), 0.0);

    vehicle.setBrakePressure(0.42);
    EXPECT_NEAR(vehicle.getBrakePressure(), 0.42, 1e-9);

    vehicle.setBrakePressure(2.0);
    EXPECT_DOUBLE_EQ(vehicle.getBrakePressure(), 1.0);

    EXPECT_NEAR(vehicle.getMaxBrakeForce(), 1500.0 * 9.81 * 1.2, 1e-6);
}

#ifdef ATG_ENGINE_SIM_PIRANHA_ENABLED
TEST(LinuxPortTests, ScriptCompilerAndSimulatorBraking) {
    const std::string mainScript = resolveRepoPath("assets/main.mr");
    ASSERT_TRUE(std::filesystem::exists(mainScript)) << "Missing " << mainScript;

    es_script::Compiler compiler;
    compiler.initialize();
    struct CompilerGuard {
        es_script::Compiler &c;
        ~CompilerGuard() { c.destroy(); }
    } compilerGuard{ compiler };

    ASSERT_TRUE(compiler.compile(mainScript));

    es_script::Compiler::Output output = compiler.execute();
    ASSERT_NE(output.engine, nullptr);
    ASSERT_NE(output.vehicle, nullptr);
    ASSERT_NE(output.transmission, nullptr);

    PistonEngineSimulator sim;
    sim.initialize(output.simulatorParameters);
    struct SimGuard {
        PistonEngineSimulator &s;
        ~SimGuard() { s.destroy(); }
    } simGuard{ sim };

    sim.loadSimulation(output.engine, output.vehicle, output.transmission);
    sim.setSimulationFrequency(output.engine->getSimulationFrequency());

    output.engine->setSpeedControl(0.45);
    output.engine->getIgnitionModule()->m_enabled = true;
    sim.m_starterMotor.m_enabled = true;
    output.transmission->changeGear(-1);
    output.transmission->setClutchPressure(0.0);

    // Rev the engine in neutral first so it catches and has inertia
    for (int i = 0; i < 45; ++i) {
        sim.startFrame(1.0 / 60.0);
        while (sim.simulateStep()) {}
        sim.endFrame();
    }

    sim.m_starterMotor.m_enabled = false;
    output.transmission->changeGear(0);
    output.transmission->setClutchPressure(1.0);

    for (int i = 0; i < 60; ++i) {
        sim.startFrame(1.0 / 60.0);
        while (sim.simulateStep()) {}
        sim.endFrame();
    }

    output.engine->setSpeedControl(0.0);
    output.transmission->setClutchPressure(0.0);
    output.transmission->changeGear(-1);

    const double initialSpeed = output.vehicle->getSpeed();
    EXPECT_GT(initialSpeed, 0.01);

    output.vehicle->setBrakePressure(1.0);
    for (int i = 0; i < 30; ++i) {
        sim.startFrame(1.0 / 60.0);
        while (sim.simulateStep()) {}
        sim.endFrame();
    }

    const double brakedSpeed = output.vehicle->getSpeed();
    EXPECT_LT(brakedSpeed, initialSpeed * 0.5);
}
#endif /* ATG_ENGINE_SIM_PIRANHA_ENABLED */

TEST(LinuxPortTests, SdlWaveFileLoadsAsset) {
    const std::string wavPath = resolveRepoPath("assets/sound-library/smooth/smooth_01.wav");
    ASSERT_TRUE(std::filesystem::exists(wavPath)) << "Missing " << wavPath;

    ysSDLAudioWaveFile wav;
    ASSERT_EQ(wav.OpenFile(wavPath.c_str()), ysAudioFile::Error::None);

    const SampleOffset count = wav.GetSampleCount();
    ASSERT_GT(count, 0u);
    ASSERT_NE(wav.GetAudioParameters(), nullptr);
    EXPECT_GT(wav.GetAudioParameters()->m_sampleRate, 0);
    EXPECT_GT(wav.GetAudioParameters()->m_channelCount, 0);

    ASSERT_EQ(wav.InitializeInternalBuffer(count), ysAudioFile::Error::None);
    ASSERT_EQ(wav.FillBuffer(0), ysAudioFile::Error::None);

    const auto *samples = reinterpret_cast<const int16_t *>(wav.GetBuffer());
    ASSERT_NE(samples, nullptr);

    double energy = 0.0;
    const SampleOffset totalInts = count * wav.GetAudioParameters()->m_channelCount;
    for (SampleOffset i = 0; i < totalInts; ++i) {
        energy += std::abs(static_cast<double>(samples[i]));
    }
    EXPECT_GT(energy, 0.0);

    EXPECT_EQ(wav.CloseFile(), ysAudioFile::Error::None);
}

TEST(LinuxPortTests, SdlAudioSystemRingBufferRoundtrip) {
    ysAudioSystem *audioSystem = nullptr;
    ASSERT_EQ(ysAudioSystem::CreateAudioSystem(&audioSystem, ysAudioSystem::API::SDL), ysError::None);
    ASSERT_NE(audioSystem, nullptr);

    audioSystem->EnumerateDevices();
    ysAudioDevice *device = audioSystem->GetPrimaryDevice();
    ASSERT_NE(device, nullptr);
    audioSystem->ConnectDeviceConsole(device);
    EXPECT_TRUE(device->IsConnected());

    ysAudioParameters params{};
    params.m_bitsPerSample = 16;
    params.m_channelCount = 1;
    params.m_sampleRate = 44100;

    constexpr SampleOffset bufferSamples = 4096;
    ysAudioBuffer *buffer = device->CreateBuffer(&params, bufferSamples);
    ASSERT_NE(buffer, nullptr);

    ysAudioSource *source = device->CreateSource(buffer);
    ASSERT_NE(source, nullptr);
    EXPECT_EQ(source->GetBufferSize(), bufferSamples);

    void *seg1 = nullptr;
    void *seg2 = nullptr;
    SampleOffset size1 = 0;
    SampleOffset size2 = 0;
    ASSERT_EQ(
        source->LockBufferSegment(3072, 2048, &seg1, &size1, &seg2, &size2),
        ysError::None);
    EXPECT_EQ(size1, 1024u);
    EXPECT_EQ(size2, 1024u);
    ASSERT_NE(seg1, nullptr);
    ASSERT_NE(seg2, nullptr);

    auto *p1 = static_cast<int16_t *>(seg1);
    auto *p2 = static_cast<int16_t *>(seg2);
    for (SampleOffset i = 0; i < size1; ++i) p1[i] = static_cast<int16_t>(i);
    for (SampleOffset i = 0; i < size2; ++i) p2[i] = static_cast<int16_t>(size1 + i);

    ASSERT_EQ(source->UnlockBufferSegments(seg1, size1, seg2, size2), ysError::None);

    source->SetVolume(0.8f);
    source->SetPan(-0.25f);
    source->SetMode(ysAudioSource::Mode::Loop);
    device->UpdateAudioSources();
    source->SetMode(ysAudioSource::Mode::Stop);

    device->DestroyAudioSource(source);
    device->DestroyAudioBuffer(buffer);
    audioSystem->DisconnectDevice(device);
    ysAudioSystem::DestroyAudioSystem(&audioSystem);
}

namespace {

class ErrorSystemThreadProbe : public ysObject {
public:
    ysError runNested() {
        YDS_ERROR_DECLARE("ErrorSystemThreadProbe::runNested");
        YDS_NESTED_ERROR_CALL(inner());
        return YDS_ERROR_RETURN(ysError::None);
    }

    ysError inner() {
        YDS_ERROR_DECLARE("ErrorSystemThreadProbe::inner");
        return YDS_ERROR_RETURN(ysError::None);
    }
};

} /* namespace */

TEST(LinuxPortTests, ErrorSystemCallStackIsThreadSafe) {
    auto worker = []() {
        ErrorSystemThreadProbe probe;
        for (int i = 0; i < 5000; ++i) {
            ASSERT_EQ(probe.runNested(), ysError::None);
        }
    };

    std::thread t1(worker);
    std::thread t2(worker);
    std::thread t3(worker);
    t1.join();
    t2.join();
    t3.join();
}

#ifdef ATG_ENGINE_SIM_PIRANHA_ENABLED
TEST(LinuxPortTests, StartupLoadsCvtShowcaseAndTestCellTheme) {
    es_script::Compiler compiler;
    compiler.initialize();
    compiler.addSearchPath(resolveRepoPath("assets") + "/");
    compiler.addSearchPath(resolveRepoPath("es") + "/");
    *es_script::Compiler::output() = es_script::Compiler::Output{};

    ASSERT_TRUE(compiler.compile(resolveRepoPath("assets/main.mr")));
    const es_script::Compiler::Output output = compiler.execute();
    EXPECT_NE(output.engine, nullptr);
    EXPECT_NE(output.vehicle, nullptr);
    EXPECT_TRUE(output.transmission != nullptr && output.transmission->isCvt());
    EXPECT_EQ(output.applicationSettings.colorBlue, 0x70DDD6);
    EXPECT_EQ(output.applicationSettings.boostUnits, "psi");

    delete output.engine;
    delete output.vehicle;
    delete output.transmission;
    compiler.destroy();
}

TEST(LinuxPortTests, ScriptCompilerComposesArbitraryEngineAndTheme) {
    const std::string enginePath =
        std::filesystem::weakly_canonical(resolveRepoPath("assets/engines/atg-video-2/07_gm_ls.mr")).string();
    const std::string themePath =
        std::filesystem::weakly_canonical(resolveRepoPath("assets/themes/night_vision.mr")).string();
    const std::string esDir =
        std::filesystem::weakly_canonical(resolveRepoPath("es")).string();
    const std::string assetsDir =
        std::filesystem::weakly_canonical(resolveRepoPath("assets")).string();

    ASSERT_TRUE(std::filesystem::exists(enginePath));
    ASSERT_TRUE(std::filesystem::exists(themePath));

    const std::filesystem::path wrapperPath =
        std::filesystem::temp_directory_path() / "engine_sim_test_gm_ls_night_vision.mr";
    {
        std::ofstream wrapper(wrapperPath, std::ios::out | std::ios::trunc);
        ASSERT_TRUE(wrapper.is_open());
        wrapper << "import \"engine_sim.mr\"\n"
                << "import \"" << themePath << "\"\n"
                << "import \"" << enginePath << "\"\n\n"
                << "main()\n"
                << "use_night_vision_theme()\n";
    }

    es_script::Compiler compiler;
    compiler.initialize();
    compiler.addSearchPath(assetsDir + "/");
    compiler.addSearchPath(esDir + "/");
    compiler.addSearchPath(std::filesystem::path(enginePath).parent_path().string() + "/");

    *es_script::Compiler::output() = es_script::Compiler::Output{};
    const bool compiled = compiler.compile(wrapperPath.string());
    std::error_code ec;
    std::filesystem::remove(wrapperPath, ec);

    ASSERT_TRUE(compiled);
    const es_script::Compiler::Output output = compiler.execute();
    ASSERT_NE(output.engine, nullptr);
    ASSERT_NE(output.vehicle, nullptr);
    ASSERT_NE(output.transmission, nullptr);
    EXPECT_EQ(output.applicationSettings.colorForeground, 0x4dff68);

    delete output.engine;
    delete output.vehicle;
    delete output.transmission;
    compiler.destroy();
}

TEST(LinuxPortTests, ScriptCompilerHandlesAllBundledAndV014Engines) {
    const std::string esDir =
        std::filesystem::weakly_canonical(resolveRepoPath("es")).string();
    const std::string assetsDir =
        std::filesystem::weakly_canonical(resolveRepoPath("assets")).string();
    const std::string themePath =
        std::filesystem::weakly_canonical(resolveRepoPath("assets/themes/default.mr")).string();

    std::vector<std::string> engineScripts;
    for (const auto &entry : std::filesystem::recursive_directory_iterator(assetsDir + "/engines")) {
        if (!entry.is_regular_file() || entry.path().extension() != ".mr") {
            continue;
        }
        std::ifstream f(entry.path());
        std::string content((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (content.find("public node main") != std::string::npos) {
            engineScripts.push_back(entry.path().string());
        }
    }

    const std::string gmLsHrPath =
        "/home/jonahgjersvig/Downloads/engine-sim-v0.1.14a/assets/engines/memes/07_gm_ls_hr.mr";
    if (std::filesystem::exists(gmLsHrPath)) {
        engineScripts.push_back(gmLsHrPath);
    }

    ASSERT_GE(engineScripts.size(), 20u);

    for (const std::string &enginePath : engineScripts) {
        const std::filesystem::path wrapperPath =
            std::filesystem::temp_directory_path() / "engine_sim_test_matrix.mr";
        {
            std::ofstream wrapper(wrapperPath, std::ios::out | std::ios::trunc);
            ASSERT_TRUE(wrapper.is_open());
            wrapper << "import \"engine_sim.mr\"\n"
                    << "import \"" << themePath << "\"\n"
                    << "import \"" << enginePath << "\"\n\n"
                    << "main()\n"
                    << "use_default_theme()\n";
        }

        es_script::Compiler compiler;
        compiler.initialize();
        compiler.addSearchPath(assetsDir + "/");
        compiler.addSearchPath(esDir + "/");
        compiler.addSearchPath(std::filesystem::path(enginePath).parent_path().string() + "/");

        *es_script::Compiler::output() = es_script::Compiler::Output{};
        const bool compiled = compiler.compile(wrapperPath.string());
        std::error_code ec;
        std::filesystem::remove(wrapperPath, ec);

        EXPECT_TRUE(compiled) << "Failed compiling: " << enginePath;
        if (compiled) {
            const es_script::Compiler::Output output = compiler.execute();
            EXPECT_NE(output.engine, nullptr) << "Null engine from: " << enginePath;
            delete output.engine;
            delete output.vehicle;
            delete output.transmission;
        }
        compiler.destroy();
    }
}

namespace {

es_script::Compiler::Output compileEngineScript(
    const std::string &relEnginePath,
    es_script::Compiler &compiler)
{
    const std::string esDir = std::filesystem::weakly_canonical(resolveRepoPath("es")).string();
    const std::string assetsDir = std::filesystem::weakly_canonical(resolveRepoPath("assets")).string();
    const std::string enginePath = std::filesystem::weakly_canonical(resolveRepoPath(relEnginePath)).string();
    const std::string themePath = assetsDir + "/themes/default.mr";

    const std::filesystem::path wrapperPath =
        std::filesystem::temp_directory_path() / "engine_sim_fi_test.mr";
    {
        std::ofstream wrapper(wrapperPath, std::ios::out | std::ios::trunc);
        wrapper << "import \"engine_sim.mr\"\n"
                << "import \"" << themePath << "\"\n"
                << "import \"" << enginePath << "\"\n\n"
                << "main()\n"
                << "use_default_theme()\n";
    }

    compiler.initialize();
    compiler.addSearchPath(assetsDir + "/");
    compiler.addSearchPath(esDir + "/");
    compiler.addSearchPath(std::filesystem::path(enginePath).parent_path().string() + "/");

    *es_script::Compiler::output() = es_script::Compiler::Output{};
    const bool ok = compiler.compile(wrapperPath.string());
    std::error_code ec;
    std::filesystem::remove(wrapperPath, ec);
    if (!ok) {
        return es_script::Compiler::Output{};
    }
    return compiler.execute();
}

void stepFrames(PistonEngineSimulator &sim, int frames) {
    for (int f = 0; f < frames; ++f) {
        sim.startFrame(1.0 / 60.0);
        while (sim.simulateStep()) {}
        sim.endFrame();
    }
}

} /* namespace */

TEST(LinuxPortTests, HellcatSuperchargerBuildsBoostAndDrawsCrankTorque) {
    es_script::Compiler compiler;
    es_script::Compiler::Output output = compileEngineScript("assets/engines/dodge/hellcat_v8.mr", compiler);
    ASSERT_NE(output.engine, nullptr);
    ASSERT_TRUE(output.engine->hasForcedInduction());
    ASSERT_EQ(output.engine->getSuperchargerCount(), 1);
    ASSERT_EQ(output.engine->getTurbochargerCount(), 0);

    PistonEngineSimulator sim;
    struct Cleanup {
        es_script::Compiler &c;
        es_script::Compiler::Output &o;
        PistonEngineSimulator *sim = nullptr;
        ~Cleanup() {
            if (sim != nullptr) sim->releaseSimulation();
            if (o.engine != nullptr) { o.engine->destroy(); delete o.engine; }
            if (o.vehicle != nullptr) delete o.vehicle;
            if (o.transmission != nullptr) delete o.transmission;
            c.destroy();
        }
    } cleanup{ compiler, output, &sim };

    sim.initialize(output.simulatorParameters);

    sim.loadSimulation(output.engine, output.vehicle, output.transmission);
    sim.setSimulationFrequency(output.engine->getSimulationFrequency());

    output.engine->getIgnitionModule()->m_enabled = true;
    output.transmission->changeGear(-1);
    output.transmission->setClutchPressure(0.0);
    sim.m_starterMotor.m_enabled = true;
    output.engine->setSpeedControl(0.0);
    stepFrames(sim, 40);
    sim.m_starterMotor.m_enabled = false;
    stepFrames(sim, 90);
    const double hellcatIdleRpm = output.engine->getRpm();
    std::cout << "[Hellcat 6.2L SC] Idle RPM: " << hellcatIdleRpm << "\n";
    EXPECT_GT(hellcatIdleRpm, 400.0);
    EXPECT_LT(hellcatIdleRpm, 1300.0);

    // Engage dyno at 4800 RPM under WOT (speedControl = 1.0 -> wide open throttle)
    sim.m_dyno.m_rotationSpeed = units::rpm(4800.0);
    sim.m_dyno.m_hold = true;
    sim.m_dyno.m_enabled = true;
    output.engine->setSpeedControl(1.0);
    stepFrames(sim, 75);

    double dynoTorqueSum = 0.0;
    constexpr int sampleFrames = 25;
    for (int f = 0; f < sampleFrames; ++f) {
        stepFrames(sim, 1);
        dynoTorqueSum += sim.m_dyno.getTorque();
    }

    Supercharger *sc = output.engine->getSupercharger(0);
    const double ambient = units::pressure(1.0, units::atm);
    const double boostPsi = units::convert(output.engine->getManifoldPressure() - ambient, units::psi);
    const double scLoadFtLb = units::convert(sc->getCrankLoadTorque(), units::torque(1.0, units::ft_lb));
    const double dynoTorqueNm = dynoTorqueSum / sampleFrames;
    const double dynoHp = units::convert(
        dynoTorqueNm * output.engine->getSpeed(), units::hp);

    std::cout << "[Hellcat 6.2L SC] RPM: " << output.engine->getRpm()
              << " | Throttle: " << output.engine->getThrottle()
              << " | ChargePSI: " << units::convert(output.engine->getIntake(0)->m_chargePipe.pressure() - ambient, units::psi)
              << " | Bypass: " << sc->getBypassOpen()
              << " | Boost: " << boostPsi
              << " psi | SC Load: " << scLoadFtLb << " lb-ft"
              << " | Dyno Power: " << dynoHp << " hp"
              << " | AFR: " << output.engine->getIntakeAfr()
              << "\n";

    EXPECT_GT(boostPsi, 7.0);
    EXPECT_LT(boostPsi, 14.5);
    EXPECT_GT(sc->getRpm(), 9000.0);
    EXPECT_GT(scLoadFtLb, 20.0);
    EXPECT_GT(dynoHp, 400.0);

    // Close throttle -> bypass opens and manifold drops to vacuum
    output.engine->setSpeedControl(0.0);
    stepFrames(sim, 25);
    const double vacInHg = units::convert(output.engine->getManifoldPressure() - ambient, units::inHg);
    EXPECT_GT(sc->getBypassOpen(), 0.5);
    EXPECT_LT(vacInHg, -5.0);
}

TEST(LinuxPortTests, TwoJzAndEj25TurboSpoolBoostAndBov) {
    struct TurboCase {
        const char *path;
        double dynoRpm;
        double minExpectedPsi;
        double maxExpectedPsi;
    };
    const TurboCase cases[] = {
        { "assets/engines/atg-video-2/03_2jz.mr", 5500.0, 10.0, 21.5 },
        { "assets/engines/atg-video-2/01_subaru_ej25_eh.mr", 5000.0, 8.0, 18.5 },
        { "assets/engines/atg-video-2/02_subaru_ej25_uh.mr", 5000.0, 8.0, 18.5 }
    };

    for (const TurboCase &tc : cases) {
        es_script::Compiler compiler;
        es_script::Compiler::Output output = compileEngineScript(tc.path, compiler);
        ASSERT_NE(output.engine, nullptr) << "Failed: " << tc.path;
        ASSERT_TRUE(output.engine->hasForcedInduction());
        ASSERT_EQ(output.engine->getTurbochargerCount(), 1);

        PistonEngineSimulator sim;
        struct Cleanup {
            es_script::Compiler &c;
            es_script::Compiler::Output &o;
            PistonEngineSimulator *sim = nullptr;
            ~Cleanup() {
                if (sim != nullptr) sim->releaseSimulation();
                if (o.engine != nullptr) { o.engine->destroy(); delete o.engine; }
                if (o.vehicle != nullptr) delete o.vehicle;
                if (o.transmission != nullptr) delete o.transmission;
                c.destroy();
            }
        } cleanup{ compiler, output, &sim };

        sim.initialize(output.simulatorParameters);

        sim.loadSimulation(output.engine, output.vehicle, output.transmission);
        sim.setSimulationFrequency(output.engine->getSimulationFrequency());

        output.engine->getIgnitionModule()->m_enabled = true;
        output.transmission->changeGear(-1);
        output.transmission->setClutchPressure(0.0);
        output.engine->setSpeedControl(0.0);
        sim.m_starterMotor.m_enabled = true;
        stepFrames(sim, 50);
        sim.m_starterMotor.m_enabled = false;
        stepFrames(sim, 120);

        const double idleRpm = output.engine->getRpm();
        std::cout << "[" << output.engine->getName() << "] Idle RPM: " << idleRpm << "\n";
        EXPECT_GT(idleRpm, 400.0) << tc.path;
        EXPECT_LT(idleRpm, 1300.0) << tc.path;

        sim.m_dyno.m_rotationSpeed = units::rpm(tc.dynoRpm);
        sim.m_dyno.m_hold = true;
        sim.m_dyno.m_enabled = true;
        output.engine->setSpeedControl(1.0);

        const double ambient = units::pressure(1.0, units::atm);
        stepFrames(sim, 15);
        const double earlyBoostPsi = units::convert(output.engine->getManifoldPressure() - ambient, units::psi);

        stepFrames(sim, 150);

        double dynoPowerSum = 0.0;
        constexpr int sampleFrames = 25;
        for (int f = 0; f < sampleFrames; ++f) {
            stepFrames(sim, 1);
            dynoPowerSum += sim.getDynoPower();
        }

        Turbocharger *turbo = output.engine->getTurbocharger(0);
        const double boostPsi = units::convert(output.engine->getManifoldPressure() - ambient, units::psi);
        const double dynoHp = units::convert(dynoPowerSum / sampleFrames, units::hp);

        std::cout << "[" << output.engine->getName() << " @ " << tc.dynoRpm << " RPM] 0.25s Boost: "
                  << earlyBoostPsi << " psi -> Steady Boost: " << boostPsi
                  << " psi | Turbo RPM: " << turbo->getRpm()
                  << " | WG: " << (turbo->getWastegateOpen() * 100.0) << "%"
                  << " | Dyno Power: " << dynoHp << " hp\n";

        EXPECT_LT(earlyBoostPsi, boostPsi * 0.85) << tc.path;
        EXPECT_GT(turbo->getRpm(), 40000.0) << tc.path;
        EXPECT_GT(boostPsi, tc.minExpectedPsi) << tc.path;
        EXPECT_LT(boostPsi, tc.maxExpectedPsi) << tc.path;
        EXPECT_GT(turbo->getWastegateOpen(), 0.05) << tc.path;

        // Throttle lift -> BOV opens to relieve charge pipe
        output.engine->setSpeedControl(0.0);
        double peakBov = 0.0;
        for (int f = 0; f < 10; ++f) {
            stepFrames(sim, 1);
            peakBov = std::max(peakBov, turbo->getBovOpen());
        }
        EXPECT_GT(peakBov, 0.05) << tc.path;
    }
}

TEST(LinuxPortTests, ForcedInductionSynthesizerAudioAndDialScaling) {
    Synthesizer synth;
    Synthesizer::Parameters p;
    p.inputChannelCount = 1;
    p.inputBufferSize = 4096;
    p.audioBufferSize = 4096;
    p.inputSampleRate = 10000.0f;
    p.audioSampleRate = 44100.0f;
    synth.initialize(p);

    Synthesizer::ForcedInductionState fiState;
    fiState.turboFreq = 2600.0f;
    fiState.turboAmplitude = 0.9f;
    fiState.bovAmplitude = 0.8f;
    synth.setForcedInductionState(fiState);

    double energy = 0.0;
    for (int i = 0; i < 512; ++i) {
        energy += std::abs(synth.renderForcedInductionAudio(30000.0f));
    }
    EXPECT_GT(energy, 100.0);

    // Supercharger base + tunable high-frequency harmonic layer
    Synthesizer::ForcedInductionState scState;
    scState.superchargerFreq = 650.0f;
    scState.superchargerAmplitude = 0.9f;
    synth.setForcedInductionState(scState);

    Synthesizer::AudioParameters scParams = synth.getAudioParameters();
    scParams.superchargerHighFreqVolume = 0.0f;
    synth.setAudioParameters(scParams);
    double scLowOnly = 0.0;
    for (int i = 0; i < 512; ++i) {
        scLowOnly += std::abs(synth.renderForcedInductionAudio(30000.0f));
    }

    scParams.superchargerHighFreqVolume = 0.9f;
    synth.setAudioParameters(scParams);
    double scWithHigh = 0.0;
    for (int i = 0; i < 512; ++i) {
        scWithHigh += std::abs(synth.renderForcedInductionAudio(30000.0f));
    }
    EXPECT_GT(scWithHigh, scLowOnly);

    Synthesizer::AudioParameters audioParams = synth.getAudioParameters();
    audioParams.forcedInductionVolume = 0.0f;
    synth.setAudioParameters(audioParams);

    double mutedEnergy = 0.0;
    for (int i = 0; i < 64; ++i) {
        mutedEnergy += std::abs(synth.renderForcedInductionAudio(30000.0f));
    }
    EXPECT_DOUBLE_EQ(mutedEnergy, 0.0);

    synth.destroy();
}

namespace {
struct EngineTestHarness {
    es_script::Compiler compiler;
    es_script::Compiler::Output output{};
    PistonEngineSimulator sim;

    explicit EngineTestHarness(const char *scriptPath) {
        output = compileEngineScript(scriptPath, compiler);
        if (output.engine != nullptr) {
            sim.initialize(output.simulatorParameters);
            sim.loadSimulation(output.engine, output.vehicle, output.transmission);
            sim.setSimulationFrequency(output.engine->getSimulationFrequency());
        }
    }

    ~EngineTestHarness() {
        if (output.engine != nullptr) {
            sim.releaseSimulation();
            output.engine->destroy();
            delete output.engine;
        }
        if (output.vehicle != nullptr) delete output.vehicle;
        if (output.transmission != nullptr) delete output.transmission;
        compiler.destroy();
    }

    double crankAndMeasureIdleRpm() {
        output.engine->getIgnitionModule()->m_enabled = true;
        output.transmission->changeGear(-1);
        output.transmission->setClutchPressure(0.0);
        sim.m_starterMotor.m_enabled = true;
        output.engine->setSpeedControl(0.0);
        stepFrames(sim, 40);
        sim.m_starterMotor.m_enabled = false;
        stepFrames(sim, 90);
        return output.engine->getRpm();
    }

    struct DynoReading {
        double hp = 0.0;
        double boostPsi = 0.0;
        double rpm = 0.0;
    };

    DynoReading measureWotDyno(double targetRpm, int settleFrames = 90) {
        sim.m_dyno.m_rotationSpeed = units::rpm(targetRpm);
        sim.m_dyno.m_hold = true;
        sim.m_dyno.m_enabled = true;
        output.engine->setSpeedControl(1.0);
        stepFrames(sim, settleFrames);

        double dynoPowerSum = 0.0;
        constexpr int sampleFrames = 25;
        for (int f = 0; f < sampleFrames; ++f) {
            stepFrames(sim, 1);
            dynoPowerSum += sim.getDynoPower();
        }

        const double ambient = units::pressure(1.0, units::atm);
        DynoReading r;
        r.boostPsi = units::convert(output.engine->getManifoldPressure() - ambient, units::psi);
        r.rpm = output.engine->getRpm();
        r.hp = units::convert(dynoPowerSum / sampleFrames, units::hp);
        return r;
    }
};
} /* namespace */

TEST(LinuxPortTests, ShowcaseForcedInductionEnginesIdleAndPower) {
    struct ShowcaseSpec {
        const char *path;
        double dynoRpm;
        double minBoostPsi;
        double minHp;
        bool isSupercharged;
    };

    const ShowcaseSpec specs[] = {
        { "assets/engines/vw/ea888_i4.mr", 5500.0, 12.0, 230.0, false },
        { "assets/engines/chevrolet/chevrolet_lsa_v8.mr", 5200.0, 5.5, 450.0, true },
        { "assets/engines/nissan/rb26dett_i6.mr", 6500.0, 10.0, 300.0, false },
        { "assets/engines/porsche/992_turbo_s_b6.mr", 6000.0, 14.0, 500.0, false },
    };

    for (const ShowcaseSpec &spec : specs) {
        EngineTestHarness h(spec.path);
        ASSERT_NE(h.output.engine, nullptr) << spec.path;
        ASSERT_TRUE(h.output.engine->hasForcedInduction()) << spec.path;

        const double idleRpm = h.crankAndMeasureIdleRpm();
        EXPECT_GT(idleRpm, 400.0) << spec.path;
        EXPECT_LT(idleRpm, 1300.0) << spec.path;

        const auto dyno = h.measureWotDyno(spec.dynoRpm);
        std::cout << "[" << h.output.engine->getName() << "] Idle: " << idleRpm
                  << " RPM | Dyno @ " << dyno.rpm << " RPM: " << dyno.hp
                  << " hp | Boost: " << dyno.boostPsi << " psi"
                  << " | AFR: " << h.output.engine->getIntakeAfr() << "\n";

        EXPECT_GT(dyno.boostPsi, spec.minBoostPsi) << spec.path;
        EXPECT_GT(dyno.hp, spec.minHp) << spec.path;

        if (spec.isSupercharged) {
            ASSERT_EQ(h.output.engine->getSuperchargerCount(), 1) << spec.path;
            h.output.engine->setSpeedControl(0.0);
            stepFrames(h.sim, 25);
            EXPECT_GT(h.output.engine->getSupercharger(0)->getBypassOpen(), 0.5) << spec.path;
        }
    }
}

TEST(LinuxPortTests, NissanPr25ddCvtModulatesRatioUnderAcceleration) {
    EngineTestHarness h("assets/engines/nissan/pr25dd_i4.mr");
    ASSERT_NE(h.output.engine, nullptr);
    ASSERT_NE(h.output.transmission, nullptr);
    ASSERT_NE(h.output.vehicle, nullptr);
    ASSERT_TRUE(h.output.transmission->isCvt());

    const double idleRpm = h.crankAndMeasureIdleRpm();
    EXPECT_GT(idleRpm, 400.0);
    EXPECT_LT(idleRpm, 1300.0);

    const auto dyno = h.measureWotDyno(6000.0, 60);
    std::cout << "[" << h.output.engine->getName() << "] Idle: " << idleRpm
              << " RPM | Dyno @ " << dyno.rpm << " RPM: " << dyno.hp << " hp\n";
    EXPECT_GT(dyno.hp, 120.0);
    EXPECT_LT(dyno.hp, 260.0);

    // Switch off dyno and verify light-throttle smooth variator mode (<55% throttle)
    h.sim.m_dyno.m_enabled = false;
    h.output.engine->setSpeedControl(0.0);
    stepFrames(h.sim, 30);

    h.output.transmission->changeGear(0);
    h.output.transmission->setClutchPressure(1.0);
    h.output.engine->setSpeedControl(0.40);
    stepFrames(h.sim, 20);
    EXPECT_FALSE(h.output.transmission->isCvtStepActive());

    // Floor throttle (WOT > 55%) -> Xtronic D-Step simulated 6-gear shifts engage
    h.output.engine->setSpeedControl(1.0);
    stepFrames(h.sim, 10);
    EXPECT_TRUE(h.output.transmission->isCvtStepActive());
    const double initialRatio = h.output.transmission->getCvtRatio();
    const int initialStep = h.output.transmission->getCvtStep();

    int maxStepSeen = initialStep;
    double maxRpmDrop = 0.0;
    double prevRpm = h.output.engine->getRpm();
    int prevStep = initialStep;
    for (int f = 0; f < 480; ++f) {
        stepFrames(h.sim, 1);
        const int curStep = h.output.transmission->getCvtStep();
        const double curRpm = h.output.engine->getRpm();
        maxStepSeen = std::max(maxStepSeen, curStep);
        if (curStep > prevStep) {
            // Confirm tach falls noticeably after simulated upshift completes
            stepFrames(h.sim, 15);
            maxRpmDrop = std::max(maxRpmDrop, prevRpm - h.output.engine->getRpm());
            f += 15;
        }
        prevStep = curStep;
        prevRpm = h.output.engine->getRpm();
    }

    const double accelRatio = h.output.transmission->getCvtRatio();
    const double speedMph = units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour);

    std::cout << "[PR25DD Xtronic D-Step] Step: D" << (initialStep + 1)
              << " -> D" << (maxStepSeen + 1)
              << " (RPM Drop: " << maxRpmDrop << ")"
              << " | Ratio: " << initialRatio << " -> " << accelRatio
              << " | Speed: " << speedMph << " mph"
              << " | Engine RPM: " << h.output.engine->getRpm() << "\n";

    EXPECT_GT(initialRatio, 2.0);
    EXPECT_GT(speedMph, 35.0);
    EXPECT_GE(maxStepSeen, 1);
    EXPECT_GT(maxRpmDrop, 800.0);
    EXPECT_LT(accelRatio, initialRatio - 0.3);
}

TEST(LinuxPortTests, NissanPr25ddXtronicKickdownDelayAndLowSpeedTorqueLimit) {
    EngineTestHarness h("assets/engines/nissan/pr25dd_i4.mr");
    ASSERT_NE(h.output.engine, nullptr);
    ASSERT_NE(h.output.transmission, nullptr);
    ASSERT_NE(h.output.vehicle, nullptr);

    ASSERT_GT(h.crankAndMeasureIdleRpm(), 400.0);
    h.sim.m_dyno.m_enabled = false;

    // 1. Shift into Drive at 0 mph at idle -> fluid coupling prevents stalling
    h.output.transmission->changeGear(0);
    h.output.transmission->setClutchPressure(1.0);
    h.output.engine->setSpeedControl(0.0);
    stepFrames(h.sim, 60);
    const double idleInDriveRpm = h.output.engine->getRpm();
    std::cout << "[PR25DD Drive Idle] RPM: " << idleInDriveRpm
              << " | Speed: " << units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour) << " mph\n";
    EXPECT_GT(idleInDriveRpm, 400.0);

    // Launch from 0 mph in Drive at WOT: verify low-speed throttle cap (< 30 mph) and full release (> 30 mph)
    h.output.engine->setSpeedControl(1.0);
    stepFrames(h.sim, 90); // 1.5s into launch, under 30 mph
    const double lowSpeedMph = units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour);
    const double lowSpeedThrottleOpen = 1.0 - h.output.engine->getThrottle();
    std::cout << "[PR25DD <30mph Cap] Speed @1.5s: " << lowSpeedMph
              << " mph | RPM: " << h.output.engine->getRpm()
              << " | Throttle plate open: " << lowSpeedThrottleOpen * 100.0 << "%\n";
    EXPECT_GT(lowSpeedMph, 5.0);
    EXPECT_LT(lowSpeedMph, 30.0);
    EXPECT_LT(lowSpeedThrottleOpen, 0.70);

    // Run until well past 30 mph
    for (int f = 0; f < 420; ++f) {
        stepFrames(h.sim, 1);
        if (units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour) >= 42.0) break;
    }
    const double midSpeedMph = units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour);
    const double midSpeedThrottleOpen = 1.0 - h.output.engine->getThrottle();
    std::cout << "[PR25DD >30mph Full] Speed: " << midSpeedMph
              << " mph | Throttle plate open: " << midSpeedThrottleOpen * 100.0 << "%\n";
    EXPECT_GT(midSpeedMph, 30.0);
    EXPECT_GT(midSpeedThrottleOpen, 0.95);

    // 3. Settle into tall cruise at light throttle, then mash WOT -> wait ~0.5s before kickdown
    h.output.engine->setSpeedControl(0.35);
    stepFrames(h.sim, 150); // 2.5s cruise so ratio settles tall in variator mode
    const double cruiseRatio = h.output.transmission->getCvtRatio();
    const double cruiseRpm = h.output.engine->getRpm();
    EXPECT_FALSE(h.output.transmission->isCvtStepActive());
    EXPECT_LT(cruiseRatio, 1.3);

    // Slam throttle open
    h.output.engine->setSpeedControl(1.0);
    stepFrames(h.sim, 12); // +0.20s: should still be holding tall ratio and loading down
    const double waitRatio = h.output.transmission->getCvtRatio();
    const bool waitingAt200ms = h.output.transmission->isCvtKickdownWaiting();
    const bool stepAt200ms = h.output.transmission->isCvtStepActive();
    std::cout << "[PR25DD Kickdown @0.20s] CruiseRatio: " << cruiseRatio
              << " (RPM " << cruiseRpm << ") -> WaitRatio: " << waitRatio
              << " | Waiting: " << waitingAt200ms << " | StepActive: " << stepAt200ms << "\n";
    EXPECT_TRUE(waitingAt200ms);
    EXPECT_FALSE(stepAt200ms);
    EXPECT_NEAR(waitRatio, cruiseRatio, 0.08);

    // Advance past 0.5s delay (+0.45s more = 0.65s total) -> kickdown must engage
    stepFrames(h.sim, 27);
    const double kickedRatio = h.output.transmission->getCvtRatio();
    const double kickedRpm = h.output.engine->getRpm();
    std::cout << "[PR25DD Kickdown @0.65s] KickedRatio: " << kickedRatio
              << " | RPM: " << kickedRpm
              << " | StepActive: " << h.output.transmission->isCvtStepActive() << "\n";
    EXPECT_FALSE(h.output.transmission->isCvtKickdownWaiting());
    EXPECT_TRUE(h.output.transmission->isCvtStepActive());
    EXPECT_GT(kickedRatio, cruiseRatio + 0.15);
    EXPECT_GT(kickedRpm, cruiseRpm + 300.0);
}

TEST(LinuxPortTests, NissanPr25ddXtronicRevHangOnThrottleRelease) {
    EngineTestHarness h("assets/engines/nissan/pr25dd_i4.mr");
    ASSERT_NE(h.output.engine, nullptr);
    ASSERT_NE(h.output.transmission, nullptr);
    ASSERT_NE(h.output.vehicle, nullptr);

    ASSERT_GT(h.crankAndMeasureIdleRpm(), 400.0);
    h.sim.m_dyno.m_enabled = false;

    h.output.transmission->changeGear(0);
    h.output.transmission->setClutchPressure(1.0);
    h.output.engine->setSpeedControl(1.0);

    // Accelerate past 45 mph in D-Step
    for (int f = 0; f < 420; ++f) {
        stepFrames(h.sim, 1);
        if (units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour) >= 45.0) {
            break;
        }
    }
    const double releaseSpeedMph = units::convert(h.output.vehicle->getSpeed(), units::mile / units::hour);
    ASSERT_GE(releaseSpeedMph, 45.0);
    const double releaseRpm = h.output.engine->getRpm();
    const double releaseRatio = h.output.transmission->getCvtRatio();
    ASSERT_GT(releaseRpm, 3000.0);

    // Release throttle completely -> ratio & RPM should hang briefly before smoothly descending
    h.output.engine->setSpeedControl(0.0);

    stepFrames(h.sim, 12); // +0.20s
    const double rpmAt200ms = h.output.engine->getRpm();
    const double ratioAt200ms = h.output.transmission->getCvtRatio();
    const bool hangAt200ms = h.output.transmission->isCvtRevHangActive();

    stepFrames(h.sim, 12); // +0.40s
    const double rpmAt400ms = h.output.engine->getRpm();
    const double ratioAt400ms = h.output.transmission->getCvtRatio();

    stepFrames(h.sim, 18); // +0.70s (past ~0.45s hold, smoothly gliding down)
    const double rpmAt700ms = h.output.engine->getRpm();
    const double ratioAt700ms = h.output.transmission->getCvtRatio();
    const bool hangAt700ms = h.output.transmission->isCvtRevHangActive();

    stepFrames(h.sim, 108); // +2.50s total
    const double rpmAt2500ms = h.output.engine->getRpm();
    const double ratioAt2500ms = h.output.transmission->getCvtRatio();

    std::cout << "[PR25DD RevHang] Release @ " << releaseSpeedMph << " mph: " << releaseRpm
              << " RPM (ratio " << releaseRatio << ")"
              << " | @0.20s: " << rpmAt200ms << " RPM (" << ratioAt200ms << ", hang=" << hangAt200ms << ")"
              << " | @0.40s: " << rpmAt400ms << " RPM (" << ratioAt400ms << ")"
              << " | @0.70s: " << rpmAt700ms << " RPM (" << ratioAt700ms << ", hang=" << hangAt700ms << ")"
              << " | @2.50s: " << rpmAt2500ms << " RPM (" << ratioAt2500ms << ")\n";

    EXPECT_TRUE(hangAt200ms);
    EXPECT_NEAR(ratioAt200ms, releaseRatio, 0.05);
    EXPECT_GT(rpmAt200ms, releaseRpm - 350.0);

    EXPECT_FALSE(hangAt700ms);
    EXPECT_LT(ratioAt700ms, ratioAt400ms - 0.05);
    EXPECT_GT(rpmAt700ms, 2200.0);

    EXPECT_FALSE(h.output.transmission->isCvtStepActive());
    EXPECT_FALSE(h.output.transmission->isCvtRevHangActive());
    EXPECT_LT(rpmAt2500ms, 1950.0);
    EXPECT_LT(ratioAt2500ms, releaseRatio - 0.30);

    // Re-tip-in during rev hang should immediately cancel rev hang and hold powerband
    h.output.engine->setSpeedControl(1.0);
    stepFrames(h.sim, 90);
    const double preLiftRatio = h.output.transmission->getCvtRatio();
    h.output.engine->setSpeedControl(0.0);
    stepFrames(h.sim, 9); // +0.15s: actively hanging
    EXPECT_TRUE(h.output.transmission->isCvtRevHangActive());
    h.output.engine->setSpeedControl(1.0);
    stepFrames(h.sim, 3); // +0.05s: re-applied throttle
    EXPECT_FALSE(h.output.transmission->isCvtRevHangActive());
    EXPECT_NEAR(h.output.transmission->getCvtRatio(), preLiftRatio, 0.12);
}

TEST(LinuxPortTests, RealisticTorqueCurvesAcrossMidAndHighRpm) {
    struct CurveSpec {
        const char *path;
        double midRpm;
        double highRpm;
        double minMidTqLbFt;
        double maxMidTqLbFt;
        double minHighHp;
        double maxHighHp;
    };
    const CurveSpec specs[] = {
        { "assets/engines/nissan/pr25dd_i4.mr", 4000.0, 6000.0, 165.0, 205.0, 170.0, 210.0 },
        { "assets/engines/vw/ea888_i4.mr", 3500.0, 6000.0, 230.0, 285.0, 235.0, 285.0 },
        { "assets/engines/atg-video-2/01_subaru_ej25_eh.mr", 3500.0, 6000.0, 215.0, 265.0, 210.0, 255.0 }
    };

    for (const CurveSpec &spec : specs) {
        EngineTestHarness h(spec.path);
        ASSERT_NE(h.output.engine, nullptr) << spec.path;
        ASSERT_GT(h.crankAndMeasureIdleRpm(), 400.0) << spec.path;

        const auto mid = h.measureWotDyno(spec.midRpm, 45);
        const auto high = h.measureWotDyno(spec.highRpm, 45);
        const double midTq = (mid.rpm > 1.0) ? (mid.hp * 5252.0 / mid.rpm) : 0.0;
        const double highTq = (high.rpm > 1.0) ? (high.hp * 5252.0 / high.rpm) : 0.0;

        std::cout << "[" << h.output.engine->getName() << "] "
                  << spec.midRpm << " RPM: " << midTq << " lb-ft / " << mid.hp << " hp | "
                  << spec.highRpm << " RPM: " << highTq << " lb-ft / " << high.hp << " hp\n";

        EXPECT_GT(midTq, spec.minMidTqLbFt) << spec.path;
        EXPECT_LT(midTq, spec.maxMidTqLbFt) << spec.path;
        EXPECT_GT(high.hp, spec.minHighHp) << spec.path;
        EXPECT_LT(high.hp, spec.maxHighHp) << spec.path;
        EXPECT_GT(high.hp, mid.hp) << spec.path;
    }
}

TEST(LinuxPortTests, DISABLED_SimulationThroughputBenchmark) {
    struct BenchCase {
        const char *label;
        const char *path;
        int frames;
    };
    const BenchCase cases[] = {
        { "LFA V10 (10-cyl)", "assets/engines/atg-video-2/10_lfa_v10.mr", 120 },
        { "Hellcat SC V8", "assets/engines/dodge/hellcat_v8.mr", 120 },
        { "992 Turbo S B6", "assets/engines/porsche/992_turbo_s_b6.mr", 120 },
        { "Q5 EA888 I4", "assets/engines/vw/ea888_i4.mr", 120 },
    };

    for (const BenchCase &bc : cases) {
        EngineTestHarness h(bc.path);
        ASSERT_NE(h.output.engine, nullptr) << bc.path;
        h.output.engine->getIgnitionModule()->m_enabled = true;
        h.output.transmission->changeGear(-1);
        h.output.transmission->setClutchPressure(0.0);
        h.sim.m_dyno.m_rotationSpeed = units::rpm(5500.0);
        h.sim.m_dyno.m_hold = true;
        h.sim.m_dyno.m_enabled = true;
        h.output.engine->setSpeedControl(1.0);
        stepFrames(h.sim, 30);

        const auto t0 = std::chrono::steady_clock::now();
        stepFrames(h.sim, bc.frames);
        const auto t1 = std::chrono::steady_clock::now();

        const double elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        const double simMs = (bc.frames / 60.0) * 1000.0;
        const double xRealtime = simMs / elapsedMs;
        std::cout << "[BENCH] " << bc.label
                  << " (" << h.output.engine->getSimulationFrequency() << " Hz, "
                  << h.output.engine->getCylinderCount() << " cyl): "
                  << elapsedMs << " ms for " << simMs << " ms sim ("
                  << xRealtime << "x realtime)\n";
    }
}
#endif /* ATG_ENGINE_SIM_PIRANHA_ENABLED */
