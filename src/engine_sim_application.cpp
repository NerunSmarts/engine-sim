#include "../include/engine_sim_application.h"

#include "../include/piston_object.h"
#include "../include/connecting_rod_object.h"
#include "../include/constants.h"
#include "../include/units.h"
#include "../include/crankshaft_object.h"
#include "../include/cylinder_bank_object.h"
#include "../include/cylinder_head_object.h"
#include "../include/ui_button.h"
#include "../include/combustion_chamber_object.h"
#include "../include/csv_io.h"
#include "../include/exhaust_system.h"
#include "../include/feedback_comb_filter.h"
#include "../include/utilities.h"

#include "../scripting/include/compiler.h"

#define SDL_MAIN_HANDLED
#include <SDL.h>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <regex>
#include <stdlib.h>
#include <sstream>
#include <utility>

#if defined(__APPLE__)
std::string openMacFileDialog(const std::string &title, const std::string &initialDir);
#elif !defined(_WIN32)
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#if ATG_ENGINE_SIM_DISCORD_ENABLED
#include "../discord/Discord.h"
#endif

std::string EngineSimApplication::s_buildVersion = "0.1.12a";

namespace {

constexpr int ControllerTriggerDeadzone = 800;
constexpr int ControllerStickDeadzone = 3200;
constexpr double AnalogShiftEngageThreshold = 0.65;
constexpr double AnalogShiftReleaseThreshold = 0.35;

double normalizeControllerTrigger(Sint16 value) {
    if (value <= ControllerTriggerDeadzone) {
        return 0.0;
    }

    const double range = static_cast<double>(32767 - ControllerTriggerDeadzone);
    return clamp((static_cast<double>(value) - ControllerTriggerDeadzone) / range);
}

double normalizeControllerAxis(Sint16 value, int deadzone) {
    const int absValue = std::abs(static_cast<int>(value));
    if (absValue <= deadzone) {
        return 0.0;
    }

    const double maxAxis = (value < 0) ? 32768.0 : 32767.0;
    const double normalized =
        (static_cast<double>(absValue) - deadzone) / (maxAxis - deadzone);
    const double clamped = clamp(normalized);
    return (value < 0) ? -clamped : clamped;
}

double normalizeUnipolarJoystickAxis(Sint16 value) {
    // Raw pedals/triggers on SDL_Joystick often report -32768 (rest) to +32767 (full)
    // or 0..32767. Treat > deadzone smoothly, or remap if rested near -32768.
    if (value <= ControllerTriggerDeadzone) {
        return 0.0;
    }
    return normalizeControllerTrigger(value);
}

std::string readFileText(const std::string &path) {
    std::ifstream in(path, std::ios::in);
    if (!in.is_open()) {
        return "";
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

std::string stripMrComments(const std::string &source) {
    std::istringstream in(source);
    std::ostringstream out;
    std::string line;
    while (std::getline(in, line)) {
        const size_t pos = line.find("//");
        if (pos != std::string::npos) {
            out << line.substr(0, pos) << "\n";
        }
        else {
            out << line << "\n";
        }
    }
    return out.str();
}

std::string findFirstThemeNodeName(const std::string &source) {
    const std::string clean = stripMrComments(source);
    const std::regex themeRegex(R"(\bpublic\s+node\s+(use_[A-Za-z0-9_]+)\b)");
    std::smatch match;
    if (std::regex_search(clean, match, themeRegex) && match.size() > 1) {
        return match[1].str();
    }

    const std::regex anyPublicRegex(R"(\bpublic\s+node\s+([A-Za-z0-9_]+)\b)");
    if (std::regex_search(clean, match, anyPublicRegex) && match.size() > 1) {
        return match[1].str();
    }

    return "";
}

bool scriptDefinesMainNode(const std::string &source) {
    const std::string clean = stripMrComments(source);
    return std::regex_search(clean, std::regex(R"(\bpublic\s+node\s+main\b)"));
}

bool scriptInvokesTopLevelMain(const std::string &source) {
    const std::string clean = stripMrComments(source);
    int depth = 0;
    std::istringstream in(clean);
    std::string line;
    while (std::getline(in, line)) {
        if (depth == 0 && std::regex_search(line, std::regex(R"(\bmain\s*\(\s*\))"))) {
            return true;
        }
        for (char c : line) {
            if (c == '{') ++depth;
            else if (c == '}' && depth > 0) --depth;
        }
    }
    return false;
}

bool scriptInvokesTopLevelTheme(const std::string &source) {
    const std::string clean = stripMrComments(source);
    int depth = 0;
    std::istringstream in(clean);
    std::string line;
    while (std::getline(in, line)) {
        if (depth == 0 &&
            (std::regex_search(line, std::regex(R"(\buse_[A-Za-z0-9_]+\s*\()")) ||
             std::regex_search(line, std::regex(R"(\bset_application_settings\s*\()"))))
        {
            return true;
        }
        for (char c : line) {
            if (c == '{') ++depth;
            else if (c == '}' && depth > 0) --depth;
        }
    }
    return false;
}

std::string findImportFromMainMr(const std::string &mainMrPath, const std::string &prefix) {
    const std::string clean = stripMrComments(readFileText(mainMrPath));
    std::istringstream in(clean);
    std::string line;
    const std::regex importRegex("\\bimport\\s+\"([^\"]+)\"");
    while (std::getline(in, line)) {
        std::smatch match;
        if (std::regex_search(line, match, importRegex) && match.size() > 1) {
            const std::string rel = match[1].str();
            if (rel.rfind(prefix, 0) == 0) {
                return rel;
            }
        }
    }
    return "";
}

#if !defined(_WIN32) && !defined(__APPLE__)
std::string runNativeFileDialog(const std::string &title, const std::string &initialDir) {
    int pipeFd[2];
    if (pipe(pipeFd) != 0) {
        return "";
    }

    const bool hasKdialog = std::filesystem::exists("/usr/bin/kdialog");
    const bool hasZenity = std::filesystem::exists("/usr/bin/zenity");
    if (!hasKdialog && !hasZenity) {
        close(pipeFd[0]);
        close(pipeFd[1]);
        return "";
    }

    const pid_t pid = fork();
    if (pid < 0) {
        close(pipeFd[0]);
        close(pipeFd[1]);
        return "";
    }

    if (pid == 0) {
        close(pipeFd[0]);
        dup2(pipeFd[1], STDOUT_FILENO);
        close(pipeFd[1]);

        if (hasKdialog) {
            std::string startDir = initialDir;
            const char *argv[] = {
                "kdialog",
                "--title",
                title.c_str(),
                "--getopenfilename",
                startDir.c_str(),
                "*.mr|Engine Sim Scripts (*.mr)",
                nullptr
            };
            execv("/usr/bin/kdialog", const_cast<char *const *>(argv));
        }
        else {
            std::string startArg = initialDir;
            if (!startArg.empty() && startArg.back() != '/') {
                startArg += '/';
            }
            const std::string titleArg = "--title=" + title;
            const std::string fileArg = "--filename=" + startArg;
            const char *argv[] = {
                "zenity",
                "--file-selection",
                titleArg.c_str(),
                fileArg.c_str(),
                "--file-filter=Engine Sim Scripts (*.mr) | *.mr",
                nullptr
            };
            execv("/usr/bin/zenity", const_cast<char *const *>(argv));
        }
        _exit(127);
    }

    close(pipeFd[1]);
    std::string output;
    char buf[512];
    ssize_t n = 0;
    while ((n = read(pipeFd[0], buf, sizeof(buf))) > 0) {
        output.append(buf, static_cast<size_t>(n));
    }
    close(pipeFd[0]);

    int status = 0;
    waitpid(pid, &status, 0);

    while (!output.empty() && (output.back() == '\n' || output.back() == '\r')) {
        output.pop_back();
    }

    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        return "";
    }

    return output;
}
#endif

} /* namespace */

EngineSimApplication::EngineSimApplication() {
    m_assetPath = "";

    m_geometryVertexBuffer = nullptr;
    m_geometryIndexBuffer = nullptr;

    m_paused = false;
    m_recording = false;
    m_screenResolutionIndex = 0;
    for (int i = 0; i < ScreenResolutionHistoryLength; ++i) {
        m_screenResolution[i][0] = m_screenResolution[i][1] = 0;
    }

    m_background = ysColor::srgbiToLinear(0x0E1012);
    m_foreground = ysColor::srgbiToLinear(0xFFFFFF);
    m_shadow = ysColor::srgbiToLinear(0x0E1012);
    m_highlight1 = ysColor::srgbiToLinear(0xEF4545);
    m_highlight2 = ysColor::srgbiToLinear(0xFFFFFF);
    m_pink = ysColor::srgbiToLinear(0xF394BE);
    m_red = ysColor::srgbiToLinear(0xEE4445);
    m_orange = ysColor::srgbiToLinear(0xF4802A);
    m_yellow = ysColor::srgbiToLinear(0xFDBD2E);
    m_blue = ysColor::srgbiToLinear(0x77CEE0);
    m_green = ysColor::srgbiToLinear(0xBDD869);

    m_displayHeight = (float)units::distance(2.0, units::foot);
    m_outputAudioBuffer = nullptr;
    m_audioSource = nullptr;

    m_torque = 0;
    m_dynoSpeed = 0;

    m_simulator = nullptr;
    m_engineView = nullptr;
    m_rightGaugeCluster = nullptr;
    m_temperatureGauge = nullptr;
    m_oscCluster = nullptr;
    m_performanceCluster = nullptr;
    m_loadSimulationCluster = nullptr;
    m_mixerCluster = nullptr;
    m_infoCluster = nullptr;
    m_iceEngine = nullptr;
    m_mainRenderTarget = nullptr;

    m_vehicle = nullptr;
    m_transmission = nullptr;

    m_oscillatorSampleOffset = 0;
    m_gameWindowHeight = 256;
    m_screenWidth = 256;
    m_screenHeight = 256;
    m_screen = 0;
    m_viewParameters.Layer0 = 0;
    m_viewParameters.Layer1 = 0;

    m_displayAngle = 0.0f;
}

EngineSimApplication::~EngineSimApplication() {
    /* void */
}

void EngineSimApplication::initialize(void *instance, ysContextObject::DeviceAPI api) {
    dbasic::Path modulePath = dbasic::GetModulePath();
    dbasic::Path confPath = modulePath.Append("delta.conf");

    std::string enginePath = "../dependencies/submodules/delta-studio/engines/basic";
    m_assetPath = "../assets";
    if (confPath.Exists()) {
        std::fstream confFile(confPath.ToString(), std::ios::in);

        std::getline(confFile, enginePath);
        std::getline(confFile, m_assetPath);
        enginePath = modulePath.Append(enginePath).ToString();
        m_assetPath = modulePath.Append(m_assetPath).ToString();

        confFile.close();
    }
    else if (!std::filesystem::exists(enginePath) || !std::filesystem::exists(m_assetPath)) {
        if (std::filesystem::exists("dependencies/submodules/delta-studio/engines/basic") &&
            std::filesystem::exists("assets"))
        {
            enginePath = "dependencies/submodules/delta-studio/engines/basic";
            m_assetPath = "assets";
        }
        else {
            enginePath = modulePath.Append("../dependencies/submodules/delta-studio/engines/basic").ToString();
            m_assetPath = modulePath.Append("../assets").ToString();
#if defined(__APPLE__)
            const auto sourceRoot = std::filesystem::path(modulePath.ToString()) / "../..";
            const auto sourceEngine = sourceRoot / "dependencies/submodules/delta-studio/engines/basic";
            const auto sourceAssets = sourceRoot / "assets";
            if ((!std::filesystem::exists(enginePath) || !std::filesystem::exists(m_assetPath)) &&
                std::filesystem::exists(sourceEngine) && std::filesystem::exists(sourceAssets)) {
                enginePath = sourceEngine.string();
                m_assetPath = sourceAssets.string();
            }
#endif
        }
    }

    m_engine.GetConsole()->SetDefaultFontDirectory(enginePath + "/fonts/");

    const std::string shaderPath = enginePath + "/shaders/";
    const std::string winTitle = "Engine Sim | AngeTheGreat | v" + s_buildVersion;
    dbasic::DeltaEngine::GameEngineSettings settings;
    settings.API = api;
    settings.DepthBuffer = false;
    settings.Instance = instance;
    settings.ShaderDirectory = shaderPath.c_str();
    settings.WindowTitle = winTitle.c_str();
    settings.WindowPositionX = 0;
    settings.WindowPositionY = 0;
    settings.WindowStyle = ysWindow::WindowStyle::Windowed;
    settings.WindowWidth = 1920;
    settings.WindowHeight = 1080;

    if (m_engine.CreateGameWindow(settings) != ysError::None || m_engine.GetDevice() == nullptr) {
        std::cerr << "Failed to initialize game window or graphics device." << std::endl;
        return;
    }

    m_engine.GetDevice()->CreateSubRenderTarget(
        &m_mainRenderTarget,
        m_engine.GetScreenRenderTarget(),
        0,
        0,
        0,
        0);

    m_engine.InitializeShaderSet(&m_shaderSet);
    m_shaders.Initialize(
        &m_shaderSet,
        m_mainRenderTarget,
        m_engine.GetScreenRenderTarget(),
        m_engine.GetDefaultShaderProgram(),
        m_engine.GetDefaultInputLayout());
    m_engine.InitializeConsoleShaders(&m_shaderSet);
    m_engine.SetShaderSet(&m_shaderSet);

    m_shaders.SetClearColor(ysColor::srgbiToLinear(0x34, 0x98, 0xdb));

    m_assetManager.SetEngine(&m_engine);

    m_engine.GetDevice()->CreateIndexBuffer(
        &m_geometryIndexBuffer, sizeof(unsigned short) * 200000, nullptr);
    m_engine.GetDevice()->CreateVertexBuffer(
        &m_geometryVertexBuffer, sizeof(dbasic::Vertex) * 100000, nullptr);

    m_geometryGenerator.initialize(100000, 200000);

    initialize();
}

void EngineSimApplication::initialize() {
    m_shaders.SetClearColor(ysColor::srgbiToLinear(0x34, 0x98, 0xdb));
    m_assetManager.CompileInterchangeFile((m_assetPath + "/assets").c_str(), 1.0f, true);
    m_assetManager.LoadSceneFile((m_assetPath + "/assets").c_str(), true);

    m_textRenderer.SetEngine(&m_engine);
    m_textRenderer.SetRenderer(m_engine.GetUiRenderer());
    m_textRenderer.SetFont(m_engine.GetConsole()->GetFont());

    loadScript();

    m_audioBuffer.initialize(44100, 44100);
    m_audioBuffer.m_writePointer = (int)(44100 * 0.1);

    ysAudioParameters params;
    params.m_bitsPerSample = 16;
    params.m_channelCount = 1;
    params.m_sampleRate = 44100;
    m_outputAudioBuffer =
        m_engine.GetAudioDevice()->CreateBuffer(&params, 44100);

    m_audioSource = m_engine.GetAudioDevice()->CreateSource(m_outputAudioBuffer);
    m_audioSource->SetMode((m_simulator->getEngine() != nullptr)
        ? ysAudioSource::Mode::Loop
        : ysAudioSource::Mode::Stop);
    m_audioSource->SetPan(0.0f);
    m_audioSource->SetVolume(1.0f);

    if (SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER | SDL_INIT_JOYSTICK) == 0) {
        m_controllerSubsystemActive = true;
        SDL_GameControllerEventState(SDL_ENABLE);
        SDL_JoystickEventState(SDL_ENABLE);
        openControllerIfAvailable();
    }

    startPhysicsThread();

#ifdef ATG_ENGINE_SIM_DISCORD_ENABLED
    // Create a global instance of discord-rpc
    CDiscord::CreateInstance();

    // Enable it, this needs to be set via a config file of some sort. 
    GetDiscordManager()->SetUseDiscord(true);
    DiscordRichPresence passMe = { 0 };

    std::string engineName = (m_iceEngine != nullptr)
        ? m_iceEngine->getName()
        : "Broken Engine";

    GetDiscordManager()->SetStatus(passMe, engineName, s_buildVersion);
#endif /* ATG_ENGINE_SIM_DISCORD_ENABLED */
}

void EngineSimApplication::process(float frame_dt) {
    frame_dt = static_cast<float>(clamp(frame_dt, 1 / 2000.0f, 1 / 30.0f));

    if (m_simulator == nullptr) {
        return;
    }

    m_simulator->setSimulationSpeed(m_simulationSpeed);

    if (m_iceEngine != nullptr) {
        if (m_simulator->m_dyno.m_enabled) {
            if (!m_simulator->m_dyno.m_hold) {
                if (m_simulator->getFilteredDynoTorque() > units::torque(1.0, units::ft_lb)) {
                    m_dynoSpeed += units::rpm(500) * frame_dt;
                }
                else {
                    m_dynoSpeed *= (1 / (1 + frame_dt));
                }

                if (m_dynoSpeed > m_iceEngine->getRedline()) {
                    m_simulator->m_dyno.m_enabled = false;
                    m_dynoSpeed = units::rpm(0);
                }
            }
        }
        else {
            if (!m_simulator->m_dyno.m_hold) {
                m_dynoSpeed = units::rpm(0);
            }
        }

        m_dynoSpeed = clamp(m_dynoSpeed, m_iceEngine->getDynoMinSpeed(), m_iceEngine->getDynoMaxSpeed());
        m_simulator->m_dyno.m_rotationSpeed = m_dynoSpeed;
    }

    m_simulator->startFrame(frame_dt);

    auto proc_t0 = std::chrono::steady_clock::now();
    const int iterationCount = m_simulator->getFrameIterationCount();
    while (m_simulator->simulateStep()) {
        m_oscCluster->sample();
    }

    auto proc_t1 = std::chrono::steady_clock::now();

    m_simulator->endFrame();

    auto duration = proc_t1 - proc_t0;
    if (iterationCount > 0) {
        m_performanceCluster->addTimePerTimestepSample(
            (duration.count() / 1E9) / iterationCount);
    }

    const SampleOffset safeWritePosition = m_audioSource->GetCurrentWritePosition();
    const SampleOffset writePosition = m_audioBuffer.m_writePointer;

    SampleOffset targetWritePosition =
        m_audioBuffer.getBufferIndex(safeWritePosition, (int)(44100 * 0.1));
    SampleOffset maxWrite = m_audioBuffer.offsetDelta(writePosition, targetWritePosition);

    SampleOffset currentLead = m_audioBuffer.offsetDelta(safeWritePosition, writePosition);
    SampleOffset newLead = m_audioBuffer.offsetDelta(safeWritePosition, targetWritePosition);

    if (currentLead > 44100 * 0.5) {
        m_audioBuffer.m_writePointer = m_audioBuffer.getBufferIndex(safeWritePosition, (int)(44100 * 0.05));
        currentLead = m_audioBuffer.offsetDelta(safeWritePosition, m_audioBuffer.m_writePointer);
        maxWrite = m_audioBuffer.offsetDelta(m_audioBuffer.m_writePointer, targetWritePosition);
    }

    if (currentLead > newLead) {
        maxWrite = 0;
    }

    int readSamples = 0;
    if (maxWrite > 0) {
        int16_t *samples = new int16_t[maxWrite];
        readSamples = m_simulator->readAudioOutput(maxWrite, samples);

        for (SampleOffset i = 0; i < (SampleOffset)readSamples && i < maxWrite; ++i) {
            const int16_t sample = samples[i];
            if (m_oscillatorSampleOffset % 4 == 0) {
                m_oscCluster->getAudioWaveformOscilloscope()->addDataPoint(
                    m_oscillatorSampleOffset,
                    sample / (float)(INT16_MAX));
            }

            m_audioBuffer.writeSample(sample, m_audioBuffer.m_writePointer, (int)i);

            m_oscillatorSampleOffset = (m_oscillatorSampleOffset + 1) % (44100 / 10);
        }

        delete[] samples;
    }

    if (readSamples > 0) {
        SampleOffset size0, size1;
        void *data0, *data1;
        m_audioSource->LockBufferSegment(
            m_audioBuffer.m_writePointer, readSamples, &data0, &size0, &data1, &size1);

        m_audioBuffer.copyBuffer(
            reinterpret_cast<int16_t *>(data0), m_audioBuffer.m_writePointer, size0);
        m_audioBuffer.copyBuffer(
            reinterpret_cast<int16_t *>(data1),
            m_audioBuffer.getBufferIndex(m_audioBuffer.m_writePointer, size0),
            size1);

        m_audioSource->UnlockBufferSegments(data0, size0, data1, size1);
        m_audioBuffer.commitBlock(readSamples);
    }

    m_performanceCluster->addInputBufferUsageSample(
        (double)m_simulator->getSynthesizerInputLatency() / m_simulator->getSynthesizerInputLatencyTarget());
    m_performanceCluster->addAudioLatencySample(
        m_audioBuffer.offsetDelta(m_audioSource->GetCurrentWritePosition(), m_audioBuffer.m_writePointer) / (44100 * 0.1));
}

void EngineSimApplication::render() {
    for (SimulationObject *object : m_objects) {
        object->generateGeometry();
    }

    m_viewParameters.Sublayer = 0;
    for (SimulationObject *object : m_objects) {
        object->render(&getViewParameters());
    }

    m_viewParameters.Sublayer = 1;
    for (SimulationObject *object : m_objects) {
        object->render(&getViewParameters());
    }

    m_viewParameters.Sublayer = 2;
    for (SimulationObject *object : m_objects) {
        object->render(&getViewParameters());
    }

    m_uiManager.render();
}

float EngineSimApplication::pixelsToUnits(float pixels) const {
    const float f = m_displayHeight / m_engineView->m_bounds.height();
    return pixels * f;
}

float EngineSimApplication::unitsToPixels(float units) const {
    const float f = m_engineView->m_bounds.height() / m_displayHeight;
    return units * f;
}

void EngineSimApplication::startPhysicsThread() {
    if (m_physicsRunning.load()) {
        return;
    }

    m_physicsRunning.store(true);
    m_physicsThread = std::thread(&EngineSimApplication::physicsThreadLoop, this);
}

void EngineSimApplication::stopPhysicsThread() {
    if (!m_physicsRunning.load()) {
        return;
    }

    m_physicsRunning.store(false);
    m_simulationCv.notify_all();
    if (m_physicsThread.joinable()) {
        m_physicsThread.join();
    }
}

void EngineSimApplication::physicsThreadLoop() {
    constexpr auto targetTickInterval = std::chrono::microseconds(4167); // ~240 Hz
    constexpr double maxSliceDt = 1.0 / 120.0;
    auto lastTime = std::chrono::steady_clock::now();

    while (m_physicsRunning.load(std::memory_order_acquire)) {
        if (m_renderWaiting.load(std::memory_order_acquire)) {
            std::unique_lock<std::mutex> waitLock(m_simulationMutex);
            m_simulationCv.wait_for(waitLock, std::chrono::milliseconds(5), [this] {
                return !m_physicsRunning.load(std::memory_order_acquire) ||
                       !m_renderWaiting.load(std::memory_order_acquire);
            });
            continue;
        }

        const auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - lastTime).count();

        const bool stepRequested = m_physicsStepRequest.exchange(0) > 0;
        if (m_paused && !stepRequested) {
            lastTime = now;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }

        const double dt = stepRequested ? (1.0 / 60.0) : std::min(elapsed, maxSliceDt);
        if (dt >= (1.0 / 1000.0)) {
            lastTime = now;

            std::lock_guard<std::mutex> lock(m_simulationMutex);
            process(static_cast<float>(dt));
        }

        const auto tickEnd = std::chrono::steady_clock::now();
        const auto tickDuration = tickEnd - now;
        if (tickDuration < targetTickInterval) {
            std::this_thread::sleep_for(targetTickInterval - tickDuration);
        }
        else if (!m_renderWaiting.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(std::chrono::microseconds(250));
        }
    }
}

void EngineSimApplication::openControllerIfAvailable() {
    if (m_controller != nullptr || m_joystick != nullptr) {
        return;
    }

    const int joystickCount = SDL_NumJoysticks();
    for (int joystickIndex = 0; joystickIndex < joystickCount; ++joystickIndex) {
        if (SDL_IsGameController(joystickIndex)) {
            m_controller = SDL_GameControllerOpen(joystickIndex);
            if (m_controller != nullptr) {
                return;
            }
        }
    }

    for (int joystickIndex = 0; joystickIndex < joystickCount; ++joystickIndex) {
        if (!SDL_IsGameController(joystickIndex)) {
            m_joystick = SDL_JoystickOpen(joystickIndex);
            if (m_joystick != nullptr) {
                return;
            }
        }
    }
}

void EngineSimApplication::closeController() {
    if (m_controller != nullptr) {
        SDL_GameControllerClose(m_controller);
        m_controller = nullptr;
    }
    if (m_joystick != nullptr) {
        SDL_JoystickClose(m_joystick);
        m_joystick = nullptr;
    }
    m_prevControllerLeftBumper = false;
    m_prevControllerRightBumper = false;
    m_prevControllerDynoButton = false;
    m_prevControllerIgnitionButton = false;
    m_prevControllerHoldButton = false;
    m_analogShiftState = 0;
}

void EngineSimApplication::requestLoadEngine() {
    startFileDialogAsync(false);
}

void EngineSimApplication::requestLoadTheme() {
    startFileDialogAsync(true);
}

void EngineSimApplication::requestReload() {
    m_reloadRequested.store(true, std::memory_order_release);
}

void EngineSimApplication::requestExit() {
    m_exitRequested.store(true, std::memory_order_release);
}

void EngineSimApplication::startFileDialogAsync(bool isTheme) {
#if !defined(_WIN32)
    if (m_dialogOpen.exchange(true, std::memory_order_acq_rel)) {
        return;
    }

    if (m_dialogThread.joinable()) {
        m_dialogThread.join();
    }

    const std::string subDir = isTheme ? "/themes" : "/engines";
    std::string startDir = m_assetPath + subDir;
    if (!std::filesystem::exists(startDir)) {
        startDir = m_assetPath;
    }
    std::error_code ec;
    const std::string canonicalStart = std::filesystem::weakly_canonical(startDir, ec).string();
    if (!canonicalStart.empty()) {
        startDir = canonicalStart;
    }

    const std::string title = isTheme ? "Load Theme (.mr)" : "Load Engine (.mr)";
    if (m_infoCluster != nullptr) {
        m_infoCluster->setLogMessage(isTheme ? "Select a theme script..." : "Select an engine script...");
    }

    const auto finish = [this, isTheme](const std::string &chosen) {
        {
            std::lock_guard<std::mutex> lock(m_dialogMutex);
            m_dialogResultPath = chosen;
            m_dialogIsTheme = isTheme;
            m_dialogCompleted = true;
        }
        m_dialogOpen.store(false, std::memory_order_release);
    };

#if defined(__APPLE__)
    m_openMacDialog = [finish, title, startDir]() {
        finish(openMacFileDialog(title, startDir));
    };
#else
    m_dialogThread = std::thread([finish, title, startDir]() {
        finish(runNativeFileDialog(title, startDir));
    });
#endif
#else
    (void)isTheme;
#endif
}

void EngineSimApplication::reloadActiveScript() {
    stopPhysicsThread();
    if (m_audioSource != nullptr) {
        m_audioSource->SetMode(ysAudioSource::Mode::Stop);
    }

    {
        std::lock_guard<std::mutex> lock(m_simulationMutex);
        loadScript();
    }

    if (m_audioSource != nullptr && m_simulator != nullptr && m_simulator->getEngine() != nullptr) {
        m_audioSource->SetMode(ysAudioSource::Mode::Loop);
    }
    startPhysicsThread();
}

void EngineSimApplication::processPendingUiActions() {
#if defined(__APPLE__)
    if (m_openMacDialog) {
        // AppKit runs a modal loop on the main thread after the simulation mutex is released.
        auto open = std::exchange(m_openMacDialog, {});
        open();
    }
#endif

    std::string chosenPath;
    bool chosenIsTheme = false;
    bool hasDialogResult = false;
    {
        std::lock_guard<std::mutex> lock(m_dialogMutex);
        if (m_dialogCompleted) {
            chosenPath = m_dialogResultPath;
            chosenIsTheme = m_dialogIsTheme;
            m_dialogCompleted = false;
            m_dialogResultPath.clear();
            hasDialogResult = true;
        }
    }

    if (hasDialogResult) {
        if (chosenPath.empty()) {
            if (m_infoCluster != nullptr) {
                m_infoCluster->setLogMessage(chosenIsTheme ? "Theme load cancelled" : "Engine load cancelled");
            }
        }
        else {
            const std::string prevEngine = m_selectedEnginePath;
            const std::string prevTheme = m_selectedThemePath;

            if (chosenIsTheme) {
                m_selectedThemePath = chosenPath;
            }
            else {
                m_selectedEnginePath = chosenPath;
            }

            Engine *engine = nullptr;
            Vehicle *vehicle = nullptr;
            Transmission *transmission = nullptr;
            if (compileConfiguredScript(
                    m_selectedEnginePath,
                    m_selectedThemePath,
                    &engine,
                    &vehicle,
                    &transmission))
            {
                stopPhysicsThread();
                if (m_audioSource != nullptr) {
                    m_audioSource->SetMode(ysAudioSource::Mode::Stop);
                }

                {
                    std::lock_guard<std::mutex> lock(m_simulationMutex);
                    loadEngine(engine, vehicle, transmission);
                    refreshUserInterface();
                }

                if (m_audioSource != nullptr && m_simulator != nullptr && m_simulator->getEngine() != nullptr) {
                    m_audioSource->SetMode(ysAudioSource::Mode::Loop);
                }
                startPhysicsThread();

                if (m_infoCluster != nullptr) {
                    const std::string stem = std::filesystem::path(chosenPath).filename().string();
                    m_infoCluster->setLogMessage(
                        std::string(chosenIsTheme ? "Loaded theme: " : "Loaded engine: ") + stem);
                }
            }
            else {
                m_selectedEnginePath = prevEngine;
                m_selectedThemePath = prevTheme;
                if (m_infoCluster != nullptr) {
                    const std::string stem = std::filesystem::path(chosenPath).filename().string();
                    m_infoCluster->setLogMessage("Failed to compile: " + stem);
                }
            }
        }
    }

    if (m_reloadRequested.exchange(false, std::memory_order_acq_rel)) {
        reloadActiveScript();
        if (m_infoCluster != nullptr) {
            m_infoCluster->setLogMessage("Reloaded script");
        }
    }
}

void EngineSimApplication::shiftGear(int delta) {
    Transmission *transmission = m_simulator->getTransmission();
    if (transmission == nullptr) {
        return;
    }

    const int prevGear = transmission->getGear();
    transmission->changeGear(prevGear + delta);
    const int newGear = transmission->getGear();
    if (newGear == prevGear) {
        return;
    }

    if (delta > 0) {
        m_infoCluster->setLogMessage(
            "UPSHIFTED TO " + std::to_string(newGear + 1));
    }
    else if (newGear != -1) {
        m_infoCluster->setLogMessage(
            "DOWNSHIFTED TO " + std::to_string(newGear + 1));
    }
    else {
        m_infoCluster->setLogMessage("SHIFTED TO NEUTRAL");
    }
}

void EngineSimApplication::run() {
    if (!m_engine.IsInitialized() || !m_engine.IsOpen() || m_simulator == nullptr) {
        return;
    }

    while (true) {
        m_engine.StartFrame();

        if (!m_engine.IsOpen()) break;
        if (m_engine.ProcessKeyDown(ysKey::Code::Escape) ||
            m_exitRequested.load(std::memory_order_acquire))
        {
            break;
        }

        if (m_engine.ProcessKeyDown(ysKey::Code::Return)) {
            requestReload();
        }

        if (m_engine.ProcessKeyDown(ysKey::Code::Tab)) {
            m_screen++;
            if (m_screen > 2) m_screen = 0;
        }

        if (m_engine.ProcessKeyDown(ysKey::Code::F)) {
            if (m_engine.GetGameWindow()->GetWindowStyle() != ysWindow::WindowStyle::Fullscreen) {
                m_engine.GetGameWindow()->SetWindowStyle(ysWindow::WindowStyle::Fullscreen);
                m_infoCluster->setLogMessage("Entered fullscreen mode");
            }
            else {
                m_engine.GetGameWindow()->SetWindowStyle(ysWindow::WindowStyle::Windowed);
                m_infoCluster->setLogMessage("Exited fullscreen mode");
            }
        }

        m_gameWindowHeight = m_engine.GetGameWindow()->GetGameHeight();
        m_screenHeight = m_engine.GetGameWindow()->GetScreenHeight();
        m_screenWidth = m_engine.GetGameWindow()->GetScreenWidth();

        updateScreenSizeStability();

        if (m_engine.ProcessKeyDown(ysKey::Code::Insert) &&
            m_engine.GetGameWindow()->IsActive()) {
            if (!isRecording() && readyToRecord()) {
                startRecording();
            }
            else if (isRecording()) {
                stopRecording();
            }
        }

        if (isRecording() && !readyToRecord()) {
            stopRecording();
        }

        if (m_paused && m_engine.ProcessKeyDown(ysKey::Code::Right)) {
            m_physicsStepRequest.fetch_add(1);
        }

        m_renderWaiting.store(true, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(m_simulationMutex);
            m_renderWaiting.store(false, std::memory_order_release);
            processEngineInput();
            m_uiManager.update(m_engine.GetFrameLength());
            renderScene();
        }
        m_simulationCv.notify_all();

        processPendingUiActions();
        if (m_exitRequested.load(std::memory_order_acquire)) {
            break;
        }

        m_engine.EndFrame();

        if (isRecording()) {
            recordFrame();
        }
    }

    stopPhysicsThread();

    if (isRecording()) {
        stopRecording();
    }

    m_simulator->endAudioRenderingThread();
}

void EngineSimApplication::destroy() {
    stopPhysicsThread();
    if (m_dialogThread.joinable()) {
        m_dialogThread.join();
    }
    closeController();

    if (m_controllerSubsystemActive) {
        SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER | SDL_INIT_JOYSTICK);
        m_controllerSubsystemActive = false;
    }

    if (m_engine.IsInitialized()) {
        m_shaderSet.Destroy();

        if (m_engine.GetDevice() != nullptr) {
            m_engine.GetDevice()->DestroyGPUBuffer(m_geometryVertexBuffer);
            m_engine.GetDevice()->DestroyGPUBuffer(m_geometryIndexBuffer);
        }

        m_assetManager.Destroy();
        m_engine.Destroy();
    }

    if (m_simulator != nullptr) {
        m_simulator->destroy();
    }
    m_audioBuffer.destroy();
}

void EngineSimApplication::loadEngine(
    Engine *engine,
    Vehicle *vehicle,
    Transmission *transmission)
{
    destroyObjects();

    if (m_simulator != nullptr) {
        m_simulator->releaseSimulation();
        delete m_simulator;
    }

    if (m_vehicle != nullptr) {
        delete m_vehicle;
        m_vehicle = nullptr;
    }

    if (m_transmission != nullptr) {
        delete m_transmission;
        m_transmission = nullptr;
    }

    if (m_iceEngine != nullptr) {
        m_iceEngine->destroy();
        delete m_iceEngine;
    }

    m_iceEngine = engine;
    m_vehicle = vehicle;
    m_transmission = transmission;

    m_simulator = engine->createSimulator(vehicle, transmission);

    if (engine == nullptr || vehicle == nullptr || transmission == nullptr) {
        m_iceEngine = nullptr;
        m_viewParameters.Layer1 = 0;

        return;
    }

    createObjects(engine);

    m_viewParameters.Layer1 = engine->getMaxDepth();
    engine->calculateDisplacement();

    m_simulator->setSimulationFrequency(engine->getSimulationFrequency());

    Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
    audioParams.inputSampleNoise = static_cast<float>(engine->getInitialJitter());
    audioParams.airNoise = static_cast<float>(engine->getInitialNoise());
    audioParams.dF_F_mix = static_cast<float>(engine->getInitialHighFrequencyGain());
    m_simulator->synthesizer().setAudioParameters(audioParams);

    for (int i = 0; i < engine->getExhaustSystemCount(); ++i) {
        ImpulseResponse *response = engine->getExhaustSystem(i)->getImpulseResponse();

#if defined(_WIN32)
        ysWindowsAudioWaveFile waveFile;
#else
        ysSDLAudioWaveFile waveFile;
#endif
        if (waveFile.OpenFile(response->getFilename().c_str()) == ysAudioFile::Error::None &&
            waveFile.GetSampleCount() > 0)
        {
            waveFile.InitializeInternalBuffer(waveFile.GetSampleCount());
            waveFile.FillBuffer(0);
            waveFile.CloseFile();

            m_simulator->synthesizer().initializeImpulseResponse(
                reinterpret_cast<const int16_t *>(waveFile.GetBuffer()),
                waveFile.GetSampleCount(),
                response->getVolume(),
                i
            );

            waveFile.DestroyInternalBuffer();
        }
    }

    m_simulator->startAudioRenderingThread();
}

void EngineSimApplication::drawGenerated(
    const GeometryGenerator::GeometryIndices &indices,
    int layer)
{
    drawGenerated(indices, layer, m_shaders.GetRegularFlags());
}

void EngineSimApplication::drawGeneratedUi(
    const GeometryGenerator::GeometryIndices &indices,
    int layer)
{
    drawGenerated(indices, layer, m_shaders.GetUiFlags());
}

void EngineSimApplication::drawGenerated(
    const GeometryGenerator::GeometryIndices &indices,
    int layer,
    dbasic::StageEnableFlags flags)
{
    m_engine.DrawGeneric(
        flags,
        m_geometryIndexBuffer,
        m_geometryVertexBuffer,
        sizeof(dbasic::Vertex),
        indices.BaseIndex,
        indices.BaseVertex,
        indices.FaceCount,
        false,
        layer);
}

void EngineSimApplication::configure(const ApplicationSettings &settings) {
    m_applicationSettings = settings;

    if (settings.startFullscreen) {
        m_engine.GetGameWindow()->SetWindowStyle(ysWindow::WindowStyle::Fullscreen);
    }

    m_background = ysColor::srgbiToLinear(m_applicationSettings.colorBackground);
    m_foreground = ysColor::srgbiToLinear(m_applicationSettings.colorForeground);
    m_shadow = ysColor::srgbiToLinear(m_applicationSettings.colorShadow);
    m_highlight1 = ysColor::srgbiToLinear(m_applicationSettings.colorHighlight1);
    m_highlight2 = ysColor::srgbiToLinear(m_applicationSettings.colorHighlight2);
    m_pink = ysColor::srgbiToLinear(m_applicationSettings.colorPink);
    m_red = ysColor::srgbiToLinear(m_applicationSettings.colorRed);
    m_orange = ysColor::srgbiToLinear(m_applicationSettings.colorOrange);
    m_yellow = ysColor::srgbiToLinear(m_applicationSettings.colorYellow);
    m_blue = ysColor::srgbiToLinear(m_applicationSettings.colorBlue);
    m_green = ysColor::srgbiToLinear(m_applicationSettings.colorGreen);
}

void EngineSimApplication::createObjects(Engine *engine) {
    for (int i = 0; i < engine->getCylinderCount(); ++i) {
        ConnectingRodObject *rodObject = new ConnectingRodObject;
        rodObject->initialize(this);
        rodObject->m_connectingRod = engine->getConnectingRod(i);
        m_objects.push_back(rodObject);

        PistonObject *pistonObject = new PistonObject;
        pistonObject->initialize(this);
        pistonObject->m_piston = engine->getPiston(i);
        m_objects.push_back(pistonObject);

        CombustionChamberObject *ccObject = new CombustionChamberObject;
        ccObject->initialize(this);
        ccObject->m_chamber = m_iceEngine->getChamber(i);
        m_objects.push_back(ccObject);
    }

    for (int i = 0; i < engine->getCrankshaftCount(); ++i) {
        CrankshaftObject *crankshaftObject = new CrankshaftObject;
        crankshaftObject->initialize(this);
        crankshaftObject->m_crankshaft = engine->getCrankshaft(i);
        m_objects.push_back(crankshaftObject);
    }

    for (int i = 0; i < engine->getCylinderBankCount(); ++i) {
        CylinderBankObject *cbObject = new CylinderBankObject;
        cbObject->initialize(this);
        cbObject->m_bank = engine->getCylinderBank(i);
        cbObject->m_head = engine->getHead(i);
        m_objects.push_back(cbObject);

        CylinderHeadObject *chObject = new CylinderHeadObject;
        chObject->initialize(this);
        chObject->m_head = engine->getHead(i);
        chObject->m_engine = engine;
        m_objects.push_back(chObject);
    }
}

void EngineSimApplication::destroyObjects() {
    for (SimulationObject *object : m_objects) {
        object->destroy();
        delete object;
    }

    m_objects.clear();
}

const SimulationObject::ViewParameters &
    EngineSimApplication::getViewParameters() const
{
    return m_viewParameters;
}

bool EngineSimApplication::compileConfiguredScript(
    const std::string &enginePath,
    const std::string &themePath,
    Engine **engine,
    Vehicle **vehicle,
    Transmission **transmission)
{
    *engine = nullptr;
    *vehicle = nullptr;
    *transmission = nullptr;

#ifdef ATG_ENGINE_SIM_PIRANHA_ENABLED
    es_script::Compiler compiler;
    compiler.initialize();

    std::error_code ec;
    const std::string canonAssets = std::filesystem::weakly_canonical(m_assetPath, ec).string();
    const std::string canonEs = std::filesystem::weakly_canonical(m_assetPath + "/../es", ec).string();
    if (!canonAssets.empty()) {
        compiler.addSearchPath(canonAssets + "/");
    }
    if (!canonEs.empty()) {
        compiler.addSearchPath(canonEs + "/");
    }

    const std::string mainScript = m_assetPath + "/main.mr";
    bool compiled = false;
    std::string tempScriptPath;

    if (enginePath.empty() && themePath.empty()) {
        compiled = compiler.compile(mainScript);
    }
    else {
        std::string resolvedEngine = enginePath;
        if (resolvedEngine.empty()) {
            const std::string relEngine = findImportFromMainMr(mainScript, "engines/");
            resolvedEngine = !relEngine.empty() ? (m_assetPath + "/" + relEngine) : mainScript;
        }
        resolvedEngine = std::filesystem::weakly_canonical(resolvedEngine, ec).string();

        std::string resolvedTheme = themePath;
        if (resolvedTheme.empty()) {
            const std::string relTheme = findImportFromMainMr(mainScript, "themes/");
            if (!relTheme.empty()) {
                resolvedTheme = m_assetPath + "/" + relTheme;
            }
            else {
                resolvedTheme = m_assetPath + "/themes/default.mr";
            }
        }
        resolvedTheme = std::filesystem::weakly_canonical(resolvedTheme, ec).string();

        const std::string engineDir = std::filesystem::path(resolvedEngine).parent_path().string();
        if (!engineDir.empty()) {
            compiler.addSearchPath(engineDir + "/");
        }

        const std::string engineSource = readFileText(resolvedEngine);
        const std::string themeSource = readFileText(resolvedTheme);
        const std::string themeNode = findFirstThemeNodeName(themeSource);

        if (themePath.empty() && scriptInvokesTopLevelMain(engineSource) && scriptInvokesTopLevelTheme(engineSource)) {
            compiled = compiler.compile(resolvedEngine);
        }
        else {
            const std::string uniqueTag = std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count());
            tempScriptPath = (std::filesystem::temp_directory_path() / ("engine_sim_session_" + uniqueTag + ".mr")).string();

            std::ofstream wrapper(tempScriptPath, std::ios::out | std::ios::trunc);
            if (wrapper.is_open()) {
                wrapper << "import \"engine_sim.mr\"\n";
                if (!resolvedTheme.empty() && !themeNode.empty() && !scriptInvokesTopLevelTheme(engineSource)) {
                    wrapper << "import \"" << resolvedTheme << "\"\n";
                }
                else if (!themePath.empty() && !resolvedTheme.empty() && !themeNode.empty()) {
                    // Explicit theme override: import the chosen theme and apply it after engine's defaults
                    wrapper << "import \"" << resolvedTheme << "\"\n";
                }
                wrapper << "import \"" << resolvedEngine << "\"\n\n";

                if (scriptDefinesMainNode(engineSource)) {
                    wrapper << "main()\n";
                }
                if (!themeNode.empty() && (!themePath.empty() || !scriptInvokesTopLevelTheme(engineSource))) {
                    wrapper << themeNode << "()\n";
                }
                wrapper.close();

                compiled = compiler.compile(tempScriptPath);
            }
        }
    }

    bool loadedValidEngine = false;
    if (compiled) {
        *es_script::Compiler::output() = es_script::Compiler::Output{};
        const es_script::Compiler::Output output = compiler.execute();

        if (output.engine != nullptr) {
            configure(output.applicationSettings);
            *engine = output.engine;
            *vehicle = output.vehicle;
            *transmission = output.transmission;
            loadedValidEngine = true;
        }
        else {
            if (output.vehicle != nullptr) {
                delete output.vehicle;
            }
            if (output.transmission != nullptr) {
                delete output.transmission;
            }
        }
    }

    compiler.destroy();

    if (!tempScriptPath.empty()) {
        std::filesystem::remove(tempScriptPath, ec);
    }

    return loadedValidEngine;
#else
    return false;
#endif /* ATG_ENGINE_SIM_PIRANHA_ENABLED */
}

void EngineSimApplication::loadScript() {
    Engine *engine = nullptr;
    Vehicle *vehicle = nullptr;
    Transmission *transmission = nullptr;

    if (!compileConfiguredScript(m_selectedEnginePath, m_selectedThemePath, &engine, &vehicle, &transmission)) {
        engine = nullptr;
        vehicle = nullptr;
        transmission = nullptr;
    }

    if (vehicle == nullptr) {
        Vehicle::Parameters vehParams;
        vehParams.mass = units::mass(1597, units::kg);
        vehParams.diffRatio = 3.42;
        vehParams.tireRadius = units::distance(10, units::inch);
        vehParams.dragCoefficient = 0.25;
        vehParams.crossSectionArea = units::distance(6.0, units::foot) * units::distance(6.0, units::foot);
        vehParams.rollingResistance = 2000.0;
        vehicle = new Vehicle;
        vehicle->initialize(vehParams);
    }

    if (transmission == nullptr) {
        const double gearRatios[] = { 2.97, 2.07, 1.43, 1.00, 0.84, 0.56 };
        Transmission::Parameters tParams;
        tParams.GearCount = 6;
        tParams.GearRatios = gearRatios;
        tParams.MaxClutchTorque = units::torque(1000.0, units::ft_lb);
        transmission = new Transmission;
        transmission->initialize(tParams);
    }

    loadEngine(engine, vehicle, transmission);
    refreshUserInterface();
}

void EngineSimApplication::processEngineInput() {
    if (m_iceEngine == nullptr) {
        return;
    }

    if (m_controllerSubsystemActive) {
        SDL_GameControllerUpdate();
        SDL_JoystickUpdate();

        if (m_controller != nullptr && !SDL_GameControllerGetAttached(m_controller)) {
            closeController();
        }
        if (m_joystick != nullptr && !SDL_JoystickGetAttached(m_joystick)) {
            closeController();
        }

        if (m_controller == nullptr && m_joystick == nullptr) {
            openControllerIfAvailable();
        }
    }

    const float dt = m_engine.GetFrameLength();
    const bool fineControlMode = m_engine.IsKeyDown(ysKey::Code::Space);

    double speed = 1.0;
    if (m_engine.IsKeyDown(ysKey::Code::N1)) {
        speed = 1 / 10.0;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::N2)) {
        speed = 1 / 100.0;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::N3)) {
        speed = 1 / 200.0;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::N4)) {
        speed = 1 / 500.0;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::N5)) {
        speed = 1 / 1000.0;
    }
    m_simulationSpeed = speed;

    if (m_engine.IsKeyDown(ysKey::Code::F1)) {
        m_displayAngle += dt * 1.0f;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::F2)) {
        m_displayAngle -= dt * 1.0f;
    }
    else if (m_engine.ProcessKeyDown(ysKey::Code::F3)) {
        m_displayAngle = 0.0f;
    }

    const int mouseWheel = m_engine.GetMouseWheel();
    const int mouseWheelDelta = mouseWheel - m_lastMouseWheel;
    m_lastMouseWheel = mouseWheel;

    bool fineControlInUse = false;
    if (m_engine.IsKeyDown(ysKey::Code::Z)) {
        const double rate = fineControlMode
            ? 0.001
            : 0.01;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.volume = clamp(audioParams.volume + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[Z] - Set volume to " + std::to_string(audioParams.volume));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::X)) {
        const double rate = fineControlMode
            ? 0.001
            : 0.01;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.convolution = clamp(audioParams.convolution + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[X] - Set convolution level to " + std::to_string(audioParams.convolution));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::C)) {
        const double rate = fineControlMode
            ? 0.00001
            : 0.001;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.dF_F_mix = clamp(audioParams.dF_F_mix + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[C] - Set high freq. gain to " + std::to_string(audioParams.dF_F_mix));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::V)) {
        const double rate = fineControlMode
            ? 0.001
            : 0.01;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.airNoise = clamp(audioParams.airNoise + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[V] - Set low freq. noise to " + std::to_string(audioParams.airNoise));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::B)) {
        const double rate = fineControlMode
            ? 0.001
            : 0.01;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.inputSampleNoise = clamp(audioParams.inputSampleNoise + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[B] - Set high freq. noise to " + std::to_string(audioParams.inputSampleNoise));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::N)) {
        const double rate = fineControlMode
            ? 10.0
            : 100.0;

        const double newSimulationFrequency = clamp(
            m_simulator->getSimulationFrequency() + mouseWheelDelta * rate * dt,
            400.0, 400000.0);

        m_simulator->setSimulationFrequency(newSimulationFrequency);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[N] - Set simulation freq to " + std::to_string(m_simulator->getSimulationFrequency()));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::K)) {
        const double rate = fineControlMode
            ? 0.001
            : 0.01;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.forcedInductionVolume = clamp(audioParams.forcedInductionVolume + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[K] - Set forced induction vol to " + std::to_string(audioParams.forcedInductionVolume));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::J)) {
        const double rate = fineControlMode
            ? 0.001
            : 0.01;

        Synthesizer::AudioParameters audioParams = m_simulator->synthesizer().getAudioParameters();
        audioParams.superchargerHighFreqVolume =
            clamp(audioParams.superchargerHighFreqVolume + mouseWheelDelta * rate * dt);

        m_simulator->synthesizer().setAudioParameters(audioParams);
        fineControlInUse = true;

        m_infoCluster->setLogMessage("[J] - Set SC high-freq whine to " + std::to_string(audioParams.superchargerHighFreqVolume));
    }
    else if (m_engine.IsKeyDown(ysKey::Code::G) && m_simulator->m_dyno.m_hold) {
        if (mouseWheelDelta > 0) {
            m_dynoSpeed += m_iceEngine->getDynoHoldStep();
        }
        else if (mouseWheelDelta < 0) {
            m_dynoSpeed -= m_iceEngine->getDynoHoldStep();
        }

        m_dynoSpeed = clamp(m_dynoSpeed, m_iceEngine->getDynoMinSpeed(), m_iceEngine->getDynoMaxSpeed());

        m_infoCluster->setLogMessage("[G] - Set dyno speed to " + std::to_string(units::toRpm(m_dynoSpeed)));
        fineControlInUse = true;
    }

    const double prevTargetThrottle = m_targetSpeedSetting;
    m_targetSpeedSetting = fineControlMode ? m_targetSpeedSetting : 0.0;
    if (m_engine.IsKeyDown(ysKey::Code::Q)) {
        m_targetSpeedSetting = 0.01;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::W)) {
        m_targetSpeedSetting = 0.1;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::E)) {
        m_targetSpeedSetting = 0.2;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::R)) {
        m_targetSpeedSetting = 1.0;
    }
    else if (fineControlMode && !fineControlInUse) {
        m_targetSpeedSetting = clamp(m_targetSpeedSetting + mouseWheelDelta * 0.0001);
    }

    m_targetBrakePressure = 0.0;

    if (m_engine.ProcessKeyDown(ysKey::Code::M)) {
        const int currentLayer = getViewParameters().Layer0;
        if (currentLayer + 1 < m_iceEngine->getMaxDepth()) {
            setViewLayer(currentLayer + 1);
        }

        m_infoCluster->setLogMessage("[M] - Set render layer to " + std::to_string(getViewParameters().Layer0));
    }

    if (m_engine.ProcessKeyDown(ysKey::Code::OEM_Comma)) {
        if (getViewParameters().Layer0 - 1 >= 0)
            setViewLayer(getViewParameters().Layer0 - 1);

        m_infoCluster->setLogMessage("[,] - Set render layer to " + std::to_string(getViewParameters().Layer0));
    }

    if (m_engine.ProcessKeyDown(ysKey::Code::D)) {
        m_simulator->m_dyno.m_enabled = !m_simulator->m_dyno.m_enabled;

        const std::string msg = m_simulator->m_dyno.m_enabled
            ? "DYNOMOMETER ENABLED"
            : "DYNOMOMETER DISABLED";
        m_infoCluster->setLogMessage(msg);
    }

    if (m_engine.ProcessKeyDown(ysKey::Code::H)) {
        m_simulator->m_dyno.m_hold = !m_simulator->m_dyno.m_hold;

        const std::string msg = m_simulator->m_dyno.m_hold
            ? m_simulator->m_dyno.m_enabled ? "HOLD ENABLED" : "HOLD ON STANDBY [ENABLE DYNO. FOR HOLD]"
            : "HOLD DISABLED";
        m_infoCluster->setLogMessage(msg);
    }

    const bool prevStarterEnabled = m_simulator->m_starterMotor.m_enabled;
    bool starterPressed = m_engine.IsKeyDown(ysKey::Code::S);

    if (m_engine.ProcessKeyDown(ysKey::Code::A)) {
        m_simulator->getEngine()->getIgnitionModule()->m_enabled =
            !m_simulator->getEngine()->getIgnitionModule()->m_enabled;

        const std::string msg = m_simulator->getEngine()->getIgnitionModule()->m_enabled
            ? "IGNITION ENABLED"
            : "IGNITION DISABLED";
        m_infoCluster->setLogMessage(msg);
    }

    if (m_engine.ProcessKeyDown(ysKey::Code::Up)) {
        shiftGear(1);
    }
    else if (m_engine.ProcessKeyDown(ysKey::Code::Down)) {
        shiftGear(-1);
    }

    if (m_engine.IsKeyDown(ysKey::Code::T)) {
        m_targetClutchPressure -= 0.2 * dt;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::U)) {
        m_targetClutchPressure += 0.2 * dt;
    }
    else if (m_engine.IsKeyDown(ysKey::Code::Shift)) {
        m_targetClutchPressure = 0.0;
        m_infoCluster->setLogMessage("CLUTCH DEPRESSED");
    }
    else if (!m_engine.IsKeyDown(ysKey::Code::Y)) {
        m_targetClutchPressure = 1.0;
    }

    // Analog controller & face button inputs (throttle, brake, clutch, shifting, starter, dyno, ignition)
    if (m_controller != nullptr) {
        const double throttleAxis = normalizeControllerTrigger(
            SDL_GameControllerGetAxis(m_controller, SDL_CONTROLLER_AXIS_TRIGGERRIGHT));
        const double brakeAxis = normalizeControllerTrigger(
            SDL_GameControllerGetAxis(m_controller, SDL_CONTROLLER_AXIS_TRIGGERLEFT));
        const double clutchAxis = std::abs(normalizeControllerAxis(
            SDL_GameControllerGetAxis(m_controller, SDL_CONTROLLER_AXIS_LEFTY),
            ControllerStickDeadzone));
        const double shiftAxis = normalizeControllerAxis(
            SDL_GameControllerGetAxis(m_controller, SDL_CONTROLLER_AXIS_RIGHTY),
            ControllerStickDeadzone);

        if (throttleAxis > 0.0) {
            m_targetSpeedSetting = std::max(m_targetSpeedSetting, throttleAxis);
        }

        if (brakeAxis > 0.0) {
            m_targetBrakePressure = std::max(m_targetBrakePressure, brakeAxis);
        }

        if (clutchAxis > 0.0) {
            const double controllerClutchPressure = 1.0 - clutchAxis;
            m_targetClutchPressure = std::min(m_targetClutchPressure, controllerClutchPressure);
        }

        if (shiftAxis <= -AnalogShiftEngageThreshold && m_analogShiftState != 1) {
            shiftGear(1);
            m_analogShiftState = 1;
        }
        else if (shiftAxis >= AnalogShiftEngageThreshold && m_analogShiftState != -1) {
            shiftGear(-1);
            m_analogShiftState = -1;
        }
        else if (std::abs(shiftAxis) < AnalogShiftReleaseThreshold) {
            m_analogShiftState = 0;
        }

        const bool controllerRightBumper =
            SDL_GameControllerGetButton(m_controller, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER) != 0;
        const bool controllerLeftBumper =
            SDL_GameControllerGetButton(m_controller, SDL_CONTROLLER_BUTTON_LEFTSHOULDER) != 0;

        if (controllerRightBumper && !m_prevControllerRightBumper) {
            shiftGear(1);
        }
        else if (controllerLeftBumper && !m_prevControllerLeftBumper) {
            shiftGear(-1);
        }

        m_prevControllerRightBumper = controllerRightBumper;
        m_prevControllerLeftBumper = controllerLeftBumper;

        // Face buttons: A = Starter (hold), Y = Dyno toggle, X = Ignition toggle, B = Dyno hold toggle
        if (SDL_GameControllerGetButton(m_controller, SDL_CONTROLLER_BUTTON_A) != 0) {
            starterPressed = true;
        }

        const bool dynoBtn =
            SDL_GameControllerGetButton(m_controller, SDL_CONTROLLER_BUTTON_Y) != 0;
        if (dynoBtn && !m_prevControllerDynoButton) {
            m_simulator->m_dyno.m_enabled = !m_simulator->m_dyno.m_enabled;
            m_infoCluster->setLogMessage(
                m_simulator->m_dyno.m_enabled ? "DYNOMOMETER ENABLED" : "DYNOMOMETER DISABLED");
        }
        m_prevControllerDynoButton = dynoBtn;

        const bool ignitionBtn =
            SDL_GameControllerGetButton(m_controller, SDL_CONTROLLER_BUTTON_X) != 0;
        if (ignitionBtn && !m_prevControllerIgnitionButton && m_simulator->getEngine() != nullptr) {
            auto *im = m_simulator->getEngine()->getIgnitionModule();
            im->m_enabled = !im->m_enabled;
            m_infoCluster->setLogMessage(im->m_enabled ? "IGNITION ENABLED" : "IGNITION DISABLED");
        }
        m_prevControllerIgnitionButton = ignitionBtn;

        const bool holdBtn =
            SDL_GameControllerGetButton(m_controller, SDL_CONTROLLER_BUTTON_B) != 0;
        if (holdBtn && !m_prevControllerHoldButton) {
            m_simulator->m_dyno.m_hold = !m_simulator->m_dyno.m_hold;
            const std::string msg = m_simulator->m_dyno.m_hold
                ? (m_simulator->m_dyno.m_enabled ? "HOLD ENABLED" : "HOLD ON STANDBY [ENABLE DYNO. FOR HOLD]")
                : "HOLD DISABLED";
            m_infoCluster->setLogMessage(msg);
        }
        m_prevControllerHoldButton = holdBtn;
    }
    else if (m_joystick != nullptr) {
        const int numAxes = SDL_JoystickNumAxes(m_joystick);
        const double throttleAxis = (numAxes > 2)
            ? normalizeUnipolarJoystickAxis(SDL_JoystickGetAxis(m_joystick, 2))
            : 0.0;
        const double brakeAxis = (numAxes > 3)
            ? normalizeUnipolarJoystickAxis(SDL_JoystickGetAxis(m_joystick, 3))
            : 0.0;
        const double clutchAxis = (numAxes > 1)
            ? std::abs(normalizeControllerAxis(SDL_JoystickGetAxis(m_joystick, 1), ControllerStickDeadzone))
            : 0.0;
        const double shiftAxis = (numAxes > 4)
            ? normalizeControllerAxis(SDL_JoystickGetAxis(m_joystick, 4), ControllerStickDeadzone)
            : ((numAxes > 0)
                ? normalizeControllerAxis(SDL_JoystickGetAxis(m_joystick, 0), ControllerStickDeadzone)
                : 0.0);

        if (throttleAxis > 0.0) {
            m_targetSpeedSetting = std::max(m_targetSpeedSetting, throttleAxis);
        }

        if (brakeAxis > 0.0) {
            m_targetBrakePressure = std::max(m_targetBrakePressure, brakeAxis);
        }

        if (clutchAxis > 0.0) {
            m_targetClutchPressure = std::min(m_targetClutchPressure, 1.0 - clutchAxis);
        }

        if (shiftAxis <= -AnalogShiftEngageThreshold && m_analogShiftState != 1) {
            shiftGear(1);
            m_analogShiftState = 1;
        }
        else if (shiftAxis >= AnalogShiftEngageThreshold && m_analogShiftState != -1) {
            shiftGear(-1);
            m_analogShiftState = -1;
        }
        else if (std::abs(shiftAxis) < AnalogShiftReleaseThreshold) {
            m_analogShiftState = 0;
        }

        const int numButtons = SDL_JoystickNumButtons(m_joystick);
        const bool rightBtn = (numButtons > 5) && (SDL_JoystickGetButton(m_joystick, 5) != 0);
        const bool leftBtn = (numButtons > 4) && (SDL_JoystickGetButton(m_joystick, 4) != 0);

        if (rightBtn && !m_prevControllerRightBumper) {
            shiftGear(1);
        }
        else if (leftBtn && !m_prevControllerLeftBumper) {
            shiftGear(-1);
        }

        m_prevControllerRightBumper = rightBtn;
        m_prevControllerLeftBumper = leftBtn;

        if (numButtons > 0 && SDL_JoystickGetButton(m_joystick, 0) != 0) {
            starterPressed = true;
        }

        const bool dynoBtn = (numButtons > 3) && (SDL_JoystickGetButton(m_joystick, 3) != 0);
        if (dynoBtn && !m_prevControllerDynoButton) {
            m_simulator->m_dyno.m_enabled = !m_simulator->m_dyno.m_enabled;
            m_infoCluster->setLogMessage(
                m_simulator->m_dyno.m_enabled ? "DYNOMOMETER ENABLED" : "DYNOMOMETER DISABLED");
        }
        m_prevControllerDynoButton = dynoBtn;

        const bool ignitionBtn = (numButtons > 2) && (SDL_JoystickGetButton(m_joystick, 2) != 0);
        if (ignitionBtn && !m_prevControllerIgnitionButton && m_simulator->getEngine() != nullptr) {
            auto *im = m_simulator->getEngine()->getIgnitionModule();
            im->m_enabled = !im->m_enabled;
            m_infoCluster->setLogMessage(im->m_enabled ? "IGNITION ENABLED" : "IGNITION DISABLED");
        }
        m_prevControllerIgnitionButton = ignitionBtn;

        const bool holdBtn = (numButtons > 1) && (SDL_JoystickGetButton(m_joystick, 1) != 0);
        if (holdBtn && !m_prevControllerHoldButton) {
            m_simulator->m_dyno.m_hold = !m_simulator->m_dyno.m_hold;
            const std::string msg = m_simulator->m_dyno.m_hold
                ? (m_simulator->m_dyno.m_enabled ? "HOLD ENABLED" : "HOLD ON STANDBY [ENABLE DYNO. FOR HOLD]")
                : "HOLD DISABLED";
            m_infoCluster->setLogMessage(msg);
        }
        m_prevControllerHoldButton = holdBtn;
    }

    m_simulator->m_starterMotor.m_enabled = starterPressed;
    if (prevStarterEnabled != m_simulator->m_starterMotor.m_enabled) {
        m_infoCluster->setLogMessage(
            m_simulator->m_starterMotor.m_enabled ? "STARTER ENABLED" : "STARTER DISABLED");
    }

    if (std::abs(prevTargetThrottle - m_targetSpeedSetting) > 0.005) {
        m_infoCluster->setLogMessage("Speed control set to " + std::to_string(m_targetSpeedSetting));
    }

    m_speedSetting = m_targetSpeedSetting * 0.5 + 0.5 * m_speedSetting;
    m_iceEngine->setSpeedControl(m_speedSetting);

    m_targetBrakePressure = clamp(m_targetBrakePressure);
    m_brakePressure = m_targetBrakePressure * 0.5 + 0.5 * m_brakePressure;
    if (m_vehicle != nullptr) {
        m_vehicle->setBrakePressure(m_brakePressure);
    }

    m_targetClutchPressure = clamp(m_targetClutchPressure);

    double clutchRC = 0.001;
    if (m_engine.IsKeyDown(ysKey::Code::Space)) {
        clutchRC = 1.0;
    }

    const double clutch_s = dt / (dt + clutchRC);
    m_clutchPressure = m_clutchPressure * (1 - clutch_s) + m_targetClutchPressure * clutch_s;
    m_simulator->getTransmission()->setClutchPressure(m_clutchPressure);
}

void EngineSimApplication::renderScene() {
    getShaders()->ResetBaseColor();
    getShaders()->SetObjectTransform(ysMath::LoadIdentity());

    m_textRenderer.SetColor(ysColor::linearToSrgb(m_foreground));
    m_shaders.SetClearColor(ysColor::linearToSrgb(m_shadow));

    const int screenWidth = m_engine.GetGameWindow()->GetGameWidth();
    const int screenHeight = m_engine.GetGameWindow()->GetGameHeight();
    if (screenWidth <= 0 || screenHeight <= 0) {
        return;
    }
    const float aspectRatio = screenWidth / (float)screenHeight;

    const Point cameraPos = m_engineView->getCameraPosition();
    m_shaders.m_cameraPosition = ysMath::LoadVector(cameraPos.x, cameraPos.y);

    m_shaders.CalculateUiCamera(screenWidth, screenHeight);

    if (m_screen == 0) {
        Bounds windowBounds((float)screenWidth, (float)screenHeight, { 0, (float)screenHeight });
        Grid grid;
        grid.v_cells = 2;
        grid.h_cells = 3;
        Grid grid3x3;
        grid3x3.v_cells = 3;
        grid3x3.h_cells = 3;
        m_engineView->setDrawFrame(true);
        m_engineView->setBounds(grid.get(windowBounds, 1, 0, 1, 1));
        m_engineView->setLocalPosition({ 0, 0 });

        m_rightGaugeCluster->m_bounds = grid.get(windowBounds, 2, 0, 1, 2);
        m_oscCluster->m_bounds = grid.get(windowBounds, 1, 1);
        m_performanceCluster->m_bounds = grid3x3.get(windowBounds, 0, 1);
        m_loadSimulationCluster->m_bounds = grid3x3.get(windowBounds, 0, 2);

        Grid grid1x3;
        grid1x3.v_cells = 3;
        grid1x3.h_cells = 1;
        m_mixerCluster->m_bounds = grid1x3.get(grid3x3.get(windowBounds, 0, 0), 0, 2);
        m_infoCluster->m_bounds = grid1x3.get(grid3x3.get(windowBounds, 0, 0), 0, 0, 1, 2);

        m_engineView->setVisible(true);
        m_rightGaugeCluster->setVisible(true);
        m_oscCluster->setVisible(true);
        m_performanceCluster->setVisible(true);
        m_loadSimulationCluster->setVisible(true);
        m_mixerCluster->setVisible(true);
        m_infoCluster->setVisible(true);

        m_oscCluster->activate();
    }
    else if (m_screen == 1) {
        Bounds windowBounds((float)screenWidth, (float)screenHeight, { 0, (float)screenHeight });
        m_engineView->setDrawFrame(false);
        m_engineView->setBounds(windowBounds);
        m_engineView->setLocalPosition({ 0, 0 });
        m_engineView->activate();

        m_engineView->setVisible(true);
        m_rightGaugeCluster->setVisible(false);
        m_oscCluster->setVisible(false);
        m_performanceCluster->setVisible(false);
        m_loadSimulationCluster->setVisible(false);
        m_mixerCluster->setVisible(false);
        m_infoCluster->setVisible(false);
    }
    else if (m_screen == 2) {
        Bounds windowBounds((float)screenWidth, (float)screenHeight, { 0, (float)screenHeight });
        Grid grid;
        grid.v_cells = 1;
        grid.h_cells = 3;
        m_engineView->setDrawFrame(true);
        m_engineView->setBounds(grid.get(windowBounds, 0, 0, 2, 1));
        m_engineView->setLocalPosition({ 0, 0 });
        m_engineView->activate();

        m_rightGaugeCluster->m_bounds = grid.get(windowBounds, 2, 0, 1, 1);

        m_engineView->setVisible(true);
        m_rightGaugeCluster->setVisible(true);
        m_oscCluster->setVisible(false);
        m_performanceCluster->setVisible(false);
        m_loadSimulationCluster->setVisible(false);
        m_mixerCluster->setVisible(false);
        m_infoCluster->setVisible(false);
    }

    if (m_engineView->m_bounds.width() <= 0.0f || m_engineView->m_bounds.height() <= 0.0f) {
        return;
    }

    const float cameraAspectRatio =
        m_engineView->m_bounds.width() / m_engineView->m_bounds.height();
    m_engine.GetDevice()->ResizeRenderTarget(
        m_mainRenderTarget,
        m_engineView->m_bounds.width(),
        m_engineView->m_bounds.height(),
        m_engineView->m_bounds.width(),
        m_engineView->m_bounds.height()
    );
    m_engine.GetDevice()->RepositionRenderTarget(
        m_mainRenderTarget,
        m_engineView->m_bounds.getPosition(Bounds::tl).x,
        screenHeight - m_engineView->m_bounds.getPosition(Bounds::tl).y
    );
    m_shaders.CalculateCamera(
        cameraAspectRatio * m_displayHeight / m_engineView->m_zoom,
        m_displayHeight / m_engineView->m_zoom,
        m_engineView->m_bounds,
        m_screenWidth,
        m_screenHeight,
        m_displayAngle);

    m_geometryGenerator.reset();

    render();

    m_engine.GetDevice()->EditBufferDataRange(
        m_geometryVertexBuffer,
        (char *)m_geometryGenerator.getVertexData(),
        sizeof(dbasic::Vertex) * m_geometryGenerator.getCurrentVertexCount(),
        0);

    m_engine.GetDevice()->EditBufferDataRange(
        m_geometryIndexBuffer,
        (char *)m_geometryGenerator.getIndexData(),
        sizeof(unsigned short) * m_geometryGenerator.getCurrentIndexCount(),
        0);
}

void EngineSimApplication::refreshUserInterface() {
    m_uiManager.destroy();
    m_uiManager.initialize(this);

    m_engineView = m_uiManager.getRoot()->addElement<EngineView>();
    m_rightGaugeCluster = m_uiManager.getRoot()->addElement<RightGaugeCluster>();
    m_oscCluster = m_uiManager.getRoot()->addElement<OscilloscopeCluster>();
    m_performanceCluster = m_uiManager.getRoot()->addElement<PerformanceCluster>();
    m_loadSimulationCluster = m_uiManager.getRoot()->addElement<LoadSimulationCluster>();
    m_mixerCluster = m_uiManager.getRoot()->addElement<MixerCluster>();
    m_infoCluster = m_uiManager.getRoot()->addElement<InfoCluster>();

    m_infoCluster->setEngine(m_iceEngine);
    m_rightGaugeCluster->m_simulator = m_simulator;
    m_rightGaugeCluster->setEngine(m_iceEngine);
    m_oscCluster->setSimulator(m_simulator);
    if (m_iceEngine != nullptr) {
        m_oscCluster->setDynoMaxRange(units::toRpm(m_iceEngine->getRedline()));
    }
    m_performanceCluster->setSimulator(m_simulator);
    m_loadSimulationCluster->setSimulator(m_simulator);
    m_mixerCluster->setSimulator(m_simulator);
}

void EngineSimApplication::startRecording() {
    m_recording = true;

#ifdef ATG_ENGINE_SIM_VIDEO_CAPTURE
    atg_dtv::Encoder::VideoSettings settings{};

    // Output filename
    settings.fname = "../workspace/video_capture/engine_sim_video_capture.mp4";
    settings.inputWidth = m_engine.GetScreenWidth();
    settings.inputHeight = m_engine.GetScreenHeight();
    settings.width = settings.inputWidth;
    settings.height = settings.inputHeight;
    settings.hardwareEncoding = true;
    settings.inputAlpha = true;
    settings.bitRate = 40000000;

    m_encoder.run(settings, 2);
#endif /* ATG_ENGINE_SIM_VIDEO_CAPTURE */
}

void EngineSimApplication::updateScreenSizeStability() {
    m_screenResolution[m_screenResolutionIndex][0] = m_engine.GetScreenWidth();
    m_screenResolution[m_screenResolutionIndex][1] = m_engine.GetScreenHeight();

    m_screenResolutionIndex = (m_screenResolutionIndex + 1) % ScreenResolutionHistoryLength;
}

bool EngineSimApplication::readyToRecord() {
    const int w = m_screenResolution[0][0];
    const int h = m_screenResolution[0][1];

    if (w <= 0 && h <= 0) return false;
    if ((w % 2) != 0 || (h % 2) != 0) return false;

    for (int i = 1; i < ScreenResolutionHistoryLength; ++i) {
        if (m_screenResolution[i][0] != w) return false;
        if (m_screenResolution[i][1] != h) return false;
    }

    return true;
}

void EngineSimApplication::stopRecording() {
    m_recording = false;

#ifdef ATG_ENGINE_SIM_VIDEO_CAPTURE
    m_encoder.commit();
    m_encoder.stop();
#endif /* ATG_ENGINE_SIM_VIDEO_CAPTURE */
}

void EngineSimApplication::recordFrame() {
#ifdef ATG_ENGINE_SIM_VIDEO_CAPTURE
    atg_dtv::Frame *frame = m_encoder.newFrame(false);
    if (frame != nullptr && m_encoder.getError() == atg_dtv::Encoder::Error::None) {
        m_engine.GetDevice()->ReadRenderTarget(m_engine.GetScreenRenderTarget(), frame->m_rgb);
    }

    m_encoder.submitFrame();
#endif /* ATG_ENGINE_SIM_VIDEO_CAPTURE */
}
