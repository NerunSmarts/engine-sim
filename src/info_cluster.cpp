#include "../include/info_cluster.h"

#include "../include/engine_sim_application.h"

#include <algorithm>
#include <sstream>
#include <iomanip>

InfoCluster::InfoCluster() {
    m_engine = nullptr;
    m_loadEngineButton = nullptr;
    m_reloadButton = nullptr;
    m_loadThemeButton = nullptr;
    m_exitButton = nullptr;
    m_logMessage = "Started";
}

InfoCluster::~InfoCluster() {
    /* void */
}

void InfoCluster::initialize(EngineSimApplication *app) {
    UiElement::initialize(app);

    m_loadEngineButton = addElement<UiButton>(this);
    m_loadEngineButton->m_text = "LOAD ENGINE";

    m_reloadButton = addElement<UiButton>(this);
    m_reloadButton->m_text = "RELOAD";

    m_loadThemeButton = addElement<UiButton>(this);
    m_loadThemeButton->m_text = "LOAD THEME";

    m_exitButton = addElement<UiButton>(this);
    m_exitButton->m_text = "EXIT";
}

void InfoCluster::destroy() {
    UiElement::destroy();
}

void InfoCluster::update(float dt) {
    Grid grid;
    grid.h_cells = 6;
    grid.v_cells = 4;

    const Bounds titleBounds = grid.get(m_bounds, 1, 0, 5, 2);
    const Bounds buttonBarBounds = titleBounds.verticalSplit(0.0f, 0.27f).inset(4.0f);

    Grid buttonGrid;
    buttonGrid.h_cells = 4;
    buttonGrid.v_cells = 1;

    const float buttonFontSize = std::clamp(buttonBarBounds.height() * 0.48f, 10.0f, 16.0f);
    UiButton *buttons[] = {
        m_loadEngineButton,
        m_reloadButton,
        m_loadThemeButton,
        m_exitButton
    };

    for (int i = 0; i < 4; ++i) {
        if (buttons[i] != nullptr) {
            buttons[i]->m_bounds = buttonGrid.get(buttonBarBounds, i, 0).inset(3.0f);
            buttons[i]->m_fontSize = buttonFontSize;
        }
    }

    UiElement::update(dt);
}

void InfoCluster::signal(UiElement *element, Event event) {
    if (event != Event::Clicked || m_app == nullptr) {
        return;
    }

    if (element == m_loadEngineButton) {
        m_app->requestLoadEngine();
    }
    else if (element == m_reloadButton) {
        m_app->requestReload();
    }
    else if (element == m_loadThemeButton) {
        m_app->requestLoadTheme();
    }
    else if (element == m_exitButton) {
        m_app->requestExit();
    }
}

void InfoCluster::render() {
    Grid grid;
    grid.h_cells = 6;
    grid.v_cells = 4;

    const Bounds logoBounds = grid.get(m_bounds, 0, 0, 1, 2);
    drawFrame(logoBounds, 1.0f, m_app->getForegroundColor(), m_app->getBackgroundColor());

    drawModel(
        m_app->getAssetManager()->GetModelAsset("Logo"),
        m_app->getForegroundColor(),
        logoBounds.getPosition(Bounds::center),
        Point(logoBounds.height(), logoBounds.height()) * 0.75f);

    const Bounds titleBounds = grid.get(m_bounds, 1, 0, 5, 2);
    drawFrame(titleBounds, 1.0f, m_app->getForegroundColor(), m_app->getBackgroundColor());

    const Bounds headerBounds = titleBounds.verticalSplit(0.27f, 1.0f);
    Grid titleSplit;
    titleSplit.h_cells = 1;
    titleSplit.v_cells = 3;
    drawAlignedText(
        "ENGINE SIMULATOR",
        titleSplit.get(headerBounds, 0, 0).inset(6.0f),
        26.0f,
        Bounds::lm,
        Bounds::lm);
    drawAlignedText(
        "YOUTUBE/ANGETHEGREAT",
        titleSplit.get(headerBounds, 0, 1).inset(6.0f).move({ 0.0f, 3.0f }),
        18.0f,
        Bounds::tl,
        Bounds::tl);
    drawAlignedText(
        "BUILD: v" + EngineSimApplication::getBuildVersion() + " // " __DATE__,
        titleSplit.get(headerBounds, 0, 2).inset(6.0f).move({ 0.0f, 6.0f }),
        13.0f,
        Bounds::tl,
        Bounds::tl);

    const Bounds engineInfoBounds = grid.get(m_bounds, 0, 2, 6, 1);
    drawFrame(engineInfoBounds, 1.0f, m_app->getForegroundColor(), m_app->getBackgroundColor());

    std::stringstream ss;
    if (m_engine != nullptr) {
        ss << std::fixed;

        if (m_engine->getDisplacement() < units::volume(1.0, units::L)) {
            ss << std::setprecision(0) << units::convert(m_engine->getDisplacement(), units::cc) << " cc -- ";
        }
        else {
            ss << std::setprecision(1) << units::convert(m_engine->getDisplacement(), units::L) << " L -- ";
        }

        ss << std::setprecision(0) << units::convert(m_engine->getDisplacement(), units::cubic_inches) << " CI";
    }
    else {
        ss << "N/A";
    }

    const Bounds engineLabels = engineInfoBounds.inset(10.0f);
    const std::string engineName = (m_engine != nullptr) ? m_engine->getName() : "<NO ENGINE>";
    const std::string displacement = ss.str();
    const float nameWidth = m_app->getTextRenderer()->CalculateWidth(engineName, 24.0f);
    const float displacementWidth = m_app->getTextRenderer()->CalculateWidth(displacement, 24.0f);
    const float labelScale = std::clamp((engineLabels.width() - 12.0f) / (nameWidth + displacementWidth), 0.0f, 1.0f);

    drawAlignedText(engineName, engineLabels, 24.0f * labelScale, Bounds::lm, Bounds::lm);
    drawAlignedText(displacement, engineLabels, 24.0f * labelScale, Bounds::rm, Bounds::rm);

    const Bounds infoMessagesBounds = grid.get(m_bounds, 0, 3, 6, 1);
    drawFrame(infoMessagesBounds, 1.0f, m_app->getForegroundColor(), m_app->getBackgroundColor());

    drawAlignedText(
        m_logMessage,
        infoMessagesBounds.inset(10.0f),
        24.0f,
        Bounds::lm,
        Bounds::lm);

    UiElement::render();
}
