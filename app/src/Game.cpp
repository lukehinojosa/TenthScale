#include "Game.h"

#include <utility>

#include "flight/BuildScene.h"
#include "flight/DesignFile.h"
#include "flight/FlightScene.h"
#include "menu/MainMenuScene.h"
#include "shared/SceneNames.h"
#include "solar/PlanetsScene.h"

/*
// Author(s): Luke Hinojosa
// Purpose: Sets up the game with its window settings
// Luke Hinojosa: all of it
*/
Game::Game(engine::GameConfig config) : engine::Game(std::move(config))
{
}

/*
// Author(s): Luke Hinojosa, Calvin Williams
// Purpose: Adds every scene and starts on the main menu
// Luke Hinojosa: the rest
// Calvin Williams: passed the solar system to the planet sandbox
*/
void Game::onInit()
{
    tenth::initRocketStorage();
    mDesign = tenth::defaultRocket(mCatalog);
    engine::SceneManager& scenes = getScenes();
    scenes.add<tenth::MainMenuScene>(tenth::scenes::MENU);
    scenes.add<tenth::BuildScene>(tenth::scenes::BUILD, mCatalog, mDesign, mSolarSystem);
    scenes.add<tenth::FlightScene>(tenth::scenes::FLIGHT, mDesign, mSolarSystem);
    scenes.add<tenth::PlanetsScene>(tenth::scenes::PLANETS, mSolarSystem);
    scenes.switchTo(tenth::scenes::MENU);
}

/*
// Author(s): Luke Hinojosa
// Purpose: Steps back to the menu on Escape, or quits from the menu
// Luke Hinojosa: all of it
*/
void Game::onUpdate(double /*frameDt*/, double /*alpha*/)
{
#ifndef __EMSCRIPTEN__
    // Escape steps back to the menu, and from the menu it quits
    engine::SceneManager& scenes = getScenes();
    if (IsKeyPressed(KEY_ESCAPE) && !scenes.isTransitioning())
    {
        const engine::Scene* pCurrent = scenes.getCurrent();
        if (pCurrent == nullptr || pCurrent->getName() == tenth::scenes::MENU)
        {
            requestQuit();
        }
        else
        {
            scenes.switchTo(tenth::scenes::MENU, engine::SceneTransition::fade(0.6f));
        }
    }
#endif
}
