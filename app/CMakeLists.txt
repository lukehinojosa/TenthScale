# Shared: the interface between the modules, plus time warp, the map view, and the camera (both)
add_library(shared STATIC
    src/shared/SolarSystem.cpp
    src/shared/OrbitCamera.cpp
    src/shared/TouchGui.cpp
)
target_include_directories(shared PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(shared PUBLIC engine)
template_set_warnings(shared)

# Solar System: planet and moon data, orbits, and sphere-of-influence checks (Calvin)
add_library(solar STATIC
    src/solar/CircularSolarSystem.cpp
    src/solar/KeplerSolarSystem.cpp
    src/solar/PlanetsScene.cpp
)
target_link_libraries(solar PUBLIC shared cyclone)
template_set_warnings(solar)

# Rocket and Flight: rocket physics, engines, aerodynamics, landing, staging, the build screen, and the HUD (Luke)
add_library(flight STATIC
    src/flight/Rocket.cpp
    src/flight/Vehicle.cpp
    src/flight/Aerodynamics.cpp
    src/flight/PartCatalog.cpp
    src/flight/RocketDesign.cpp
    src/flight/DesignStats.cpp
    src/flight/DesignFile.cpp
    src/flight/PartDrawing.cpp
    src/flight/PartShader.cpp
    src/flight/StageSymbol.cpp
    src/flight/OrbitInfo.cpp
    src/flight/OrbitPath.cpp
    src/flight/BuildScene.cpp
    src/flight/FlightScene.cpp
    src/flight/PlanetSurface.cpp
    src/flight/SpaceSky.cpp
    src/flight/Globe.cpp
    src/flight/Forest.cpp
    src/flight/InstancedShape.cpp
    src/flight/Scatter.cpp
    src/flight/City.cpp
    src/flight/FillLight.cpp
    src/flight/BodyAxes.cpp
    src/flight/MapView.cpp
    src/flight/EngineSound.cpp
)
target_link_libraries(flight PUBLIC shared cyclone)
template_set_warnings(flight)
template_embed_shaders(flight ${CMAKE_CURRENT_SOURCE_DIR}/shaders)

# Main menu: the opening screen with a looping clip of each mode
add_library(menu STATIC
    src/menu/MainMenuScene.cpp
    src/menu/VideoLoop.cpp
)
target_link_libraries(menu PUBLIC shared pl_mpeg)
template_set_warnings(menu)
template_embed_shaders(menu ${CMAKE_CURRENT_SOURCE_DIR}/shaders)

add_executable(app
    src/main.cpp
    src/Game.cpp
)

target_link_libraries(app PRIVATE engine shared solar flight menu)
template_set_warnings(app)
if(EMSCRIPTEN)
    # Saved rockets are kept in the browser's storage
    target_link_options(app PRIVATE "-lidbfs.js")
endif()
template_add_data_dir(app ${CMAKE_CURRENT_SOURCE_DIR}/assets assets)
template_add_data_dir(app ${CMAKE_CURRENT_SOURCE_DIR}/config config)
template_make_web_page(app index)
