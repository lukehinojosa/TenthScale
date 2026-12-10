#include "flight/PlanetSurface.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <engine/ShaderUtils.h>
#include <raymath.h>
#include <rlgl.h>

#include "flight/Forest.h"
#include "flight/Globe.h"
#include "shaders/atmosphere.frag.h"
#include "shaders/nightlights.frag.h"
#include "shaders/noise.frag.h"
#include "shaders/planet.frag.h"
#include "shaders/planet.vert.h"

namespace tenth
{
    namespace
    {
        constexpr int SPHERE_RINGS = 128;
        constexpr int SPHERE_SEGMENTS = 256;
        constexpr Color FLAT = { 128, 128, 255, 255 }; // a relief map's colour for level ground
        constexpr double FOREST_REACH = 8000.0; // metres from where it's planted
        constexpr double FOREST_SLACK = 2000.0; // how far the rocket moves before the forest is planted afresh round it
        constexpr double NOISE_PERIOD = 96000.0; // metres, matching planet.frag
        constexpr double COAST_REACH = 0.36; // how far planet.frag's ragged coast can push the sea inland, and its dry ground
        constexpr double BEACH = 0.45; // where planet.frag starts the sand
        constexpr double DRY_ENOUGH = 0.1; // the wettest the water map can be under a building and still never be sea
        constexpr double DRY_FROM = 700.0;
        constexpr double DRY_TO = 1400.0;
        constexpr double DRY_WOBBLE = 300.0;
        constexpr double PAD_CLEAR = 250.0; // kept open round the pad
        constexpr double CITY_CLEAR = 2500.0; // kept free of buildings round the pad
        constexpr double TREE_CEILING = 20000.0; // above this the trees and buildings are too small to see
        constexpr int MAX_FLAMES = 4; // matching nightlights.frag
        constexpr int GLOW_UNIT = 1; // the trees and buildings use no textures of their own
        constexpr double TREES_IN_TOWN = 0.3; // the most likely a lot is to be built on where a tree still grows

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Loads the planet shader
        // Luke Hinojosa: all of it
        */
        Shader loadShader()
        {
            const std::string fragment = std::string(shaders::ATMOSPHERE_FRAG) + shaders::NIGHTLIGHTS_FRAG + shaders::NOISE_FRAG + shaders::PLANET_FRAG;
            Shader shader = engine::loadPortableShader(shaders::PLANET_VERT, fragment.c_str());
            shader.locs[SHADER_LOC_MATRIX_MVP] = GetShaderLocation(shader, "mvp");
            shader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(shader, "matModel");
            shader.locs[SHADER_LOC_MAP_ROUGHNESS] = GetShaderLocation(shader, "texture3");
            shader.locs[SHADER_LOC_MAP_OCCLUSION] = GetShaderLocation(shader, "texture4");
            shader.locs[SHADER_LOC_MAP_EMISSION] = GetShaderLocation(shader, "cityGlow");
            return shader;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Sets a vector uniform
        // Luke Hinojosa: all of it
        */
        void setVector(Shader shader, const char* name, Vector3 value)
        {
            SetShaderValue(shader, GetShaderLocation(shader, name), &value, SHADER_UNIFORM_VEC3);
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Converts to a raylib vector
        // Luke Hinojosa: all of it
        */
        Vector3 toVector(const Vec3d& v)
        {
            return { (float)v.x, (float)v.y, (float)v.z };
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Converts a colour to a vector
        // Luke Hinojosa: all of it
        */
        Vector3 toVector(Color color)
        {
            return { color.r / 255.0f, color.g / 255.0f, color.b / 255.0f };
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Loads Earth's maps, shader, trees, and city
    // Luke Hinojosa: all of it
    */
    void PlanetSurface::init(const SurfaceFrame& pad, double radius, double atmosphereHeight, Color localGround)
    {
        mPad = pad;
        mSite = pad;
        mRadius = radius;
        mAtmosphereHeight = atmosphereHeight;
        mLocalGround = localGround;
        mSphere = makeGlobeMesh(SPHERE_RINGS, SPHERE_SEGMENTS);
        mGround = makeGroundPatch(pad, radius);
        mDay = loadSurfaceMap("assets/textures/earth_daymap.jpg", localGround, false);
        Image night = loadSurfaceImage("assets/textures/earth_nightmap.jpg", BLACK);
        mCities = nightMapCities(night);
        mNight = surfaceTexture(night, false);
        mClouds = loadSurfaceMap("assets/textures/earth_clouds.jpg", BLACK, true);
        mRelief = loadSurfaceMap("assets/textures/earth_normal_map.jpg", FLAT, false);
        Image water = loadSurfaceImage("assets/textures/earth_specular_map.png", BLACK);
        mWetness = waterMapWetness(water);
        mWaterLevel = waterMapLevel(water);
        mWater = surfaceTexture(water, true);

        mSurfaceShader = loadShader();
        mSurface = LoadMaterialDefault();
        mSurface.shader = mSurfaceShader;
        mSurface.maps[MATERIAL_MAP_ALBEDO].texture = mDay;
        mSurface.maps[MATERIAL_MAP_METALNESS].texture = mNight;
        mSurface.maps[MATERIAL_MAP_NORMAL].texture = mRelief;
        mSurface.maps[MATERIAL_MAP_ROUGHNESS].texture = mClouds;
        mSurface.maps[MATERIAL_MAP_OCCLUSION].texture = mWater;
        mForest.init();
        mCity.init();
        mForestPlanted = false;
        mReady = true;
        follow(pad.origin, 0.0);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Moves the ground patch and replants nearby
    // Luke Hinojosa: all of it
    */
    void PlanetSurface::follow(const Vec3d& position, double slack)
    {
        if (!mReady)
        {
            return;
        }
        const Vec3d under = position.normalized() * mRadius;
        if ((under - mSite.origin).length() > slack)
        {
            UnloadMesh(mGround);
            mSite = SurfaceFrame::below(position, mRadius);
            mGround = makeGroundPatch(mSite, mRadius);
        }
        if (position.length() - mRadius > TREE_CEILING || (mForestPlanted && (under - mForestSite.origin).length() < FOREST_SLACK))
        {
            return;
        }

        // Trees and buildings keep inland of where planet.frag could put the sand, judging its made-up coast at its worst
        const Growable inland = [&](const Vec3d& onBody)
        {
            const double fromPad = mPad.toLocal(onBody).length();
            if (fromPad < PAD_CLEAR)
            {
                return false;
            }
            const double t = std::clamp((fromPad + DRY_WOBBLE - DRY_FROM) / (DRY_TO - DRY_FROM), 0.0, 1.0);
            const double dry = t * t * (3.0 - 2.0 * t);
            return (mWetness(onBody) + COAST_REACH) * dry < BEACH;
        };
        const Growable growable = [&](const Vec3d& onBody)
        {
            return inland(onBody) && buildingChance(mCities(onBody), onBody) < TREES_IN_TOWN;
        };
        // Buildings only need to keep out of the sea, so they come right up to the shore
        const Growable buildable = [&](const Vec3d& onBody)
        {
            return mPad.toLocal(onBody).length() > CITY_CLEAR && mWaterLevel(onBody) < DRY_ENOUGH;
        };
        mForestSite = SurfaceFrame::below(position, mRadius);
        mForest.plant(plantForest(mForestSite, mRadius, FOREST_REACH, 0.0, growable));
        mCity.plant(plantCity(mForestSite, mRadius, FOREST_REACH, 0.0, mCities, buildable), FOREST_REACH);
        mForestPlanted = true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees Earth's resources
    // Luke Hinojosa: all of it
    */
    void PlanetSurface::unload()
    {
        if (!mReady)
        {
            return;
        }
        UnloadMaterial(mSurface); // the shader and maps go with it
        UnloadMesh(mSphere);
        UnloadMesh(mGround);
        mForest.unload();
        mCity.unload();
        mReady = false;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws Earth, its ground, trees, and city
    // Luke Hinojosa: all of it
    */
    void PlanetSurface::draw(const View& view) const
    {
        if (!mReady)
        {
            return;
        }
        const Vector3 padPosition = toVector(view.axes.rotate(mPad.origin)) + view.centre;
        setVector(mSurfaceShader, "planetCentre", view.centre);
        setVector(mSurfaceShader, "sunDirection", Vector3Normalize(view.sun));
        setVector(mSurfaceShader, "cameraPosition", view.camera);
        setVector(mSurfaceShader, "padPosition", padPosition);
        setVector(mSurfaceShader, "localColor", toVector(mLocalGround));
        setVector(mSurfaceShader, "pole", toVector(view.axes.rotate({ 0.0, 1.0, 0.0 })));
        const float world[4] = { (float)mRadius, (float)mAtmosphereHeight, (float)view.cameraHeight, 0.0f };
        SetShaderValue(mSurfaceShader, GetShaderLocation(mSurfaceShader, "world"), world, SHADER_UNIFORM_VEC4);
        const float waves = (float)std::fmod(GetTime(), 3600.0); // kept small so the waves move smoothly
        SetShaderValue(mSurfaceShader, GetShaderLocation(mSurfaceShader, "time"), &waves, SHADER_UNIFORM_FLOAT);
        const auto setDetail = [&](float detail)
        {
            SetShaderValue(mSurfaceShader, GetShaderLocation(mSurfaceShader, "detail"), &detail, SHADER_UNIFORM_FLOAT);
        };

        // Light besides the Sun's, the same for the ground, trees, and buildings; the windows only light the patch
        const auto setLights = [&](Shader shader, bool windows)
        {
            setVector(shader, "fillLight", view.fill);
            const int count = std::min((int)view.flames.size(), MAX_FLAMES);
            Vector3 positions[MAX_FLAMES]{};
            Vector3 colors[MAX_FLAMES]{};
            float ranges[MAX_FLAMES]{};
            for (int i = 0; i < count; i++)
            {
                const engine::PointLight& flame = view.flames[(size_t)i];
                positions[i] = flame.position;
                colors[i] = Vector3Scale(toVector(flame.color), flame.intensity);
                ranges[i] = std::max(flame.range, 0.01f);
            }
            SetShaderValue(shader, GetShaderLocation(shader, "flameCount"), &count, SHADER_UNIFORM_INT);
            SetShaderValueV(shader, GetShaderLocation(shader, "flamePosition"), positions, SHADER_UNIFORM_VEC3, MAX_FLAMES);
            SetShaderValueV(shader, GetShaderLocation(shader, "flameColor"), colors, SHADER_UNIFORM_VEC3, MAX_FLAMES);
            SetShaderValueV(shader, GetShaderLocation(shader, "flameRange"), ranges, SHADER_UNIFORM_FLOAT, MAX_FLAMES);
            const float across = (float)(1.0 / (2.0 * mCity.glowReach()));
            setVector(shader, "glowCentre", toVector(view.axes.rotate(mForestSite.origin)) + view.centre);
            setVector(shader, "glowEast", Vector3Scale(toVector(view.axes.rotate(mForestSite.east)), across));
            setVector(shader, "glowSouth", Vector3Scale(toVector(view.axes.rotate(mForestSite.south)), across));
            const float strength = windows && mForestPlanted && mCity.count() > 0 ? 1.0f : 0.0f;
            SetShaderValue(shader, GetShaderLocation(shader, "glowStrength"), &strength, SHADER_UNIFORM_FLOAT);
        };
        mSurface.maps[MATERIAL_MAP_EMISSION].texture = mCity.glow();

        // Turns the body's axes into the scene's, scaled out to a size and moved to the body's centre
        const auto placed = [&](double scale)
        {
            const Vec3d e = view.axes.east * scale;
            const Vec3d u = view.axes.up * scale;
            const Vec3d s = view.axes.south * scale;
            return Matrix{ (float)e.x, (float)e.y, (float)e.z, view.centre.x, (float)u.x, (float)u.y, (float)u.z, view.centre.y,
                           (float)s.x, (float)s.y, (float)s.z, view.centre.z, 0.0f, 0.0f, 0.0f, 1.0f };
        };

        setDetail(0.0f);
        setLights(mSurfaceShader, false);
        if (!view.ground)
        {
            DrawMesh(mSphere, mSurface, placed(mRadius));
            return;
        }
        rlDrawRenderBatchActive();
        rlDisableDepthTest();
        DrawMesh(mSphere, mSurface, placed(mRadius));
        rlEnableDepthTest();
        // Carries a site's axes onto the scene's, with its middle where the scene sees it
        const auto placedAt = [&](const SurfaceFrame& site)
        {
            const Vector3 at = toVector(view.axes.rotate(site.origin)) + view.centre;
            return placedMatrix(view.axes.rotate(site.east), view.axes.rotate(site.up), view.axes.rotate(site.south), at);
        };

        // The noise is worked out from where on the body each point is, wrapped so floats keep up; it repeats as often
        const Vec3d& o = mSite.origin;
        setVector(mSurfaceShader, "patchOrigin", toVector(Vec3d{ std::fmod(o.x, NOISE_PERIOD), std::fmod(o.y, NOISE_PERIOD), std::fmod(o.z, NOISE_PERIOD) }));
        setVector(mSurfaceShader, "patchEast", toVector(mSite.east));
        setVector(mSurfaceShader, "patchUp", toVector(mSite.up));
        setVector(mSurfaceShader, "patchSouth", toVector(mSite.south));
        setDetail(1.0f);
        setLights(mSurfaceShader, true);
        DrawMesh(mGround, mSurface, placedAt(mSite));
        if (view.cameraHeight > TREE_CEILING || !mForestPlanted)
        {
            return;
        }
        for (const Shader shader : { mForest.shader(), mCity.shader() })
        {
            setVector(shader, "planetCentre", view.centre);
            setVector(shader, "sunDirection", Vector3Normalize(view.sun));
            setVector(shader, "cameraPosition", view.camera);
            SetShaderValue(shader, GetShaderLocation(shader, "world"), world, SHADER_UNIFORM_VEC4);
            setLights(shader, true);
            const int unit = GLOW_UNIT;
            SetShaderValue(shader, GetShaderLocation(shader, "cityGlow"), &unit, SHADER_UNIFORM_INT);
        }
        rlActiveTextureSlot(GLOW_UNIT);
        rlEnableTexture(mCity.glow().id);
        rlActiveTextureSlot(0);
        mForest.draw(placedAt(mForestSite));
        mCity.draw(placedAt(mForestSite));
        rlActiveTextureSlot(GLOW_UNIT);
        rlDisableTexture();
        rlActiveTextureSlot(0);
    }
}
