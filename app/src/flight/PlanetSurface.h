#pragma once

#include <vector>

#include <engine/Lighting.h>
#include <raylib.h>

#include "flight/City.h"
#include "flight/Forest.h"
#include "flight/SurfaceFrame.h"

namespace tenth
{
    // Earth drawn from its day, night, cloud, relief, and water maps, seen through the air between it and the eye: a
    // whole-planet sphere for seeing it from afar, and a finer patch of ground and forest that follows the rocket.
    class PlanetSurface
    {
    public:
        // What the planet needs to know about the scene each frame, all in the scene's axes
        struct View
        {
            SurfaceFrame axes; // the body's axes as the scene sees them: its centre at the origin, its x along east
            Vector3 centre;
            Vector3 camera;
            Vector3 sun;
            Vector3 fill{}; // toward the body's bright neighbour, as long as its light is strong
            std::vector<engine::PointLight> flames; // burning engines lighting the ground round them
            double cameraHeight = 0.0; // above the surface, worked out in doubles where floats would lose it
            bool ground = true; // off to draw just the whole planet, hiding what's behind it, as on the map
        };

        // Loads the maps and builds the meshes for a body of this radius with the ground patch centred on the pad.
        // Any missing map is replaced by a flat colour, so the planet still draws.
        void init(const SurfaceFrame& pad, double radius, double atmosphereHeight, Color localGround);
        void unload();

        // Moves the ground patch under position, given in the body's axes, once it's more than slack from its
        // middle, and replants the trees and buildings round there once they're due and close enough to be seen
        void follow(const Vec3d& position, double slack);

        // With the ground, the sphere draws without depth so the patch, and everything after, cover it
        void draw(const View& view) const;

    private:
        Mesh mSphere{};
        Mesh mGround{};
        Material mSurface{};
        Texture2D mDay{};
        Texture2D mNight{};
        Texture2D mClouds{};
        Texture2D mRelief{};
        Texture2D mWater{};
        Shader mSurfaceShader{};
        Forest mForest;
        City mCity;
        Wetness mWetness;
        Wetness mWaterLevel;
        CityMap mCities;
        SurfaceFrame mPad;
        SurfaceFrame mSite; // the middle of the ground patch
        SurfaceFrame mForestSite;
        bool mForestPlanted = false;
        double mRadius = 0.0;
        double mAtmosphereHeight = 0.0;
        Color mLocalGround{};
        bool mReady = false;
    };
}
