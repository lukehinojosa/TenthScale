#pragma once

#include <functional>
#include <vector>

#include <raylib.h>

#include "flight/Forest.h"
#include "flight/InstancedShape.h"
#include "flight/SurfaceFrame.h"

namespace tenth
{
    // One building standing on the ground round a site, in the site's axes
    struct Building
    {
        Vec3d base;
        Vec3d up; // straight up from the body's centre where it stands
        double width = 10.0; // metres along its own x
        double depth = 10.0; // metres along its own z
        double height = 10.0;
        double heading = 0.0; // radians, turning it about its middle
        float look = 0.0f; // picks its walls' colour and which of its windows are lit
    };

    // How built up the ground is at a point: sprawl from 0 for open country to 1 for town, and core from 0 to 1 for
    // how deep inside a big city it lies
    struct Builtness
    {
        double sprawl = 0.0;
        double core = 0.0;
    };
    using CityMap = std::function<Builtness(const Vec3d& onBody)>;

    // Read from a night lights map wrapped round the body like its other maps
    CityMap nightMapCities(const Image& map);

    // How likely a lot at a point is to hold a building, leaving gaps for parks and the open edges of town
    double buildingChance(const Builtness& here, const Vec3d& onBody);

    // Buildings where the city map says there's town, within reach of the site but none within clear of it. Each lot
    // is fixed to the body, so moving the site keeps every building it still reaches where it was.
    std::vector<Building> plantCity(const SurfaceFrame& site, double radius, double reach, double clear, const CityMap& cities,
                                    const Growable& buildable);

    // How much window light falls on the ground round a site at night, from 0 to 1, in rows of size pixels running
    // east from the north-west corner of a square reach from the site each way
    std::vector<float> windowGlow(const std::vector<Building>& buildings, double reach, int size);

    // Buildings drawn as flyweights: one shared box, and for each building only its placing and look, its windows
    // drawn by the shader, lit at night
    class City
    {
    public:
        void init();
        void unload();

        // Replaces every building with these, given in the axes of the site they were planted round within reach
        void plant(const std::vector<Building>& buildings, double reach);
        int count() const { return mBoxes.count(); }

        // The shader takes the same air uniforms as the ground's, set by the caller before drawing
        Shader shader() const { return mShader; }

        // placed carries the planting site's axes onto the scene
        void draw(const Matrix& placed) const;

        // The window light on the ground round the site, as windowGlow, reaching glowReach each way
        Texture2D glow() const { return mGlow; }
        double glowReach() const { return mGlowReach; }

    private:
        InstancedShape mBoxes;
        Texture2D mGlow{};
        double mGlowReach = 1.0;
        Shader mShader{};
        int mInstanceLocation = -1;
        bool mReady = false;
    };
}
