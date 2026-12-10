#include "flight/City.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>

#include <engine/ShaderUtils.h>

#include "flight/Globe.h"
#include "flight/Scatter.h"
#include "shaders/atmosphere.frag.h"
#include "shaders/nightlights.frag.h"
#include "shaders/buildings.frag.h"
#include "shaders/buildings.vert.h"

namespace tenth
{
    namespace
    {
        constexpr double LOT = 34.0; // metres between the lots a building might stand on
        constexpr double LOT_JITTER = 0.2;
        constexpr double MOST_OF_LOT = 0.85; // of a lot, the widest a building gets, so neighbours rarely meet
        constexpr double PARK_SIZE = 450.0;
        constexpr double DISTRICT_SIZE = 2500.0; // the streets in one district all run the same way
        constexpr double DOWNTOWN_SIZE = 3000.0;
        constexpr double SHRINK_FROM = 0.8; // of the reach, where the buildings start sinking away
        constexpr int CORE_BLOCK = 8; // pixels of the map averaged to judge how deep in a city a point is
        constexpr int GLOW_SIZE = 1024;
        constexpr double GLOW_REACH = 40.0; // metres beyond its walls a building's windows light the ground
        constexpr double GLOW_SOFTNESS = 12.0;
        constexpr double GLOW_FLOORS = 30.0; // only the lower floors' windows reach the street
        constexpr double GLOW_PER_WINDOW = 1.0 / 4000.0;

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Makes the unit box every building shares
        // Luke Hinojosa: all of it
        */
        // A box a unit wide, deep, and tall standing on its middle, with a foot below the ground the shader sinks a
        // few metres so no gap shows where the ground's facets dip
        Mesh boxShape()
        {
            std::vector<float> positions;
            std::vector<float> normals;
            std::vector<unsigned char> colors;
            std::vector<unsigned short> indices;
            const auto face = [&](const Vec3d& normal, const Vec3d& across, const Vec3d& upward, double bottom, double top)
            {
                const unsigned short first = (unsigned short)(positions.size() / 3);
                const Vec3d middle = normal * 0.5 + Vec3d{ 0.0, normal.y > 0.5 ? 0.5 : 0.0, 0.0 };
                const double corners[4][2] = { { -0.5, bottom }, { 0.5, bottom }, { 0.5, top }, { -0.5, top } };
                for (const auto& corner : corners)
                {
                    const Vec3d p = middle + across * corner[0] + upward * corner[1];
                    positions.insert(positions.end(), { (float)p.x, (float)p.y, (float)p.z });
                    normals.insert(normals.end(), { (float)normal.x, (float)normal.y, (float)normal.z });
                    colors.insert(colors.end(), { 255, 255, 255, 255 });
                }
                indices.insert(indices.end(), { first, (unsigned short)(first + 1), (unsigned short)(first + 2), first,
                                                (unsigned short)(first + 2), (unsigned short)(first + 3) });
            };
            const Vec3d up = { 0.0, 1.0, 0.0 };
            face({ 0.0, 0.0, 1.0 }, { 1.0, 0.0, 0.0 }, up, -1.0, 1.0);
            face({ 0.0, 0.0, -1.0 }, { -1.0, 0.0, 0.0 }, up, -1.0, 1.0);
            face({ 1.0, 0.0, 0.0 }, { 0.0, 0.0, -1.0 }, up, -1.0, 1.0);
            face({ -1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 }, up, -1.0, 1.0);
            face({ 0.0, 1.0, 0.0 }, { 1.0, 0.0, 0.0 }, { 0.0, 0.0, -1.0 }, -0.5, 0.5);
            return uploadShape(positions, normals, colors, indices);
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Adds one building's placing to the list
        // Luke Hinojosa: all of it
        */
        void appendBuilding(std::vector<float>& to, const Building& building)
        {
            const Vec3d level = (Vec3d{ 1.0, 0.0, 0.0 } - building.up * building.up.x).normalized();
            const Vec3d side = level.cross(building.up);
            const Vec3d along = level * std::cos(building.heading) + side * std::sin(building.heading);
            appendPlacing(to, along * building.width, building.up * building.height, along.cross(building.up) * building.depth, building.base,
                          building.look);
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Reads where cities are from the night lights map
    // Luke Hinojosa: all of it
    */
    CityMap nightMapCities(const Image& map)
    {
        auto fine = std::make_shared<GreyMap>(GreyMap::from(map));

        // A coarse copy, each pixel the average of a block of the fine one, says how much town surrounds a point
        auto coarse = std::make_shared<GreyMap>();
        coarse->width = std::max(1, fine->width / CORE_BLOCK);
        coarse->height = std::max(1, fine->height / CORE_BLOCK);
        coarse->pixels.resize((size_t)coarse->width * coarse->height);
        for (int y = 0; y < coarse->height; y++)
        {
            for (int x = 0; x < coarse->width; x++)
            {
                int sum = 0;
                for (int dy = 0; dy < CORE_BLOCK; dy++)
                {
                    const unsigned char* row = &fine->pixels[(size_t)(y * CORE_BLOCK + dy) * fine->width + (size_t)x * CORE_BLOCK];
                    for (int dx = 0; dx < CORE_BLOCK; dx++)
                    {
                        sum += row[dx];
                    }
                }
                coarse->pixels[(size_t)y * coarse->width + x] = (unsigned char)(sum / (CORE_BLOCK * CORE_BLOCK));
            }
        }
        return [fine, coarse](const Vec3d& onBody)
        {
            const Vector2 spot = mapSpot(onBody);
            Builtness here;
            here.sprawl = scatter::smoothstep(0.3, 0.8, fine->at(spot));
            here.core = scatter::smoothstep(0.75, 0.95, coarse->at(spot));
            return here;
        };
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: How likely a building is at a spot
    // Luke Hinojosa: all of it
    */
    double buildingChance(const Builtness& here, const Vec3d& onBody)
    {
        const double parks = scatter::valueNoise(onBody / PARK_SIZE, 21);
        const double town = here.sprawl * (0.6 + 0.4 * here.core);
        return 0.9 * scatter::smoothstep(0.3, 0.6, town) * scatter::smoothstep(0.25, 0.4, parks);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Places buildings round a site
    // Luke Hinojosa: all of it
    */
    std::vector<Building> plantCity(const SurfaceFrame& site, double radius, double reach, double clear, const CityMap& cities,
                                    const Growable& buildable)
    {
        std::vector<Building> buildings;
        scatter::forEachSpot(site, radius, LOT, LOT_JITTER, reach, clear,
                             [&](const scatter::Spot& spot)
                             {
                                 const Builtness here = cities(spot.onBody);
                                 if (here.sprawl <= 0.0 || spot.random(22) >= buildingChance(here, spot.onBody) || !buildable(spot.onBody))
                                 {
                                     return;
                                 }

                                 // Towers only gather in a few downtowns deep inside the biggest cities
                                 const double downtown = here.core * scatter::smoothstep(0.6, 0.8, scatter::valueNoise(spot.onBody / DOWNTOWN_SIZE, 23));
                                 const double low = 4.0 + 9.0 * spot.random(24);
                                 const double tall = 14.0 + 36.0 * spot.random(24) + 160.0 * std::pow(spot.random(25), 4.0);
                                 Building building;
                                 building.base = spot.base;
                                 building.up = site.rotate(spot.onBody / radius);
                                 building.height = low + (tall - low) * downtown;
                                 building.height *= 1.0 - scatter::smoothstep(SHRINK_FROM * reach, reach, spot.distance);
                                 const double widest = LOT * MOST_OF_LOT;
                                 building.width = std::min(widest, 9.0 + 8.0 * spot.random(26) + 10.0 * downtown);
                                 building.depth = std::min(widest, 9.0 + 8.0 * spot.random(27) + 10.0 * downtown);
                                 const double streets = scatter::valueNoise(spot.onBody / DISTRICT_SIZE, 28);
                                 building.heading = std::floor(streets * 4.0) * 0.4 + (spot.random(29) - 0.5) * 0.06;
                                 building.look = (float)spot.random(30);
                                 buildings.push_back(building);
                             });
        return buildings;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Makes the window light map round the buildings
    // Luke Hinojosa: all of it
    */
    std::vector<float> windowGlow(const std::vector<Building>& buildings, double reach, int size)
    {
        std::vector<float> sum((size_t)size * size, 0.0f);
        const double pixel = 2.0 * reach / size;
        for (const Building& building : buildings)
        {
            if (building.height <= 1.0)
            {
                continue;
            }

            // The share of windows lit is the one buildings.frag picks from the same look
            const double share = 0.2 + 0.45 * (building.look * 7.31 - std::floor(building.look * 7.31));
            const double windows = 2.0 * (building.width + building.depth) * std::min(building.height, GLOW_FLOORS);
            const double emitted = share * windows * GLOW_PER_WINDOW;
            const double half = 0.5 * std::max(building.width, building.depth);
            const double far = half + GLOW_REACH;
            const int firstX = std::max(0, (int)std::floor((building.base.x - far + reach) / pixel));
            const int lastX = std::min(size - 1, (int)std::ceil((building.base.x + far + reach) / pixel));
            const int firstZ = std::max(0, (int)std::floor((building.base.z - far + reach) / pixel));
            const int lastZ = std::min(size - 1, (int)std::ceil((building.base.z + far + reach) / pixel));
            for (int z = firstZ; z <= lastZ; z++)
            {
                for (int x = firstX; x <= lastX; x++)
                {
                    const double dx = (x + 0.5) * pixel - reach - building.base.x;
                    const double dz = (z + 0.5) * pixel - reach - building.base.z;
                    const double distance = std::hypot(dx, dz);
                    if (distance > far)
                    {
                        continue;
                    }
                    const double outside = std::max(0.0, distance - half) / GLOW_SOFTNESS;
                    sum[(size_t)z * size + x] += (float)(emitted / (1.0 + outside * outside));
                }
            }
        }
        for (float& value : sum)
        {
            value = 1.0f - std::exp(-value);
        }
        return sum;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Loads the city shader and box
    // Luke Hinojosa: all of it
    */
    void City::init()
    {
        const std::string fragment = std::string(shaders::ATMOSPHERE_FRAG) + shaders::NIGHTLIGHTS_FRAG + shaders::BUILDINGS_FRAG;
        mShader = engine::loadPortableShader(shaders::BUILDINGS_VERT, fragment.c_str());
        mInstanceLocation = GetShaderLocationAttrib(mShader, "instanceTransform");
        mBoxes.load(boxShape());
        mReady = true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees the city's GPU resources
    // Luke Hinojosa: all of it
    */
    void City::unload()
    {
        if (!mReady)
        {
            return;
        }
        mBoxes.unload();
        if (mGlow.id != 0)
        {
            UnloadTexture(mGlow);
            mGlow = Texture2D{};
        }
        UnloadShader(mShader);
        mReady = false;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Uploads the buildings and their window light
    // Luke Hinojosa: all of it
    */
    void City::plant(const std::vector<Building>& buildings, double reach)
    {
        if (!mReady)
        {
            return;
        }
        std::vector<float> placings;
        placings.reserve(buildings.size() * 16);
        for (const Building& building : buildings)
        {
            if (building.height > 1.0)
            {
                appendBuilding(placings, building);
            }
        }
        mBoxes.fill(mInstanceLocation, placings);

        const std::vector<float> glow = windowGlow(buildings, reach, GLOW_SIZE);
        Image image{};
        image.width = GLOW_SIZE;
        image.height = GLOW_SIZE;
        image.mipmaps = 1;
        image.format = PIXELFORMAT_UNCOMPRESSED_GRAYSCALE;
        unsigned char* pixels = (unsigned char*)MemAlloc((unsigned int)glow.size());
        for (size_t i = 0; i < glow.size(); i++)
        {
            pixels[i] = (unsigned char)std::lround(std::clamp(glow[i], 0.0f, 1.0f) * 255.0f);
        }
        image.data = pixels;
        if (mGlow.id != 0)
        {
            UnloadTexture(mGlow);
        }
        mGlow = LoadTextureFromImage(image);
        UnloadImage(image);
        SetTextureFilter(mGlow, TEXTURE_FILTER_BILINEAR);
        SetTextureWrap(mGlow, TEXTURE_WRAP_CLAMP);
        mGlowReach = reach;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws every building
    // Luke Hinojosa: all of it
    */
    void City::draw(const Matrix& placed) const
    {
        if (!mReady || count() == 0)
        {
            return;
        }
        beginInstanced(mShader, placed);
        mBoxes.draw();
        endInstanced();
    }
}
