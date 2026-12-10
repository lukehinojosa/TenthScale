#include "flight/Forest.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>

#include <engine/ShaderUtils.h>

#include "flight/Globe.h"
#include "flight/InstancedShape.h"
#include "flight/Scatter.h"
#include "shaders/atmosphere.frag.h"
#include "shaders/nightlights.frag.h"
#include "shaders/trees.frag.h"
#include "shaders/trees.vert.h"

namespace tenth
{
    namespace
    {
        constexpr double SPACING = 24.0; // metres between the spots a tree might stand
        constexpr double CLUMP_SIZE = 450.0;
        constexpr double GROVE_SIZE = 90.0;
        constexpr double STRAY_CHANCE = 0.02;
        constexpr double FOREST_CHANCE = 0.85;
        constexpr double SHRINK_FROM = 0.75; // of the reach, where the trees start shrinking away
        constexpr int TRUNK_SIDES = 5;
        constexpr int CROWN_SIDES = 7;
        constexpr double TRUNK_FOOT = -0.15; // of the height, sunk so no gap shows where the ground's facets dip
        constexpr Color PINE_GREEN = { 42, 72, 40, 255 };
        constexpr Color LEAF_GREEN = { 66, 96, 42, 255 };
        constexpr Color BARK = { 84, 62, 44, 0 }; // no alpha, so a tree's shade leaves its trunk alone

        struct Ring
        {
            double y;
            double r;
            float light; // darker low in a crown, where less light reaches
        };

        // A surface turned round a unit tree's trunk through these rings, bottom to top, added to a growing mesh
        struct ShapeBuilder
        {
            std::vector<float> positions;
            std::vector<float> normals;
            std::vector<unsigned char> colors;
            std::vector<unsigned short> indices;

            /*
            // Author(s): Luke Hinojosa
            // Purpose: Turns rings into a tree shape
            // Luke Hinojosa: all of it
            */
            void lathe(const std::vector<Ring>& rings, int sides, Color color)
            {
                const int first = (int)positions.size() / 3;
                const int count = (int)rings.size();
                for (int i = 0; i < count; i++)
                {
                    const Ring& below = rings[(size_t)std::max(i - 1, 0)];
                    const Ring& above = rings[(size_t)std::min(i + 1, count - 1)];
                    const double slopeOut = above.y - below.y;
                    const double slopeUp = below.r - above.r;
                    const double length = std::max(std::hypot(slopeOut, slopeUp), 1e-9);
                    for (int s = 0; s < sides; s++)
                    {
                        const double angle = 2.0 * std::numbers::pi * s / sides;
                        const double c = std::cos(angle);
                        const double n = std::sin(angle);
                        const Ring& ring = rings[(size_t)i];
                        positions.insert(positions.end(), { (float)(c * ring.r), (float)ring.y, (float)(n * ring.r) });
                        normals.insert(normals.end(), { (float)(c * slopeOut / length), (float)(slopeUp / length), (float)(n * slopeOut / length) });
                        colors.push_back((unsigned char)std::min(255.0f, color.r * ring.light));
                        colors.push_back((unsigned char)std::min(255.0f, color.g * ring.light));
                        colors.push_back((unsigned char)std::min(255.0f, color.b * ring.light));
                        colors.push_back(color.a);
                    }
                }

                // Wound to face outward
                for (int i = 0; i + 1 < count; i++)
                {
                    for (int s = 0; s < sides; s++)
                    {
                        const int next = (s + 1) % sides;
                        const unsigned short a = (unsigned short)(first + i * sides + s);
                        const unsigned short b = (unsigned short)(first + i * sides + next);
                        const unsigned short c = (unsigned short)(a + sides);
                        const unsigned short d = (unsigned short)(b + sides);
                        indices.insert(indices.end(), { a, c, d, a, d, b });
                    }
                }
            }

            /*
            // Author(s): Luke Hinojosa
            // Purpose: Uploads the built tree shape
            // Luke Hinojosa: all of it
            */
            Mesh upload() const
            {
                return uploadShape(positions, normals, colors, indices);
            }
        };

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Makes the pine tree shape
        // Luke Hinojosa: all of it
        */
        Mesh pineShape()
        {
            ShapeBuilder shape;
            shape.lathe({ { TRUNK_FOOT, 0.035, 0.6f }, { 0.35, 0.025, 0.7f } }, TRUNK_SIDES, BARK);
            shape.lathe({ { 0.18, 0.26, 0.55f }, { 0.68, 0.0, 1.0f } }, CROWN_SIDES, PINE_GREEN);
            shape.lathe({ { 0.45, 0.2, 0.7f }, { 1.0, 0.0, 1.15f } }, CROWN_SIDES, PINE_GREEN);
            return shape.upload();
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Makes the leafy tree shape
        // Luke Hinojosa: all of it
        */
        Mesh leafyShape()
        {
            ShapeBuilder shape;
            shape.lathe({ { TRUNK_FOOT, 0.04, 0.6f }, { 0.5, 0.03, 0.7f } }, TRUNK_SIDES, BARK);
            shape.lathe({ { 0.32, 0.03, 0.4f }, { 0.4, 0.3, 0.6f }, { 0.62, 0.38, 0.85f }, { 0.86, 0.28, 1.0f }, { 1.0, 0.02, 1.15f } },
                        CROWN_SIDES, LEAF_GREEN);
            return shape.upload();
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Adds one tree's placing to the list
        // Luke Hinojosa: all of it
        */
        // One tree's placing, with its shade as the spare number
        void appendTree(std::vector<float>& to, const Tree& tree)
        {
            const Vec3d level = (Vec3d{ 1.0, 0.0, 0.0 } - tree.up * tree.up.x).normalized();
            const Vec3d side = level.cross(tree.up);
            const Vec3d x = (level * std::cos(tree.heading) + side * std::sin(tree.heading)) * (tree.width * tree.height);
            const Vec3d y = tree.up * tree.height;
            const Vec3d z = x.cross(tree.up);
            appendPlacing(to, x, y, z, tree.base, tree.shade);
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Places trees round a site
    // Luke Hinojosa: all of it
    */
    std::vector<Tree> plantForest(const SurfaceFrame& site, double radius, double reach, double clear, const Growable& growable)
    {
        std::vector<Tree> trees;
        scatter::forEachSpot(site, radius, SPACING, 1.0, reach, clear,
                             [&](const scatter::Spot& spot)
                             {
                                 const double clump = scatter::valueNoise(spot.onBody / CLUMP_SIZE, 3) * 0.7 + scatter::valueNoise(spot.onBody / GROVE_SIZE, 4) * 0.3;
                                 const double chance = STRAY_CHANCE + scatter::smoothstep(0.5, 0.62, clump) * (FOREST_CHANCE - STRAY_CHANCE);
                                 if (spot.random(5) >= chance || !growable(spot.onBody))
                                 {
                                     return;
                                 }
                                 Tree tree;
                                 tree.base = spot.base;
                                 tree.up = site.rotate(spot.onBody / radius);
                                 tree.pine = spot.random(6) < 0.3 + 0.5 * scatter::valueNoise(spot.onBody / CLUMP_SIZE, 7);
                                 tree.height = (tree.pine ? 11.0 : 8.0) + 9.0 * spot.random(8);
                                 tree.height *= 1.0 - scatter::smoothstep(SHRINK_FROM * reach, reach, spot.distance);
                                 tree.width = 0.8 + 0.4 * spot.random(9);
                                 tree.heading = 2.0 * std::numbers::pi * spot.random(10);
                                 tree.shade = (float)(0.8 + 0.4 * spot.random(11));
                                 trees.push_back(tree);
                             });
        return trees;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Reads wetness from the water map
    // Luke Hinojosa: all of it
    */
    Wetness waterMapWetness(const Image& map)
    {
        auto grey = std::make_shared<GreyMap>(GreyMap::from(map));
        return [grey](const Vec3d& onBody)
        {
            const Vector2 spot = mapSpot(onBody);
            const int px = (int)std::floor(spot.x * grey->width - 0.5);
            const int py = (int)std::floor(spot.y * grey->height - 0.5);
            double wettest = 0.0;
            for (int dy = -1; dy <= 2; dy++)
            {
                for (int dx = -1; dx <= 2; dx++)
                {
                    wettest = std::max(wettest, grey->pixel(px + dx, py + dy));
                }
            }
            return wettest;
        };
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Reads wetness from the water map's levels
    // Luke Hinojosa: all of it
    */
    Wetness waterMapLevel(const Image& map)
    {
        auto grey = std::make_shared<GreyMap>(GreyMap::from(map));
        return [grey](const Vec3d& onBody)
        {
            return grey->at(mapSpot(onBody));
        };
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Loads the forest shader and tree shapes
    // Luke Hinojosa: all of it
    */
    void Forest::init()
    {
        const std::string fragment = std::string(shaders::ATMOSPHERE_FRAG) + shaders::NIGHTLIGHTS_FRAG + shaders::TREES_FRAG;
        mShader = engine::loadPortableShader(shaders::TREES_VERT, fragment.c_str());
        mInstanceLocation = GetShaderLocationAttrib(mShader, "instanceTransform");
        mPine.load(pineShape());
        mLeafy.load(leafyShape());
        mReady = true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees the forest's GPU resources
    // Luke Hinojosa: all of it
    */
    void Forest::unload()
    {
        if (!mReady)
        {
            return;
        }
        mPine.unload();
        mLeafy.unload();
        UnloadShader(mShader);
        mReady = false;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Uploads the trees' placings
    // Luke Hinojosa: all of it
    */
    void Forest::plant(const std::vector<Tree>& trees)
    {
        if (!mReady)
        {
            return;
        }
        std::vector<float> pines;
        std::vector<float> leafy;
        for (const Tree& tree : trees)
        {
            if (tree.height > 0.5)
            {
                appendTree(tree.pine ? pines : leafy, tree);
            }
        }
        mPine.fill(mInstanceLocation, pines);
        mLeafy.fill(mInstanceLocation, leafy);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws every tree
    // Luke Hinojosa: all of it
    */
    void Forest::draw(const Matrix& placed) const
    {
        if (!mReady || count() == 0)
        {
            return;
        }
        beginInstanced(mShader, placed);
        mPine.draw();
        mLeafy.draw();
        endInstanced();
    }
}
