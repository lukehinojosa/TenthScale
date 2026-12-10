#pragma once

#include <functional>
#include <vector>

#include <raylib.h>

#include "flight/InstancedShape.h"
#include "flight/SurfaceFrame.h"

namespace tenth
{
    // One tree standing on the ground round a site, in the site's axes
    struct Tree
    {
        Vec3d base;
        Vec3d up; // straight up from the body's centre where it stands
        double height = 0.0;
        double width = 1.0; // how much wider or narrower than usual its crown is
        double heading = 0.0; // radians, turning it about its trunk
        bool pine = true;
        float shade = 1.0f; // how light its leaves are
    };

    // How wet the ground is at a point given in the body's axes, from 0 for dry land to 1 for open water
    using Wetness = std::function<double(const Vec3d& onBody)>;

    // Whether a tree may stand at a point given in the body's axes
    using Growable = std::function<bool(const Vec3d& onBody)>;

    // Clumps of trees and a few strays where they can grow within reach of the site, none within clear of it. Each
    // spot is fixed to the body, so moving the site keeps every tree it still reaches where it was.
    std::vector<Tree> plantForest(const SurfaceFrame& site, double radius, double reach, double clear, const Growable& growable);

    // Wetness read from a grey water map wrapped round the body like its other maps. It takes the wettest pixel
    // nearby, so no tree stands where the made-up coastline could reach.
    Wetness waterMapWetness(const Image& map);

    // The same map read smoothly at the point itself, for things that only need to keep out of the water
    Wetness waterMapLevel(const Image& map);

    // A forest drawn as flyweights: one shared mesh per kind of tree, and for each tree only where it stands, its
    // size, its turn, and its shade, all drawn in one instanced call per kind
    class Forest
    {
    public:
        void init();
        void unload();

        // Replaces every tree with these, given in the axes of the site they were planted round
        void plant(const std::vector<Tree>& trees);
        int count() const { return mPine.count() + mLeafy.count(); }

        // The shader takes the same air uniforms as the ground's, set by the caller before drawing
        Shader shader() const { return mShader; }

        // placed carries the planting site's axes onto the scene
        void draw(const Matrix& placed) const;

    private:
        InstancedShape mPine;
        InstancedShape mLeafy;
        Shader mShader{};
        int mInstanceLocation = -1;
        bool mReady = false;
    };
}
