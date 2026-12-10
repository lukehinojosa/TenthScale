#pragma once

#include <vector>

#include <raylib.h>

#include "flight/BodyAxes.h"
#include "flight/SurfaceFrame.h"
#include "shared/SolarSystem.h"

namespace tenth
{
    // A unit sphere in a body's axes, its maps' left edge on the far side from +X. The seam is doubled so the maps
    // wrap round without a stitch.
    Mesh makeGlobeMesh(int rings, int segments);

    // A patch of the curved surface around a site, in the site's axes, with rings spaced closer near the middle where
    // the camera is. A whole-body sphere is too coarse to stand on, so this covers everything in sight there.
    Mesh makeGroundPatch(const SurfaceFrame& site, double radius);

    // A map of a body's surface, or a flat colour when the file is missing so the body still draws. Browsers get
    // smaller maps to stay within their memory.
    Texture2D loadSurfaceMap(const char* path, Color fallback, bool grey);

    // The two halves of loadSurfaceMap, for a map also read on the CPU. surfaceTexture unloads the image.
    Image loadSurfaceImage(const char* path, Color fallback);
    Texture2D surfaceTexture(Image image, bool grey);

    // Where a point given in a body's axes falls on its surface maps
    Vector2 mapSpot(const Vec3d& p);

    // A surface map turned grey and kept on the CPU, to be read where things stand
    struct GreyMap
    {
        std::vector<unsigned char> pixels;
        int width = 0;
        int height = 0;

        static GreyMap from(const Image& map);

        // Read smoothly between pixels, wrapping east to west, from 0 to 1
        double at(const Vector2& spot) const;

        // The pixel at a whole place, wrapping east to west, from 0 to 1
        double pixel(int x, int y) const;
    };

    // A model matrix carrying unit x, y, and z onto these three directions and the origin to a point
    Matrix placedMatrix(const Vec3d& x, const Vec3d& y, const Vec3d& z, Vector3 at);

    // Every body but Earth drawn from its surface map, named after it as in moon.jpg, lit from the Sun or glowing if
    // it is a star. Earth has its own PlanetSurface with clouds, lights, and air. One fine patch of ground follows
    // whatever spot it's put under, for standing on a body without air.
    class BodyGlobes
    {
    public:
        void init(const SolarSystem& system);
        void unload();

        // Earth, drawn by PlanetSurface instead
        bool usesPlanet(BodyId id) const;

        // placed carries the unit sphere onto the body; sun is the way to the Sun in the same axes, and fill the way to
        // its bright neighbour, as long as that one's light is strong
        void drawGlobe(BodyId id, const Matrix& placed, Vector3 sun, Vector3 fill = {}) const;

        // Builds the patch under position, given in the body's own axes, unless its middle is within slack of there
        void placeGround(BodyId id, const Vec3d& position, double radius, double slack);
        BodyId groundBody() const { return mGroundBody; }
        const SurfaceFrame& groundSite() const { return mGroundSite; }

        // placed carries the patch's site axes onto the scene
        void drawGround(const Matrix& placed, Vector3 sun, Vector3 fill = {}) const;

    private:
        struct Map
        {
            Texture2D texture{};
            bool loaded = false;
            bool star = false;
        };

        void useMap(BodyId id, Vector3 sun, Vector3 fill) const;

        std::vector<Map> mMaps;
        Mesh mSphere{};
        Material mMaterial{};
        Shader mShader{};
        Mesh mGround{};
        BodyId mGroundBody = NO_BODY;
        SurfaceFrame mGroundSite;
        bool mReady = false;
    };
}
