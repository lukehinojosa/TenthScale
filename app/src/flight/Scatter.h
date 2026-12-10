#pragma once

#include <cstdint>
#include <functional>

#include "flight/SurfaceFrame.h"

namespace tenth::scatter
{
    // The same number between 0 and 1 every time for the same three whole numbers and salt
    double random01(int a, int b, int c, std::uint32_t salt);

    double smoothstep(double edge0, double edge1, double x);

    // Smooth noise between 0 and 1 through space, one rise or dip per unit
    double valueNoise(const Vec3d& p, std::uint32_t salt);

    // A spot on a grid fixed to the body, where something might stand
    struct Spot
    {
        int row = 0;
        int cell = 0;
        Vec3d onBody; // on the surface, in the body's axes
        Vec3d base; // the same point in the site's axes
        double distance = 0.0; // from the site, across the ground

        double random(std::uint32_t salt) const { return random01(row, cell, 0, salt); }
    };

    // Visits every spot within reach of the site but not within clear of it. The spots lie in rows of latitude
    // spacing apart, each cut into as many equal cells as fit round the body, and stray within their cell by jitter.
    void forEachSpot(const SurfaceFrame& site, double radius, double spacing, double jitter, double reach, double clear,
                     const std::function<void(const Spot&)>& visit);
}
