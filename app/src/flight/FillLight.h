#pragma once

#include "shared/SolarSystem.h"

namespace tenth
{
    // Sunlight thrown back onto a body's night side by its nearest bright neighbour: moonlight on a planet from its
    // biggest moon, or planetshine on a moon from its planet
    struct FillLight
    {
        Vec3d direction; // toward the neighbour, in the Solar System's axes
        double strength = 0.0; // as a share of full sunlight, already brightened enough to be seen
    };

    // Brighter the fuller the neighbour looks from the body, and the bigger and nearer it is
    FillLight fillLight(const SolarSystem& system, BodyId lit, double time);

    // The faint light of the whole night sky, stars and the glow of the air, as a share of full sunlight
    constexpr double SKY_FILL = 0.025;
}
