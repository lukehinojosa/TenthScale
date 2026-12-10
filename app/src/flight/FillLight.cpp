#include "flight/FillLight.h"

#include <algorithm>
#include <cmath>

namespace tenth
{
    namespace
    {
        constexpr double ALBEDO = 0.2; // how much sunlight a rocky or cloudy body throws back
        constexpr double SEEN = 75.0; // real moonlight is far too dim to see on screen, so it's squashed up to this
        constexpr double BRIGHTEST = 0.3;

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Which neighbour lights a body's night side
        // Luke Hinojosa: all of it
        */
        // The neighbour that lights a body: a moon's planet, or a planet's biggest moon
        BodyId neighbour(const SolarSystem& system, BodyId lit)
        {
            const BodyId parent = system.body(lit).parent;
            if (parent == NO_BODY)
            {
                return NO_BODY; // the Sun lights itself
            }
            if (system.body(parent).parent != NO_BODY)
            {
                return parent;
            }
            BodyId biggest = NO_BODY;
            for (BodyId id = 0; id < system.getBodyCount(); id++)
            {
                if (system.body(id).parent == lit && (biggest == NO_BODY || system.body(id).radius > system.body(biggest).radius))
                {
                    biggest = id;
                }
            }
            return biggest;
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Moonlight or earthshine on a body
    // Luke Hinojosa: all of it
    */
    FillLight fillLight(const SolarSystem& system, BodyId lit, double time)
    {
        FillLight light;
        const BodyId other = neighbour(system, lit);
        const BodyId sun = system.findBody("Sun");
        if (other == NO_BODY || sun == NO_BODY)
        {
            return light;
        }
        const Vec3d toOther = system.positionAt(other, time) - system.positionAt(lit, time);
        const double distance = toOther.length();
        if (distance <= 0.0)
        {
            return light;
        }
        light.direction = toOther / distance;

        // The share of the neighbour's face that's sunlit as seen from the body
        const Vec3d otherToSun = (system.positionAt(sun, time) - system.positionAt(other, time)).normalized();
        const double phase = 0.5 * (1.0 + otherToSun.dot(-light.direction));
        const double size = system.body(other).radius / distance;
        light.strength = std::min(BRIGHTEST, SEEN * std::sqrt(ALBEDO * size * size * phase));
        return light;
    }
}
