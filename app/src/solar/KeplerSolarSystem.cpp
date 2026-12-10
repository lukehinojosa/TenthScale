#include "solar/KeplerSolarSystem.h"

#include <cmath>
#include <limits>
#include <numbers>

namespace tenth
{
    namespace
    {
        constexpr double EARTH_START_ANGLE = 2.28; // radians round the Sun
        constexpr double MOON_START_ANGLE = 3.8; // radians round Earth
        constexpr double EARTH_SIDEREAL_DAY = 86164.1; // seconds for one turn against the stars
        constexpr double EARTH_TILT = 23.44 * std::numbers::pi / 180.0;
        constexpr double JUPITER_START_ANGLE = 0.5;
    }

    KeplerSolarSystem::KeplerSolarSystem()
    {
        const BodyId sun = addBody("Sun", NO_BODY, 6.9634e8, 1.32712440018e20, 0.0, 0.0, 0.0);
        // Earth starts round the Sun where the Sun stands mid-morning over Florida, lighting the launch pad
        const BodyId earth = addBody("Earth", sun, 6.371e6, 3.986004418e14, 1.495978707e11, EARTH_START_ANGLE, 1.0e5);
        mBodies[(size_t)earth].spinPeriod = EARTH_SIDEREAL_DAY * TIME_SCALE;
        // The Moon starts half lit, a quarter of the way up the western sky from the pad
        addBody("Moon", earth, 1.7374e6, 4.9048695e12, 3.844e8, MOON_START_ANGLE, 0.0);
        mOrbits[earth].eccentricity = 0.0166;
        mOrbits.back().eccentricity = 0.0549; // the moon

        // Tipped over about the line to the Sun, so the mission starts at an equinox with the Sun where it was
        const Vec3d toSun = (positionAt(sun, 0.0) - positionAt(earth, 0.0)).normalized();
        const Vec3d up = { 0.0, 1.0, 0.0 };
        mBodies[(size_t)earth].north = up * std::cos(EARTH_TILT) + toSun.cross(up) * std::sin(EARTH_TILT);

        const BodyId jupiter = addBody("Jupiter", sun, 6.9911e7, 1.26686534e17, 7.7841e11, JUPITER_START_ANGLE, 0.0);
        addBody("Europa", jupiter, 3.7374e6, 0.0048695e12, 50.844e8, JUPITER_START_ANGLE + std::numbers::pi / 2, 0.0);
        mOrbits[jupiter].eccentricity = 0.0489;
        mOrbits.back().eccentricity = 0.004; // Europa

        const BodyId mars = addBody("Mars", sun, 5.871e6, 3.986004418e14, 3.524e11, JUPITER_START_ANGLE, 0.0);
        mOrbits.back().eccentricity = 0.0934; // Mars

        const BodyId mercury = addBody("Mercury", sun, 2.871e6, 3.986004418e14, 0.224e11, EARTH_START_ANGLE, 0.0);
        mOrbits.back().eccentricity = 0.0934; // Mars


    }

    BodyId KeplerSolarSystem::addBody(const char* name, BodyId parent, double realRadius, double realMu, double realOrbitRadius,
                                        double startAngle, double realAtmosphereHeight)
    {
        BodyInfo info;
        info.name = name;
        info.parent = parent;
        info.radius = realRadius * WORLD_SCALE;
        info.mu = realMu * WORLD_SCALE * WORLD_SCALE; // keeps the real surface gravity at the smaller radius
        info.atmosphereHeight = realAtmosphereHeight * WORLD_SCALE;

        Orbit orbit;
        orbit.startAngle = startAngle;
        if (parent == NO_BODY)
        {
            info.sphereOfInfluence = std::numeric_limits<double>::infinity();
        }
        else
        {
            const double parentMu = mBodies[parent].mu;
            orbit.radius = realOrbitRadius * WORLD_SCALE;
            orbit.period = 2.0 * std::numbers::pi * std::sqrt(orbit.radius * orbit.radius * orbit.radius / parentMu);
            info.sphereOfInfluence = orbit.radius * std::pow(info.mu / parentMu, 0.4);
        }

        mBodies.push_back(info);
        mOrbits.push_back(orbit);
        return (BodyId)mBodies.size() - 1;
    }

    int KeplerSolarSystem::getBodyCount() const
    {
        return (int)mBodies.size();
    }

    const BodyInfo& KeplerSolarSystem::body(BodyId id) const
    {
        return mBodies.at(id);
    }

    double KeplerSolarSystem::angleAt(BodyId id, double time) const
    {
        const Orbit& orbit = mOrbits[id];
        const double mean = orbit.startAngle + 2.0 * std::numbers::pi * time / orbit.period;
        double angle = mean;
        for (int i = 0; i < 10; i++)
        {
            angle -= (angle - orbit.eccentricity * std::sin(angle) - mean) / (1.0 - orbit.eccentricity * std::cos(angle));
        }
        return angle;
    }

    // Orbits run anticlockwise seen from above (+Y), in the XZ plane
    Vec3d KeplerSolarSystem::positionAt(BodyId id, double time) const
    {
        const BodyInfo& info = body(id);
        if (info.parent == NO_BODY)
        {
            return {};
        }
        const double angle = angleAt(id, time);
        const double radius = mOrbits[id].radius;
        const double e = mOrbits[id].eccentricity;
        const double squash = std::sqrt(1.0 - e * e);
        return positionAt(info.parent, time) + Vec3d{ radius * (std::cos(angle) - e), 0.0, -radius * squash * std::sin(angle) };
    }

    Vec3d KeplerSolarSystem::velocityAt(BodyId id, double time) const
    {
        const BodyInfo& info = body(id);
        if (info.parent == NO_BODY)
        {
            return {};
        }
        const double angle = angleAt(id, time);
        const double e = mOrbits[id].eccentricity;
        const double squash = std::sqrt(1.0 - e * e);
        const double speed = 2.0 * std::numbers::pi * mOrbits[id].radius / mOrbits[id].period / (1.0 - e * std::cos(angle));
        return velocityAt(info.parent, time) + Vec3d{ -speed * std::sin(angle), 0.0, -speed * squash * std::cos(angle) };
    }

    // Starts at the Sun and steps down into whichever child's sphere of influence holds the position
    BodyId KeplerSolarSystem::dominantBody(const Vec3d& position, double time) const
    {
        BodyId current = 0;
        bool descended = true;
        while (descended)
        {
            descended = false;
            for (BodyId id = 0; id < getBodyCount(); id++)
            {
                if (mBodies[id].parent != current)
                {
                    continue;
                }
                if ((position - positionAt(id, time)).length() < mBodies[id].sphereOfInfluence)
                {
                    current = id;
                    descended = true;
                    break;
                }
            }
        }
        return current;
    }
}
