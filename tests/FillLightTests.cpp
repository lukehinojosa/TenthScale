#include <doctest/doctest.h>

#include <cmath>

#include <flight/FillLight.h>
#include <solar/KeplerSolarSystem.h>

using namespace tenth;

namespace
{
    // How full the Moon looks from Earth at a moment, from 0 when new to 1 when full
    double fullness(const SolarSystem& system, double time)
    {
        const BodyId earth = system.findBody("Earth");
        const BodyId moon = system.findBody("Moon");
        const Vec3d moonToEarth = (system.positionAt(earth, time) - system.positionAt(moon, time)).normalized();
        const Vec3d moonToSun = (system.positionAt(system.findBody("Sun"), time) - system.positionAt(moon, time)).normalized();
        return 0.5 * (1.0 + moonToEarth.dot(moonToSun));
    }
}

TEST_CASE("Moonlight on Earth comes from the Moon and grows as it fills")
{
    const KeplerSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const BodyId moon = system.findBody("Moon");
    const FillLight now = fillLight(system, earth, 0.0);
    const Vec3d toMoon = (system.positionAt(moon, 0.0) - system.positionAt(earth, 0.0)).normalized();
    CHECK((now.direction - toMoon).length() < 1e-9);

    // Across a month the fullest moon gives the most light and the newest the least
    double fullest = -1.0;
    double newest = 2.0;
    double brightest = 0.0;
    double dimmest = 1.0;
    for (double time = 0.0; time < 30.0 * 86400.0 * TIME_SCALE; time += 3600.0)
    {
        const double phase = fullness(system, time);
        const double strength = fillLight(system, earth, time).strength;
        if (phase > fullest)
        {
            fullest = phase;
            brightest = strength;
        }
        if (phase < newest)
        {
            newest = phase;
            dimmest = strength;
        }
    }
    CHECK(fullest > 0.95);
    CHECK(newest < 0.05);
    CHECK(brightest > 0.1);
    CHECK(brightest < 0.2);
    CHECK(dimmest < brightest * 0.25);
}

TEST_CASE("Earthshine on the Moon outshines moonlight on Earth, and bodies without neighbours get none")
{
    const KeplerSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const BodyId moon = system.findBody("Moon");
    double most = 0.0;
    double mostOnEarth = 0.0;
    for (double time = 0.0; time < 30.0 * 86400.0 * TIME_SCALE; time += 3600.0)
    {
        most = std::max(most, fillLight(system, moon, time).strength);
        mostOnEarth = std::max(mostOnEarth, fillLight(system, earth, time).strength);
    }
    CHECK(most > mostOnEarth * 1.5);
    CHECK(most <= 0.3);
    CHECK(fillLight(system, system.findBody("Sun"), 0.0).strength == 0.0);
}
