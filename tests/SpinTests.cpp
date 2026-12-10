#include <doctest/doctest.h>

#include <cmath>
#include <numbers>

#include <flight/BodyAxes.h>
#include <flight/DesignFile.h>
#include <flight/LaunchPad.h>
#include <flight/OrbitInfo.h>
#include <flight/PartCatalog.h>
#include <flight/Rocket.h>
#include <solar/KeplerSolarSystem.h>

using namespace tenth;

namespace
{
    constexpr double DEGREES = std::numbers::pi / 180.0;
    constexpr double DT = 1.0 / 50.0;

    struct SpinningEarth
    {
        KeplerSolarSystem system;
        BodyId earth = system.findBody("Earth");
        double radius = system.body(earth).radius;
        PartCatalog catalog = PartCatalog::standard(); // the design points into it, so it's kept
        Vehicle vehicle = makeVehicle(defaultRocket(catalog));

        // A rocket standing at a spot on Earth's own axes, moving along with the ground under it
        Rocket standing(const Vec3d& spot, double height) const
        {
            Rocket rocket;
            rocket.setVehicle(vehicle);
            const Vec3d position = bodyAxes(system, earth, 0.0).fromBody(spot.normalized()) * (radius + height + vehicle.groundClearance);
            rocket.place(earth, position, surfaceVelocity(system, earth, 0.0, position), bodySpin(system, earth, 0.0));
            return rocket;
        }

        // Where a position lies on the turning Earth's own axes at a moment
        Vec3d onEarth(const Vec3d& position, double time) const
        {
            return bodyAxes(system, earth, time).toBody(position);
        }
    };
}

TEST_CASE("Earth turns eastward once in a day shortened as its orbits are")
{
    const SpinningEarth world;
    const double day = 86164.1 * TIME_SCALE;
    CHECK(world.system.body(world.earth).spinPeriod == doctest::Approx(day));

    // A quarter of a day on, the prime meridian has turned to face where 90 degrees east was, about the pole
    const BodyAxes start = bodyAxes(world.system, world.earth, 0.0);
    const BodyAxes quarter = bodyAxes(world.system, world.earth, day * 0.25);
    CHECK((quarter.x - start.fromBody(SurfaceFrame::direction(0.0, 90.0 * DEGREES))).length() < 1e-9);
    CHECK((quarter.y - start.y).length() < 1e-9);
    CHECK((bodyAxes(world.system, world.earth, day).x - start.x).length() < 1e-9);

    // The equator moves east as fast as a tenth-size Earth turning that often would
    const Vec3d equator = start.x * world.radius;
    const Vec3d moving = surfaceVelocity(world.system, world.earth, 0.0, equator);
    CHECK(moving.length() == doctest::Approx(2.0 * std::numbers::pi * world.radius / day));
    CHECK(moving.dot(SurfaceFrame::below(equator, world.radius, start.y).east) == doctest::Approx(moving.length()));
}

TEST_CASE("Earth's pole leans 23.44 degrees from its orbit's, across the line to the Sun")
{
    const SpinningEarth world;
    const Vec3d pole = bodyAxes(world.system, world.earth, 0.0).y;
    CHECK(std::acos(pole.y) == doctest::Approx(23.44 * DEGREES));
    CHECK(world.system.body(world.earth).north.dot(pole) == doctest::Approx(1.0));
    CHECK(bodySpin(world.system, world.earth, 0.0).normalized().dot(pole) == doctest::Approx(1.0));

    // So the flight starts at an equinox, with the Sun over the equator
    const Vec3d toSun = (world.system.positionAt(world.system.findBody("Sun"), 0.0) - world.system.positionAt(world.earth, 0.0)).normalized();
    CHECK(std::abs(toSun.dot(pole)) < 1e-9);

    // An orbit round the equator counts as level, though it is tipped against the Solar System
    const Vec3d over = bodyAxes(world.system, world.earth, 0.0).x * (world.radius * 1.2);
    const Vec3d along = pole.cross(over).normalized() * 2000.0;
    CHECK(orbitFrom(over, along, world.system.body(world.earth).mu, pole).inclination == doctest::Approx(0.0).epsilon(1e-6));
    CHECK(orbitFrom(over, along, world.system.body(world.earth).mu).inclination == doctest::Approx(23.44 * DEGREES));
}

TEST_CASE("A rocket standing on the turning ground is carried round with it")
{
    const SpinningEarth world;
    const Vec3d spot = { 1.0, 0.0, 0.0 };
    Rocket rocket = world.standing(spot, 0.0);
    const Vec3d start = world.onEarth(rocket.position(), 0.0);
    double time = 0.0;
    for (int i = 0; i < 20 * 50; i++)
    {
        rocket.step(DT, world.system, time);
        time += DT;
    }
    CHECK(rocket.onGround());
    CHECK(rocket.surfaceVelocity().length() < 0.2);
    CHECK((world.onEarth(rocket.position(), time) - start).length() < 1.0);

    // Meanwhile the ground has carried it a long way through space
    CHECK((rocket.position() - start).length() > 1000.0);
}

TEST_CASE("The launch pad turns with Earth and a rocket on it stays on its top")
{
    const SpinningEarth world;
    const SurfaceFrame frame = SurfaceFrame::below(SurfaceFrame::direction(28.6 * DEGREES, -80.6 * DEGREES), world.radius);
    LaunchPad pad;
    pad.body = world.earth;
    pad.frame = frame;
    pad.halfWidth = 50.0;
    pad.halfLength = 60.0;
    pad.height = 15.0;
    pad.skirt = 45.0;
    Rocket rocket;
    rocket.setVehicle(world.vehicle);
    rocket.setPad(pad);
    const Vec3d position = bodyAxes(world.system, world.earth, 0.0).fromBody(frame.origin.normalized()) * (world.radius + pad.height + world.vehicle.groundClearance);
    rocket.place(world.earth, position, surfaceVelocity(world.system, world.earth, 0.0, position), bodySpin(world.system, world.earth, 0.0));
    double time = 0.0;
    for (int i = 0; i < 60 * 50; i++)
    {
        rocket.step(DT, world.system, time);
        time += DT;
    }
    CHECK(rocket.onGround());
    CHECK(rocket.altitude(world.system) == doctest::Approx(pad.height).epsilon(0.05));
    const Vec3d onPad = frame.toLocal(world.onEarth(rocket.position(), time));
    CHECK(std::hypot(onPad.x, onPad.z) < 1.0);
}

TEST_CASE("The air turns with the ground, so only motion over the ground feels drag")
{
    const SpinningEarth world;
    Rocket carried = world.standing({ 1.0, 0.0, 0.0 }, 3000.0);
    carried.step(DT, world.system, 0.0);
    CHECK(carried.drag() < 1.0);

    // Hanging still in space, the turning air sweeps past it as fast as the ground moves
    Rocket still;
    still.setVehicle(world.vehicle);
    still.place(world.earth, carried.position(), {}, bodySpin(world.system, world.earth, 0.0));
    still.step(DT, world.system, 0.0);
    CHECK(still.surfaceVelocity().length() > 100.0);
    CHECK(still.drag() > 100.0);
}

TEST_CASE("Landing on the turning ground reports the speed over it, not through space")
{
    const SpinningEarth world;
    Rocket rocket = world.standing({ 1.0, 0.0, 0.0 }, 1.0);
    double time = 0.0;
    while (!rocket.onGround() && time < 10.0)
    {
        rocket.step(DT, world.system, time);
        time += DT;
    }
    REQUIRE(rocket.onGround());
    CHECK(rocket.touchdownSpeed() == doctest::Approx(std::sqrt(2.0 * world.system.surfaceGravity(world.earth))).epsilon(0.1));
}
