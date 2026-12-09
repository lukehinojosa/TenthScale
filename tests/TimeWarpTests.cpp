#include <doctest/doctest.h>

#include <cmath>

#include <flight/DesignFile.h>
#include <flight/DesignStats.h>
#include <flight/OrbitPath.h>
#include <flight/PartCatalog.h>
#include <flight/Rocket.h>
#include <flight/TimeWarp.h>
#include <solar/CircularSolarSystem.h>

#include "TestRockets.h"

using namespace tenth;

namespace
{
    // A clock that never moves, so every warp step fits in the budget
    double frozen()
    {
        return 0.0;
    }

    constexpr double RAILS_TOLERANCE = 100.0; // metres physics steps may drift from the true orbit in ten minutes
}

TEST_CASE("Time warp starts in real time and steps up and down through its rates, stopping at each end")
{
    TimeWarp warp;
    CHECK(warp.rate() == 1);
    warp.slower();
    CHECK(warp.rate() == 1);
    for (int i = 0; i < 20; i++)
    {
        warp.faster();
    }
    CHECK(warp.rate() == TimeWarp::RATES.back());
    CHECK(warp.rate() >= 1000);
    warp.slower();
    CHECK(warp.rate() == TimeWarp::RATES[TimeWarp::RATES.size() - 2]);
    warp.stop();
    CHECK(warp.rate() == 1);
}

TEST_CASE("Each tick runs as many physics steps as the warp rate, and none while paused")
{
    TimeWarp warp;
    int steps = 0;
    auto step = [&]
    {
        steps++;
    };
    CHECK(warp.run(step, frozen, 0.01) == 1);
    warp.setLevel(4);
    CHECK(warp.run(step, frozen, 0.01) == TimeWarp::RATES[4]);
    CHECK(steps == 1 + TimeWarp::RATES[4]);
    warp.togglePause();
    CHECK(warp.run(step, frozen, 0.01) == 0);
    CHECK(warp.achieved() == 0.0);
    warp.togglePause();
    CHECK(warp.run(step, frozen, 0.01) == TimeWarp::RATES[4]);
}

TEST_CASE("When the steps take longer than the budget, the tick stops early and the readout shows the slower rate")
{
    TimeWarp warp;
    warp.setLevel(TimeWarp::RAILS_LEVEL - 1); // the fastest rate that still runs physics steps
    double clock = 0.0;
    auto slowStep = [&]
    {
        clock += 0.001; // each step takes a millisecond
    };
    auto now = [&]
    {
        return clock;
    };
    for (int tick = 0; tick < 100; tick++)
    {
        CHECK(warp.run(slowStep, now, 0.0105) == 11);
    }
    CHECK(warp.achieved() == doctest::Approx(11.0).epsilon(0.01));
    CHECK(warp.rate() == TimeWarp::RATES[TimeWarp::RAILS_LEVEL - 1]);
}

TEST_CASE("Warping a coasting orbit lands in the same place as stepping it one tick at a time")
{
    const PartCatalog catalog = PartCatalog::standard();
    CircularSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const double radius = system.body(earth).radius + 50.0e3;
    Rocket normal;
    normal.setVehicle(makeVehicle(defaultRocket(catalog)));
    normal.place(earth, { radius, 0.0, 0.0 }, { 0.0, 0.0, -std::sqrt(system.body(earth).mu / radius) });
    Rocket warped = normal;

    const double dt = 1.0 / 50.0;
    double normalTime = 0.0;
    for (int i = 0; i < 100 * 50; i++)
    {
        normal.step(dt, system, normalTime);
        normalTime += dt;
    }
    TimeWarp warp;
    warp.setLevel(5);
    double warpedTime = 0.0;
    for (int tick = 0; tick < 50; tick++)
    {
        warp.run(
            [&]
            {
                warped.step(dt, system, warpedTime);
                warpedTime += dt;
            },
            frozen, 1.0);
    }
    CHECK(warpedTime == doctest::Approx(normalTime));
    CHECK((warped.position() - normal.position()).length() < 1e-6);
}

TEST_CASE("Seconds of fuel count every engine drawing on a section, and stretch as the throttle comes down")
{
    const PartCatalog catalog = PartCatalog::standard();
    Vehicle vehicle = makeVehicle(twoStageRocket(catalog));
    CHECK(std::isinf(secondsOfFuel(vehicle, 1.0)));
    fireNextStage(vehicle);
    PartIndex lifter = NO_PART;
    for (PartIndex i = 0; i < vehicle.design.partCount(); i++)
    {
        if (vehicle.lit[i])
        {
            lifter = i;
        }
    }
    REQUIRE(lifter != NO_PART);
    const EngineOutput output = engineOutput(*vehicle.design.part(lifter).pDefinition, 1.0);
    const double flow = output.thrust / (output.isp * STANDARD_GRAVITY);
    const double full = secondsOfFuel(vehicle, 1.0);
    CHECK(full == doctest::Approx(sectionFuel(vehicle, vehicle.sections[lifter]) / flow));
    vehicle.throttle = 0.5;
    CHECK(secondsOfFuel(vehicle, 1.0) == doctest::Approx(full * 2.0));
    vehicle.throttle = 0.0;
    CHECK(std::isinf(secondsOfFuel(vehicle, 1.0)));
}

TEST_CASE("A hold drops warp to real time and keeps it there until lifted, and ends a tick early")
{
    TimeWarp warp;
    warp.setLevel(5);
    warp.setHeld(true);
    CHECK(warp.rate() == 1);
    warp.faster();
    warp.setLevel(4);
    CHECK(warp.rate() == 1);
    warp.setHeld(false);
    CHECK(warp.rate() == 1);
    warp.faster();
    CHECK(warp.rate() == TimeWarp::RATES[1]);

    warp.setLevel(5);
    int steps = 0;
    const int ran = warp.run(
        [&]
        {
            steps++;
            warp.setHeld(steps >= 30);
        },
        frozen, 1.0);
    CHECK(ran == 30);
    CHECK(warp.rate() == 1);
}

TEST_CASE("Warping through a burn drops to real time ten seconds before the tank runs dry, and lets go once it has")
{
    const PartCatalog catalog = PartCatalog::standard();
    CircularSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const double radius = system.body(earth).radius + 100.0e3;
    Rocket rocket;
    rocket.setVehicle(makeVehicle(twoStageRocket(catalog)));
    rocket.place(earth, { radius, 0.0, 0.0 }, { 0.0, 0.0, -std::sqrt(system.body(earth).mu / radius) });
    rocket.fireNextStage();

    const double dt = 1.0 / 50.0;
    double time = 0.0;
    TimeWarp warp;
    warp.setLevel(5);
    auto step = [&]
    {
        rocket.step(dt, system, time);
        time += dt;
        warp.setHeld(secondsOfFuel(rocket.vehicle(), rocket.pressure()) < 10.0);
    };
    while (!warp.held() && time < 600.0)
    {
        warp.run(step, frozen, 1.0);
    }
    REQUIRE(warp.held());
    CHECK(warp.rate() == 1);
    const double left = secondsOfFuel(rocket.vehicle(), rocket.pressure());
    CHECK(left < 10.0);
    CHECK(left > 10.0 - dt * 2.0);

    // At real time it burns down the last ten seconds, then the hold lifts with the tank empty
    int ticks = 0;
    while (warp.held() && ticks < 50 * 20)
    {
        warp.run(step, frozen, 1.0);
        ticks++;
    }
    CHECK_FALSE(warp.held());
    CHECK(ticks == doctest::Approx(left * 50.0).epsilon(0.02));
    CHECK(std::isinf(secondsOfFuel(rocket.vehicle(), rocket.pressure())));
}

TEST_CASE("The rails rates only open while allowed, and losing it drops warp to the fastest physics rate")
{
    TimeWarp warp;
    warp.setRailsAllowed(false);
    for (int i = 0; i < 20; i++)
    {
        warp.faster();
    }
    CHECK(warp.level() == TimeWarp::RAILS_LEVEL - 1);
    CHECK_FALSE(warp.onRails());

    warp.setRailsAllowed(true);
    warp.faster();
    CHECK(warp.onRails());
    CHECK(warp.rate() == TimeWarp::RATES[TimeWarp::RAILS_LEVEL]);
    warp.setLevel((int)TimeWarp::RATES.size() - 1);
    CHECK(warp.rate() >= 100000);

    warp.setRailsAllowed(false);
    CHECK_FALSE(warp.onRails());
    CHECK(warp.rate() == TimeWarp::RATES[TimeWarp::RAILS_LEVEL - 1]);
}

TEST_CASE("Coasting on rails follows the same orbit as physics steps")
{
    const PartCatalog catalog = PartCatalog::standard();
    CircularSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const double radius = system.body(earth).radius + 200.0e3;
    Rocket stepped;
    stepped.setVehicle(makeVehicle(defaultRocket(catalog)));
    stepped.place(earth, { radius, 0.0, 0.0 }, { 0.0, 100.0, -std::sqrt(system.body(earth).mu / radius) * 1.1 });
    Rocket coasted = stepped;

    const double dt = 1.0 / 50.0;
    double time = 0.0;
    for (int i = 0; i < 600 * 50; i++)
    {
        stepped.step(dt, system, time);
        time += dt;
    }
    for (int hop = 0; hop < 30; hop++)
    {
        REQUIRE(coasted.coast(20.0, system, hop * 20.0, 0.0));
    }
    CHECK((coasted.position() - stepped.position()).length() < RAILS_TOLERANCE);
    CHECK((coasted.velocity() - stepped.velocity()).length() < 0.2);
    CHECK(coasted.spin().length() == 0.0);
}

TEST_CASE("Coasting on rails won't go below the floor, and leaves the rocket where it was")
{
    CircularSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const double radius = system.body(earth).radius + 50.0e3;
    Rocket rocket;
    rocket.place(earth, { radius, 0.0, 0.0 }, { 0.0, 0.0, -1000.0 }); // far too slow to stay up

    CHECK(rocket.coast(1.0, system, 0.0, 10.0e3));
    const Vec3d before = rocket.position();
    CHECK_FALSE(rocket.coast(300.0, system, 1.0, 10.0e3));
    CHECK(rocket.position() == before);
}

TEST_CASE("Coasting on rails into the Moon's sphere of influence switches reference without the true motion jumping")
{
    CircularSolarSystem system;
    const BodyId earth = system.findBody("Earth");
    const BodyId moon = system.findBody("Moon");
    const double time = 7.0e5;
    const Vec3d moonFromEarth = system.positionAt(moon, time) - system.positionAt(earth, time);
    const double moonSoi = system.body(moon).sphereOfInfluence;
    const Vec3d start = moonFromEarth - moonFromEarth.normalized() * (moonSoi + 1000.0);
    const Vec3d velocity = system.velocityAt(moon, time) - system.velocityAt(earth, time) + moonFromEarth.normalized() * 500.0;

    Rocket rocket;
    rocket.place(earth, start, velocity);
    REQUIRE(rocket.coast(20.0, system, time, 0.0));
    CHECK(rocket.reference() == moon);

    // Back on Earth's terms, it's where following Earth's gravity alone would have put it
    Vec3d expected;
    Vec3d expectedVelocity;
    REQUIRE(propagate(start, velocity, system.body(earth).mu, 20.0, expected, expectedVelocity));
    const Vec3d onEarthTerms = rocket.absolutePosition(system, time + 20.0) - system.positionAt(earth, time + 20.0);
    CHECK((onEarthTerms - expected).length() < 1.0e-3);
}
