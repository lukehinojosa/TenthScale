#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include <raylib.h>

#include <flight/City.h>
#include <flight/Globe.h>
#include <flight/SurfaceFrame.h>

using namespace tenth;

namespace
{
    constexpr double RADIUS = 637100.0;
    constexpr double REACH = 2000.0;
    constexpr double CLEAR = 250.0;

    SurfaceFrame testSite()
    {
        return SurfaceFrame::below(SurfaceFrame::direction(0.5, -1.4), RADIUS);
    }

    CityMap everywhere(double core)
    {
        return [core](const Vec3d&)
        {
            return Builtness{ 1.0, core };
        };
    }

    bool anywhere(const Vec3d&)
    {
        return true;
    }

    double tallest(const std::vector<Building>& buildings)
    {
        double most = 0.0;
        for (const Building& building : buildings)
        {
            most = std::max(most, building.height);
        }
        return most;
    }
}

TEST_CASE("Town fills with buildings standing upright on the surface, clear of the site's middle")
{
    const std::vector<Building> buildings = plantCity(testSite(), RADIUS, REACH, CLEAR, everywhere(0.0), anywhere);
    REQUIRE(buildings.size() > 500);
    const Vec3d centre = { 0.0, -RADIUS, 0.0 };
    for (const Building& building : buildings)
    {
        const double along = std::hypot(building.base.x, building.base.z);
        CHECK(along >= CLEAR * 0.99);
        CHECK(along <= REACH * 1.01);
        CHECK((building.base - centre).length() == doctest::Approx(RADIUS).epsilon(1e-9));
        CHECK((building.up - (building.base - centre).normalized()).length() < 1e-9);
        CHECK(building.width < 30.0);
        CHECK(building.depth < 30.0);
    }
}

TEST_CASE("Open country and unbuildable ground grow no buildings")
{
    const SurfaceFrame site = testSite();
    CHECK(plantCity(site, RADIUS, REACH, CLEAR, [](const Vec3d&) { return Builtness{}; }, anywhere).empty());
    CHECK(plantCity(site, RADIUS, REACH, CLEAR, everywhere(1.0), [](const Vec3d&) { return false; }).empty());

    const auto eastOnly = [&](const Vec3d& onBody) { return site.toLocal(onBody).x > 0.0; };
    const std::vector<Building> buildings = plantCity(site, RADIUS, REACH, CLEAR, everywhere(0.0), eastOnly);
    REQUIRE(!buildings.empty());
    for (const Building& building : buildings)
    {
        CHECK(building.base.x > 0.0);
    }
}

TEST_CASE("Towers only rise deep inside a city; its edges are houses")
{
    const SurfaceFrame site = testSite();
    CHECK(tallest(plantCity(site, RADIUS, 8000.0, CLEAR, everywhere(0.0), anywhere)) <= 13.0);
    CHECK(tallest(plantCity(site, RADIUS, 8000.0, CLEAR, everywhere(1.0), anywhere)) > 60.0);
}

TEST_CASE("Moving the site keeps every building it still reaches where it was")
{
    const SurfaceFrame first = testSite();
    const SurfaceFrame second = SurfaceFrame::below(first.origin + first.toBody({ 600.0, 0.0, 0.0 }), RADIUS);
    const std::vector<Building> before = plantCity(first, RADIUS, REACH, 0.0, everywhere(0.5), anywhere);
    const std::vector<Building> after = plantCity(second, RADIUS, REACH, 0.0, everywhere(0.5), anywhere);
    int matched = 0;
    for (const Building& building : before)
    {
        const Vec3d onBody = first.origin + first.toBody(building.base);
        if (std::hypot(second.toLocal(onBody).x, second.toLocal(onBody).z) > REACH * 0.5)
        {
            continue;
        }
        const auto same = std::find_if(after.begin(), after.end(),
                                       [&](const Building& other)
                                       {
                                           return (second.origin + second.toBody(other.base) - onBody).length() < 1e-3;
                                       });
        REQUIRE(same != after.end());
        CHECK(same->width == building.width);
        CHECK(same->heading == building.heading);
        matched++;
    }
    CHECK(matched > 100);
}

TEST_CASE("A night lights map is read as town where it glows, its middle deep inside")
{
    // The west half of the world lit, the east dark
    Image map = GenImageColor(256, 128, BLACK);
    ImageDrawRectangle(&map, 0, 0, 128, 128, WHITE);
    const CityMap cities = nightMapCities(map);
    UnloadImage(map);

    const Vec3d west = SurfaceFrame::direction(0.0, -1.6) * RADIUS;
    const Vec3d east = SurfaceFrame::direction(0.0, 1.6) * RADIUS;
    REQUIRE(mapSpot(west).x < 0.5);
    REQUIRE(mapSpot(east).x > 0.5);
    CHECK(cities(west).sprawl == doctest::Approx(1.0));
    CHECK(cities(west).core == doctest::Approx(1.0));
    CHECK(cities(east).sprawl == doctest::Approx(0.0));
    CHECK(cities(east).core == doctest::Approx(0.0));

    // Just inside the lit edge it's town, but not yet a city's middle
    const Vec3d edge = SurfaceFrame::direction(0.0, -0.05) * RADIUS;
    REQUIRE(mapSpot(edge).x < 0.5);
    CHECK(cities(edge).sprawl > 0.5);
    CHECK(cities(edge).core < 0.9);
}

TEST_CASE("Windows light the ground round their building, more round a lit tower than a house")
{
    const auto building = [](double x, double height)
    {
        Building b;
        b.base = { x, 0.0, 0.0 };
        b.width = 20.0;
        b.depth = 20.0;
        b.height = height;
        b.look = 0.5f;
        return b;
    };
    const int size = 200;
    const double reach = 500.0; // five metres a pixel
    const std::vector<float> glow = windowGlow({ building(-200.0, 8.0), building(200.0, 120.0) }, reach, size);
    const auto at = [&](double x, double z)
    {
        const int px = (int)((x + reach) / (2.0 * reach) * size);
        const int pz = (int)((z + reach) / (2.0 * reach) * size);
        return glow[(size_t)pz * size + px];
    };
    CHECK(at(-200.0, 15.0) > 0.0f);
    CHECK(at(200.0, 15.0) > at(-200.0, 15.0));
    CHECK(at(200.0, 15.0) < 1.0f);
    CHECK(at(0.0, 0.0) == 0.0f);
    CHECK(at(200.0, 30.0) < at(200.0, 15.0));
}
