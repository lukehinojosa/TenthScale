#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include <flight/Forest.h>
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
}

TEST_CASE("Trees grow on dry ground round the site, clear of the pad and standing on the surface")
{
    const SurfaceFrame site = testSite();
    const std::vector<Tree> trees = plantForest(site, RADIUS, REACH, CLEAR, [](const Vec3d&) { return true; });
    REQUIRE(trees.size() > 100);
    const Vec3d centre = { 0.0, -RADIUS, 0.0 };
    for (const Tree& tree : trees)
    {
        const double along = std::hypot(tree.base.x, tree.base.z);
        CHECK(along >= CLEAR * 0.99);
        CHECK(along <= REACH * 1.01);
        CHECK((tree.base - centre).length() == doctest::Approx(RADIUS).epsilon(1e-9));
        CHECK((tree.up - (tree.base - centre).normalized()).length() < 1e-9);
        CHECK(tree.height >= 0.0);
        CHECK(tree.height < 25.0);
    }
}

TEST_CASE("The same site always grows the same forest")
{
    const auto everywhere = [](const Vec3d&) { return true; };
    const std::vector<Tree> first = plantForest(testSite(), RADIUS, REACH, CLEAR, everywhere);
    const std::vector<Tree> second = plantForest(testSite(), RADIUS, REACH, CLEAR, everywhere);
    REQUIRE(first.size() == second.size());
    CHECK((first.front().base - second.front().base).length() == 0.0);
    CHECK(first.back().height == second.back().height);
}

TEST_CASE("No tree stands where it can't grow")
{
    const SurfaceFrame site = testSite();
    CHECK(plantForest(site, RADIUS, REACH, CLEAR, [](const Vec3d&) { return false; }).empty());

    // Only the ground east of the site is dry
    const auto eastOnly = [&](const Vec3d& onBody) { return site.toLocal(onBody).x > 0.0; };
    const std::vector<Tree> trees = plantForest(site, RADIUS, REACH, CLEAR, eastOnly);
    REQUIRE(!trees.empty());
    for (const Tree& tree : trees)
    {
        CHECK(tree.base.x > 0.0);
    }
}

TEST_CASE("A water map reads wet over the sea and dry well inland")
{
    // The east half of the map is sea
    Image map = GenImageColor(64, 32, BLACK);
    ImageDrawRectangle(&map, 32, 0, 32, 32, WHITE);
    const Wetness wetness = waterMapWetness(map);
    UnloadImage(map);

    CHECK(wetness(SurfaceFrame::direction(0.0, 1.5) * RADIUS) == doctest::Approx(1.0));
    CHECK(wetness(SurfaceFrame::direction(0.0, -1.5) * RADIUS) == doctest::Approx(0.0));
}

TEST_CASE("Moving the site keeps every tree it still reaches where it was")
{
    const SurfaceFrame first = testSite();
    const SurfaceFrame second = SurfaceFrame::below(first.origin + first.east * 1200.0, RADIUS);
    const auto everywhere = [](const Vec3d&) { return true; };
    const std::vector<Tree> before = plantForest(first, RADIUS, REACH, 0.0, everywhere);
    const std::vector<Tree> after = plantForest(second, RADIUS, REACH, 0.0, everywhere);

    std::vector<Vec3d> moved;
    for (const Tree& tree : after)
    {
        moved.push_back(second.origin + second.toBody(tree.base));
    }
    int shared = 0;
    for (const Tree& tree : before)
    {
        const Vec3d onBody = first.origin + first.toBody(tree.base);
        const Vec3d there = second.toLocal(onBody);
        if (std::hypot(there.x, there.z) > REACH * 0.98)
        {
            continue;
        }
        shared++;
        bool found = false;
        for (const Vec3d& other : moved)
        {
            found = found || (other - onBody).length() < 1e-6;
        }
        CHECK(found);
    }
    CHECK(shared > 50);
}
