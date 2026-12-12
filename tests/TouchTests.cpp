#include <doctest/doctest.h>

#include <vector>

#include <engine/Touch.h>

namespace
{
    constexpr double FRAME = 1.0 / 60.0;

    // Holds the same fingers for a number of frames
    void hold(engine::Touch& touch, const std::vector<engine::Touch::Contact>& contacts, int frames)
    {
        for (int i = 0; i < frames; i++)
        {
            touch.update(contacts, FRAME);
        }
    }
}

TEST_CASE("A quick tap points first, then clicks once, then goes away")
{
    engine::Touch touch;
    touch.update({ { 1, { 100.0f, 50.0f } } }, FRAME);
    CHECK(touch.pointer().visible);
    CHECK_FALSE(touch.pointer().down);

    touch.update({}, FRAME);
    CHECK(touch.pointer().down);
    CHECK(touch.pointer().position.x == doctest::Approx(100.0f));

    touch.update({}, FRAME);
    CHECK(touch.pointer().visible);
    CHECK_FALSE(touch.pointer().down);
    touch.update({}, FRAME);
    CHECK_FALSE(touch.pointer().visible);
}

TEST_CASE("A drag presses where the finger landed and then follows it")
{
    engine::Touch touch;
    touch.update({ { 1, { 100.0f, 50.0f } } }, FRAME);
    touch.update({ { 1, { 130.0f, 50.0f } } }, FRAME);
    CHECK(touch.pointer().down);
    CHECK(touch.pointer().position.x == doctest::Approx(100.0f));
    CHECK(touch.drag().x == doctest::Approx(0.0f));

    touch.update({ { 1, { 140.0f, 50.0f } } }, FRAME);
    CHECK(touch.pointer().position.x == doctest::Approx(140.0f));
    CHECK(touch.drag().x == doctest::Approx(40.0f));
    touch.update({}, FRAME);
    CHECK_FALSE(touch.pointer().down);
    CHECK(touch.pointer().position.x == doctest::Approx(140.0f));
}

TEST_CASE("Two fingers pinch and slide without ever pressing")
{
    engine::Touch touch;
    touch.update({ { 1, { 100.0f, 100.0f } } }, FRAME);
    touch.update({ { 1, { 100.0f, 100.0f } }, { 2, { 200.0f, 100.0f } } }, FRAME);
    CHECK(touch.pinch() == doctest::Approx(1.0f));
    touch.update({ { 1, { 100.0f, 110.0f } }, { 2, { 300.0f, 110.0f } } }, FRAME);
    CHECK(touch.pinch() == doctest::Approx(2.0f));
    CHECK(touch.slide().y == doctest::Approx(10.0f));
    CHECK_FALSE(touch.pointer().down);

    // The finger left behind doesn't turn into a press
    for (int i = 0; i < 20; i++)
    {
        touch.update({ { 2, { 300.0f, 110.0f } } }, FRAME);
        CHECK_FALSE(touch.pointer().down);
    }
}

TEST_CASE("Controls are held separately, and leave the mouse to the next finger")
{
    engine::Touch touch;
    touch.addZone(0, { 0.0f, 0.0f, 50.0f, 50.0f });
    touch.addZone(1, { 100.0f, 0.0f, 50.0f, 50.0f });
    touch.update({ { 1, { 10.0f, 10.0f } }, { 2, { 110.0f, 10.0f } } }, FRAME);
    REQUIRE(touch.inZone(0) != nullptr);
    REQUIRE(touch.inZone(1) != nullptr);
    CHECK_FALSE(touch.pointer().visible);

    // A finger keeps its control after sliding off it, and a third one drags the view
    const engine::Touch::Contact stick = { 1, { 80.0f, 90.0f } };
    hold(touch, { stick, { 3, { 300.0f, 200.0f } } }, 10);
    REQUIRE(touch.inZone(0) != nullptr);
    CHECK(touch.inZone(0)->start.x == doctest::Approx(10.0f));
    CHECK(touch.inZone(0)->position.x == doctest::Approx(80.0f));
    CHECK(touch.inZone(1) == nullptr);
    CHECK(touch.pointer().down);
    touch.update({ stick, { 3, { 320.0f, 200.0f } } }, FRAME);
    CHECK(touch.drag().x == doctest::Approx(20.0f));
    CHECK(touch.pinch() == doctest::Approx(1.0f));
}
