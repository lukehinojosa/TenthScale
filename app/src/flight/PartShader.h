#pragma once

#include <raylib.h>

#include <engine/Lighting.h>

namespace tenth
{
    // What a shiny rocket mirrors: the sky above and the ground below
    struct Surroundings
    {
        Vector3 up = { 0.0f, 1.0f, 0.0f };
        Vector3 sky{};
        Vector3 ground{};
    };

    // Draws rocket parts in their painted and bare metal finishes, lit by a Lighting's lights
    class PartShader
    {
    public:
        bool init();
        void unload();

        // Parts drawn with drawFinishedPart or drawDesign between these get their finishes
        void begin(const engine::Lighting& lighting, const Camera3D& camera, const Surroundings& surroundings);
        void end();

    private:
        Shader mShader{};
    };
}
