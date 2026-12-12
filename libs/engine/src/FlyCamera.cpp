#include "engine/FlyCamera.h"

#include <cmath>

#include <imgui.h>

#include "engine/Touch.h"

namespace engine
{
    namespace
    {
        constexpr float TOUCH_REACH = 6.0f; // seconds of flying that a slide across TOUCH_SPAN covers
        constexpr float TOUCH_SPAN = 400.0f; // GUI units
    }

    void FlyCamera::update(Camera3D& camera, float dt)
    {
        bool imguiOwnsMouse = ImGui::GetCurrentContext() != nullptr && ImGui::GetIO().WantCaptureMouse;
        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) && !imguiOwnsMouse)
        {
            DisableCursor();
        }
        if (IsMouseButtonReleased(MOUSE_BUTTON_RIGHT))
        {
            EnableCursor();
        }

        // One finger looks round, two pinched apart fly forward, and two sliding together carry the view with them
        if (!imguiOwnsMouse)
        {
            const Vector2 look = touch().drag();
            const Vector2 slide = touch().slide();
            const float reach = moveSpeed * TOUCH_REACH;
            const Vector3 movement = { std::log(touch().pinch()) * reach * 2.0f, -slide.x / TOUCH_SPAN * reach, slide.y / TOUCH_SPAN * reach };
            UpdateCameraPro(&camera, movement, { -look.x * lookSensitivity, -look.y * lookSensitivity, 0.0f }, 0.0f);
        }
        if (!IsCursorHidden())
        {
            return;
        }

        float forward = (float)IsKeyDown(KEY_W) - (float)IsKeyDown(KEY_S);
        float right = (float)IsKeyDown(KEY_D) - (float)IsKeyDown(KEY_A);
        float up = (float)IsKeyDown(KEY_E) - (float)IsKeyDown(KEY_Q);

        float step = moveSpeed * dt;
        if (IsKeyDown(KEY_LEFT_SHIFT))
        {
            step *= sprintMultiplier;
        }

        Vector2 mouseDelta = GetMouseDelta();
        Vector3 movement = { forward * step, right * step, up * step };
        Vector3 rotation = { mouseDelta.x * lookSensitivity, mouseDelta.y * lookSensitivity, 0.0f };

        // UpdateCameraPro wants movement as (forward, right, up) and rotation as (yaw, pitch, roll)
        UpdateCameraPro(&camera, movement, rotation, -GetMouseWheelMove());
    }
}
