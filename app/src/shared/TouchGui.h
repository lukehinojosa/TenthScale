#pragma once

namespace tenth
{
    // Whether to explain the last ImGui item: pointing at it with a mouse, or holding a finger on it
    bool wantsHint();

    // Spaces ImGui's widgets out for fingers on a phone, until it goes out of scope
    class TouchStyle
    {
    public:
        TouchStyle();
        ~TouchStyle();
        TouchStyle(const TouchStyle&) = delete;
        TouchStyle& operator=(const TouchStyle&) = delete;

    private:
        int mPushed = 0;
    };

    // Scrolls the current ImGui window with a finger dragged over it. Over a button or row the drag belongs to that
    // item, unless overItems lets an up or down drag scroll there too.
    void scrollByTouch(bool overItems);
}
