#pragma once

#include <vector>

#include <raylib.h>

#include "shared/Vec3d.h"

namespace tenth
{
    // A flyweight: one shared mesh drawn many times in one call, each copy bringing only its own placing
    class InstancedShape
    {
    public:
        void load(Mesh shape); // takes the mesh over, freeing it on unload
        void unload();

        // Replaces every copy with these placings, 16 floats each, read by the shader's attribute at location and
        // the three after it
        void fill(int location, const std::vector<float>& placings);
        int count() const { return mCount; }

        // Draws every copy, with the shader already in use
        void draw() const;

    private:
        Mesh mShape{};
        unsigned int mInstances = 0;
        int mCount = 0;
    };

    // A placing as the shaders read it, column by column: the copy's own x, y, and z axes, scaled, and its base, with
    // a spare number tucked in a corner the shader zeroes before use
    void appendPlacing(std::vector<float>& to, const Vec3d& x, const Vec3d& y, const Vec3d& z, const Vec3d& base, float spare);

    // Uploads a shape built in plain arrays, handing raylib copies it can free itself
    Mesh uploadShape(const std::vector<float>& positions, const std::vector<float>& normals, const std::vector<unsigned char>& colors,
                     const std::vector<unsigned short>& indices);

    // Starts drawing copies placed by placed, on top of whatever transform is current, with shader; ended by
    // endInstanced
    void beginInstanced(Shader shader, const Matrix& placed);
    void endInstanced();
}
