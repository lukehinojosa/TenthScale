// A video frame put back together from its brightness and its two colour planes
in vec2 fragTexCoord;
in vec4 fragColor;

uniform sampler2D texture0; // brightness
uniform sampler2D texture1; // how blue
uniform sampler2D texture2; // how red

out vec4 finalColor;

void main()
{
    float luma = (texture(texture0, fragTexCoord).r - 16.0 / 255.0) * 1.16438;
    float blue = texture(texture1, fragTexCoord).r - 0.5;
    float red = texture(texture2, fragTexCoord).r - 0.5;
    vec3 color = vec3(luma + 1.59603 * red, luma - 0.39176 * blue - 0.81297 * red, luma + 2.01723 * blue);
    finalColor = vec4(clamp(color, 0.0, 1.0), 1.0) * fragColor;
}
