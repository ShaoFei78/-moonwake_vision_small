// 相机像素→方位角/距离 测试
#include "boat_camera.hpp"

#include <cstdio>

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond)                                                    \
    do {                                                               \
        if (cond) {                                                    \
            ++g_pass;                                                  \
        } else {                                                       \
            ++g_fail;                                                  \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
        }                                                              \
    } while (0)

int main()
{
    boat::CameraModel cam;
    cam.width = 320;
    cam.horizontal_fov_deg = 60.0f;

    const float f = cam.focal_px();  // 160 / tan(30°) = 277.128
    CHECK(f > 277.0f && f < 277.3f);
    CHECK(cam.bearing_ddeg(160) == 0);
    CHECK(cam.bearing_ddeg(240) == 161);    // atan(80/277.1)=16.10°
    CHECK(cam.bearing_ddeg(80) == -161);
    CHECK(cam.bearing_ddeg(0) == -300);     // 边缘约 -30°
    CHECK(cam.bearing_ddeg(320) == 300);

    // 直接给焦距（不依赖 FOV）
    cam.focal_length_px = 320.0f;
    CHECK(cam.bearing_ddeg(240) == 140);    // atan(80/320)=14.04°
    cam.focal_length_px = 0.0f;

    // 镜像
    cam.flip_horizontal = true;
    CHECK(cam.bearing_ddeg(240) == -161);
    CHECK(cam.bearing_ddeg(80) == 161);
    cam.flip_horizontal = false;

    // 距离：f=277.128，目标高 30cm，框高 60px → 277.128*30/60=138.56 → 139cm
    cam.object_height_cm = 30.0f;
    CHECK(cam.distance_cm(60) == 139);
    CHECK(cam.distance_cm(30) == 277);
    CHECK(cam.distance_cm(0) == 0xFFFF);
    cam.object_height_cm = 0.0f;
    CHECK(cam.distance_cm(60) == 0xFFFF);

    // 无效参数
    boat::CameraModel bad;
    bad.width = 0;
    CHECK(bad.bearing_ddeg(0) == 0);
    CHECK(bad.distance_cm(60) == 0xFFFF);

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
