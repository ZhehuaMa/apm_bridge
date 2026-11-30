// Camera intrinsics from drone_interceptor's camera.* parameters (include/camera_intrinsics.h).
// The rules are drone_interceptor's (resolve_camera_intrinsics); this pins each of them to the
// value or the error the interceptor node produces for the same input.
//
// g++ -std=c++17 -O1 -Wall -Wextra -Werror -I include test/camera_intrinsics_test.cpp -o /tmp/cit && /tmp/cit
#include "camera_intrinsics.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
    int checks = 0;
    int failures = 0;

    void check(bool condition, const char *message)
    {
        ++checks;
        if (!condition) {
            ++failures;
            std::printf("FAIL: %s\n", message);
        }
    }

    bool close(double actual, double expected, double tolerance = 1e-12)
    {
        return std::abs(actual - expected) <= tolerance * std::max(1.0, std::abs(expected));
    }

    using apm_bridge::CameraIntrinsics;
    using apm_bridge::CameraIntrinsicsNotes;

    CameraIntrinsics resolve(int width, int height, double fov_deg, std::vector<double> K = {},
                             CameraIntrinsicsNotes *notes = nullptr)
    {
        return apm_bridge::resolveCameraIntrinsics(width, height, fov_deg, K, notes);
    }

    // -> the text of the std::invalid_argument, or "" when none was thrown
    std::string refusal(int width, int height, double fov_deg, std::vector<double> K = {})
    {
        try {
            const CameraIntrinsics c = resolve(width, height, fov_deg, K);
            (void)c;
        }
        catch (const std::invalid_argument &error) {
            return error.what();
        }
        return "";
    }

    const double NAN_ = std::numeric_limits<double>::quiet_NaN();
    const double AIRSIM_FX = 768.0 / std::tan(36.0 * M_PI / 180.0);      // 1536 px at 72 deg
    const std::vector<double> REAL_K = {1098.3981693, 0.0, 480.0, 0.0, 1098.3981693, 480.0, 0.0, 0.0, 1.0};

    void testFromFov()
    {
        CameraIntrinsicsNotes notes;
        const CameraIntrinsics c = resolve(1536, 960, 72.0, {}, &notes);
        check(close(c.fx, AIRSIM_FX, 1e-15) && close(c.fy, AIRSIM_FX, 1e-15), "72 deg over 1536 px: fx = fy = 768 / tan(36 deg)");
        check(c.cx == 768.0 && c.cy == 480.0, "principal point at the image centre");
        check(c.width_px == 1536 && c.height_px == 960, "image size kept");
        check(!c.from_matrix, "resolved from fov_deg");
        check(!notes.skew_ignored && !notes.last_row_ignored && notes.overridden_fov_deg == 0.0, "nothing to note");
        // An odd size: the interceptor's formula, written independently (half the FoV in radians)
        const CameraIntrinsics odd = resolve(1001, 333, 47.3);
        check(close(odd.fx, 500.5 / std::tan(0.5 * 47.3 * M_PI / 180.0), 1e-15), "fx = (W/2) / tan(fov/2) for any size");
        check(odd.cx == 500.5 && odd.cy == 166.5, "centre = W/2, H/2 (not rounded)");
        check(close(odd.fy, odd.fx, 0.0), "square pixels: fy = fx");
        check(refusal(1536, 960, 179.9) == "" && close(resolve(1536, 960, 179.9).fx, 768.0 / std::tan(89.95 * M_PI / 180.0), 1e-9),
              "a FoV just under 180 deg is accepted");
    }

    void testFromMatrix()
    {
        CameraIntrinsicsNotes notes;
        const CameraIntrinsics c = resolve(960, 960, 0.0, REAL_K, &notes);
        check(c.fx == 1098.3981693 && c.fy == 1098.3981693 && c.cx == 480.0 && c.cy == 480.0,
              "the K matrix is used directly");
        check(c.from_matrix, "resolved from the matrix");
        check(notes.overridden_fov_deg == 0.0 && !notes.skew_ignored && !notes.last_row_ignored,
              "no FoV to override, nothing ignored");
        const CameraIntrinsics anisotropic = resolve(1536, 960, 0.0, {600.0, 0.0, 700.5, 0.0, 300.0, 500.25, 0.0, 0.0, 1.0});
        check(anisotropic.fx == 600.0 && anisotropic.fy == 300.0 && anisotropic.cx == 700.5 && anisotropic.cy == 500.25,
              "fx != fy and an off-centre principal point pass as given");
    }

    void testPrecedence()
    {
        CameraIntrinsicsNotes notes;
        const CameraIntrinsics c = resolve(1536, 960, 72.0, {800.0, 0.0, 768.0, 0.0, 810.0, 480.0, 0.0, 0.0, 1.0}, &notes);
        check(c.fx == 800.0 && c.fy == 810.0 && c.from_matrix, "with both set the matrix wins over fov_deg");
        check(notes.overridden_fov_deg == 72.0, "the valid FoV it replaced is reported");
        // A matrix that is then refused still reports the FoV it was about to replace
        CameraIntrinsicsNotes failed;
        bool threw = false;
        try {
            resolve(1536, 960, 72.0, {800.0, 0.0, 768.0, 0.0, 0.0, 480.0, 0.0, 0.0, 1.0}, &failed);
        }
        catch (const std::invalid_argument &) { threw = true; }
        check(threw && failed.overridden_fov_deg == 0.0, "a refused matrix does not count as overriding the FoV");
    }

    void testIgnoredEntries()
    {
        CameraIntrinsicsNotes notes;
        const CameraIntrinsics c = resolve(1536, 960, 0.0, {800.0, 0.5, 768.0, 0.0, 810.0, 480.0, 0.0, 0.002, 0.999}, &notes);
        check(c.fx == 800.0 && c.fy == 810.0 && c.cx == 768.0 && c.cy == 480.0, "skew and last row do not touch fx/fy/cx/cy");
        check(notes.skew_ignored && notes.skew == 0.5, "a nonzero skew entry is reported as ignored");
        check(notes.last_row_ignored && notes.last_row[0] == 0.0 && notes.last_row[1] == 0.002 && close(notes.last_row[2], 0.999, 1e-15),
              "a last row other than [0 0 1] is reported as ignored");
        notes = CameraIntrinsicsNotes();
        resolve(1536, 960, 0.0, {800.0, 1e-10, 768.0, 0.0, 810.0, 480.0, 0.0, 0.0, 1.0 + 1e-10}, &notes);
        check(!notes.skew_ignored && !notes.last_row_ignored, "entries within 1e-9 of the pinhole values are not reported");
        notes = CameraIntrinsicsNotes();
        resolve(1536, 960, 0.0, {800.0, -2e-9, 768.0, 0.0, 810.0, 480.0, -1e-9, 0.0, 1.0}, &notes);
        check(notes.skew_ignored && !notes.last_row_ignored, "the tolerance is absolute: |entry| > 1e-9");
        // notes may be omitted
        check(resolve(1536, 960, 0.0, {800.0, 0.5, 768.0, 0.0, 810.0, 480.0, 0.0, 0.0, 1.0}).fx == 800.0, "notes are optional");
    }

    void testRefusals()
    {
        const char *size = "camera.width_px and camera.height_px must be positive";
        const char *nine = "camera.intrinsics must be the 9-element row-major K matrix [fx 0 cx; 0 fy cy; 0 0 1]";
        const char *focal = "camera.intrinsics fx/fy must be finite and positive";
        const char *centre = "camera.intrinsics cx/cy must be finite and inside the image";
        const char *unresolved = "camera intrinsics unresolved: set camera.fov_deg to a horizontal FOV in (0,180) or "
                                 "camera.intrinsics to the 9-element row-major K matrix [fx 0 cx; 0 fy cy; 0 0 1]";
        check(refusal(0, 960, 72.0) == size, "width 0");
        check(refusal(1536, -1, 72.0) == size, "height negative");
        check(refusal(0, 960, 0.0, REAL_K) == size, "the image size is checked before the matrix");

        check(refusal(960, 960, 0.0, {1000.0, 0.0, 480.0, 0.0, 1000.0, 480.0, 0.0, 0.0}) == nine, "8 entries");
        check(refusal(960, 960, 72.0, {1000.0, 0.0, 480.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0, 0.0}) == nine,
              "10 entries, although a valid FoV is set too: the matrix is never silently dropped");
        check(refusal(960, 960, 0.0, {0.0, 0.0, 480.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0}) == focal, "fx = 0");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 480.0, 0.0, -5.0, 480.0, 0.0, 0.0, 1.0}) == focal, "fy negative");
        check(refusal(960, 960, 0.0, {NAN_, 0.0, 480.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0}) == focal, "fx NaN");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 480.0, 0.0, std::numeric_limits<double>::infinity(), 480.0, 0.0, 0.0, 1.0}) == focal,
              "fy infinite");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 0.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0}) == centre, "cx = 0");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 960.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0}) == centre, "cx = width");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 961.5, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0}) == centre, "cx outside the image");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 480.0, 0.0, 1000.0, 960.0, 0.0, 0.0, 1.0}) == centre, "cy = height");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 480.0, 0.0, 1000.0, NAN_, 0.0, 0.0, 1.0}) == centre, "cy NaN");
        check(refusal(960, 960, 0.0, {1000.0, 0.0, 959.5, 0.0, 1000.0, 0.5, 0.0, 0.0, 1.0}) == "", "just inside the image is accepted");

        check(refusal(1536, 960, 0.0) == unresolved, "nothing set");
        check(refusal(1536, 960, 180.0) == unresolved, "FoV = 180");
        check(refusal(1536, 960, -5.0) == unresolved, "FoV negative");
        check(refusal(1536, 960, NAN_) == unresolved, "FoV NaN");
        // Only std::invalid_argument: callers catch exactly that when they refuse to start
        bool other = false;
        try {
            resolve(1536, 960, 0.0);
        }
        catch (const std::invalid_argument &) {
        }
        catch (...) {
            other = true;
        }
        check(!other, "an unresolved configuration throws std::invalid_argument and nothing else");
    }
}

int main()
{
    testFromFov();
    testFromMatrix();
    testPrecedence();
    testIgnoredEntries();
    testRefusals();
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
