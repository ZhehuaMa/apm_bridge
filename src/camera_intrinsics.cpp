#include "camera_intrinsics.h"

#include <rclcpp/rclcpp.hpp>

namespace apm_bridge
{
    namespace
    {
        void logNotes(rclcpp::Node &node, const CameraIntrinsicsNotes &n)
        {
            if (n.skew_ignored)
                RCLCPP_WARN(node.get_logger(),
                            "camera.intrinsics skew K(0,1)=%.3f ignored (skew-free pinhole assumed)", n.skew);
            if (n.last_row_ignored)
                RCLCPP_WARN(node.get_logger(),
                            "camera.intrinsics last row must be [0 0 1]; got [%.3f %.3f %.3f] (ignored)",
                            n.last_row[0], n.last_row[1], n.last_row[2]);
            if (n.overridden_fov_deg > 0.0)
                RCLCPP_INFO(node.get_logger(), "camera.intrinsics set -> overriding camera.fov_deg=%.1f",
                            n.overridden_fov_deg);
        }
    }

    void declareCameraParameters(rclcpp::Node &node)
    {
        if (!node.has_parameter("camera.width_px"))
            node.declare_parameter<int>("camera.width_px", 640);
        if (!node.has_parameter("camera.height_px"))
            node.declare_parameter<int>("camera.height_px", 480);
        if (!node.has_parameter("camera.fov_deg"))
            node.declare_parameter<double>("camera.fov_deg", 0.0);
        if (!node.has_parameter("camera.intrinsics"))
            node.declare_parameter<std::vector<double>>("camera.intrinsics", std::vector<double>{});
    }

    CameraIntrinsics cameraIntrinsicsFromParameters(rclcpp::Node &node)
    {
        declareCameraParameters(node);
        CameraIntrinsicsNotes notes;
        CameraIntrinsics c;
        try {
            c = resolveCameraIntrinsics(node.get_parameter("camera.width_px").as_int(),
                                        node.get_parameter("camera.height_px").as_int(),
                                        node.get_parameter("camera.fov_deg").as_double(),
                                        node.get_parameter("camera.intrinsics").as_double_array(), &notes);
        }
        catch (...) {
            logNotes(node, notes);   // what was ignored is logged also when the matrix is then refused
            throw;
        }
        logNotes(node, notes);
        RCLCPP_INFO(node.get_logger(), "Camera intrinsics (%s): fx=%.1f fy=%.1f cx=%.1f cy=%.1f (%dx%d)",
                    c.from_matrix ? "intrinsics matrix" : "fov_deg", c.fx, c.fy, c.cx, c.cy,
                    c.width_px, c.height_px);
        return c;
    }
}
