#include <rclcpp/rclcpp.hpp>

#include <aruco_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <cmath>
#include <functional>
#include <memory>

using std::placeholders::_1;

class ArucoAdapterNode : public rclcpp::Node
{
public:

    ArucoAdapterNode()
    : Node("aruco_adapter_node")
    {
        // Declare parameters
        target_id_ = this->declare_parameter<int>(
            "target_id", 28
        );

        marker_offset_ = this->declare_parameter<double>(
            "marker_offset", 0.10
        );

        // Publisher: target pose
        target_pose_publisher_ =
            this->create_publisher<
                geometry_msgs::msg::PoseStamped
            >(
                "/target_pose",
                10
            );

        // Subscriber: ArUco detections
        marker_subscriber_ =
            this->create_subscription<
                aruco_msgs::msg::MarkerArray
            >(
                "/aruco_marker_publisher/markers",
                10,
                std::bind(
                    &ArucoAdapterNode::markerCallback,
                    this,
                    _1
                )
            );

        RCLCPP_INFO(
            this->get_logger(),
            "Adapter started: target_id=%d, offset=%.3f",
            target_id_,
            marker_offset_
        );
    }

private:

    void markerCallback(
        const aruco_msgs::msg::MarkerArray::SharedPtr msg
    )
    {
        for (const auto & marker : msg->markers)
        {
            // Select the target marker
            if (static_cast<int>(marker.id) != target_id_)
            {
                continue;
            }

            // Marker position and orientation
            const auto & marker_pose = marker.pose.pose;

            const auto & p = marker_pose.position;

            const auto & q = marker_pose.orientation;

            // Normalize quaternion
            double norm = std::sqrt(
                q.x*q.x +
                q.y*q.y +
                q.z*q.z +
                q.w*q.w
            );

            if (norm < 1e-9)
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Invalid marker orientation"
                );
                return;
            }

            double qx = q.x / norm;
            double qy = q.y / norm;
            double qz = q.z / norm;
            double qw = q.w / norm;

            // Marker Z-axis in reference coordinates
            double zx = 2.0 * (qx*qz + qw*qy);
            double zy = 2.0 * (qy*qz - qw*qx);
            double zz = 1.0 - 2.0 * (qx*qx + qy*qy);

            // Create target pose
            geometry_msgs::msg::PoseStamped target;

            target.header = marker.header;

            if (target.header.frame_id.empty())
            {
                target.header = msg->header;
            }

            if (target.header.frame_id.empty())
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Marker reference frame is empty"
                );
                return;
            }

            // Apply offset along marker Z-axis
            target.pose.position.x =
                p.x + marker_offset_ * zx;

            target.pose.position.y =
                p.y + marker_offset_ * zy;

            target.pose.position.z =
                p.z + marker_offset_ * zz;

            // Orientation: marker rotation * Rx(pi)
            target.pose.orientation.x = qw;
            target.pose.orientation.y = qz;
            target.pose.orientation.z = -qy;
            target.pose.orientation.w = -qx;

            // Publish target
            target_pose_publisher_->publish(target);

            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Marker %d -> Target: x=%.3f, y=%.3f, z=%.3f",
                target_id_,
                target.pose.position.x,
                target.pose.position.y,
                target.pose.position.z
            );

            return;
        }
    }

    int target_id_;
    double marker_offset_;

    rclcpp::Publisher<
        geometry_msgs::msg::PoseStamped
    >::SharedPtr target_pose_publisher_;

    rclcpp::Subscription<
        aruco_msgs::msg::MarkerArray
    >::SharedPtr marker_subscriber_;
};


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ArucoAdapterNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}