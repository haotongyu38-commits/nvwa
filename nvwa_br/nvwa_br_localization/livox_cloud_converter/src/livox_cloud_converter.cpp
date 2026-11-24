#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <livox_ros_driver2/msg/custom_msg.hpp>

class LivoxCloudConverter : public rclcpp::Node
{
public:
    LivoxCloudConverter()
        : Node("livox_cloud_converter")
    {
        publisher_ =
            this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/livox/pointcloud",
                rclcpp::SensorDataQoS());

        subscriber_ =
            this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                "/livox/lidar",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &LivoxCloudConverter::callback,
                    this,
                    std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "Livox CustomMsg -> PointCloud2 converter started");
    }

private:
    void callback(
        const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        sensor_msgs::msg::PointCloud2 cloud;

        cloud.header = msg->header;

        cloud.height = 1;
        cloud.width = msg->points.size();

        cloud.is_bigendian = false;
        cloud.is_dense = false;

        sensor_msgs::PointCloud2Modifier modifier(cloud);

        modifier.setPointCloud2Fields(
            6,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32,
            "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
            "tag", 1, sensor_msgs::msg::PointField::UINT8,
            "line", 1, sensor_msgs::msg::PointField::UINT8);

        modifier.resize(msg->points.size());

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_intensity(
            cloud, "intensity");

        sensor_msgs::PointCloud2Iterator<uint8_t> iter_tag(cloud, "tag");
        sensor_msgs::PointCloud2Iterator<uint8_t> iter_line(cloud, "line");

        for (const auto &p : msg->points)
        {
            *iter_x = p.x;
            *iter_y = p.y;
            *iter_z = p.z;
            *iter_intensity =
                static_cast<float>(p.reflectivity);

            *iter_tag = p.tag;
            *iter_line = p.line;

            ++iter_x;
            ++iter_y;
            ++iter_z;
            ++iter_intensity;
            ++iter_tag;
            ++iter_line;
        }

        publisher_->publish(cloud);
    }

    rclcpp::Publisher<
        sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;

    rclcpp::Subscription<
        livox_ros_driver2::msg::CustomMsg>::SharedPtr subscriber_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<LivoxCloudConverter>());

    rclcpp::shutdown();

    return 0;
}
