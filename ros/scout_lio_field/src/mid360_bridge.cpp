#include <stdexcept>
#include <string>

#include <livox_ros_driver/CustomMsg.h>
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <topic_tools/shape_shifter.h>

using LegacyScan = livox_ros_driver::CustomMsg;

sensor_msgs::PointCloud2 observationCloud(const LegacyScan& scan) {
    sensor_msgs::PointCloud2 cloud;
    cloud.header = scan.header;
    cloud.height = 1;
    cloud.is_dense = false;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::PointField::FLOAT32,
                                 "y", 1, sensor_msgs::PointField::FLOAT32,
                                 "z", 1, sensor_msgs::PointField::FLOAT32,
                                 "ring", 1, sensor_msgs::PointField::UINT8);
    modifier.resize(scan.points.size());
    if (scan.points.empty()) {
        return cloud;
    }
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> ring(cloud, "ring");
    for (const auto& point : scan.points) {
        *x = point.x;
        *y = point.y;
        *z = point.z;
        *ring = point.line;
        ++x;
        ++y;
        ++z;
        ++ring;
    }
    return cloud;
}

class Mid360Bridge {
public:
    explicit Mid360Bridge(ros::NodeHandle& node) {
        std::string input, adapted, observation;
        node.param<std::string>("input", input, "/livox/lidar");
        node.param<std::string>("legacy_output", adapted, "/field/lidar_legacy");
        node.param<std::string>("observation_output", observation, "/field/lidar_geometry");
        if (node.resolveName(input) == node.resolveName(adapted) ||
            node.resolveName(input) == node.resolveName(observation) ||
            node.resolveName(adapted) == node.resolveName(observation)) {
            throw std::invalid_argument("input and output topics must differ");
        }
        legacy_ = node.advertise<LegacyScan>(adapted, 8);
        cloud_ = node.advertise<sensor_msgs::PointCloud2>(observation, 4);
        input_ = node.subscribe(input, 8, &Mid360Bridge::receive, this);
    }

private:
    void receive(const topic_tools::ShapeShifter::ConstPtr& wire) {
        if (wire->getDataType() != "livox_ros_driver2/CustomMsg" ||
            wire->getMD5Sum() != ros::message_traits::md5sum<LegacyScan>()) {
            ROS_ERROR_THROTTLE(5, "Expected Driver 2 CustomMsg with the legacy wire schema; got %s (md5 %s)",
                               wire->getDataType().c_str(), wire->getMD5Sum().c_str());
            return;
        }
        auto adapted = *wire;
        adapted.morph(ros::message_traits::md5sum<LegacyScan>(),
                      ros::message_traits::datatype<LegacyScan>(),
                      ros::message_traits::definition<LegacyScan>(), "0");
        legacy_.publish(adapted);
        if (cloud_.getNumSubscribers() > 0) {
            cloud_.publish(observationCloud(*adapted.instantiate<LegacyScan>()));
        }
    }

    ros::Subscriber input_;
    ros::Publisher legacy_, cloud_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "mid360_bridge");
    ros::NodeHandle node("~");
    try {
        Mid360Bridge bridge(node);
        ros::spin();
    } catch (const std::invalid_argument& error) {
        ROS_FATAL("%s", error.what());
        return 1;
    }
    return 0;
}
