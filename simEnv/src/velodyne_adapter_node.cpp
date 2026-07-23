#include <cstdint>
#include <cstring>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>

class VelodyneAdapter
{
public:
  VelodyneAdapter()
  {
    ros::NodeHandle private_nh("~");
    private_nh.param("input_topic", input_topic_, std::string("/sim/lidar/points_raw"));
    private_nh.param("output_topic", output_topic_, std::string("/velodyne_points"));
    private_nh.param("scan_lines", scan_lines_, 32);
    private_nh.param("horizontal_samples", horizontal_samples_, 720);
    subscriber_ = nh_.subscribe(input_topic_, 2, &VelodyneAdapter::cloudCallback, this);
    publisher_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 2);
  }

private:
  static sensor_msgs::PointField field(const std::string& name, std::uint32_t offset,
                                       std::uint8_t datatype)
  {
    sensor_msgs::PointField result;
    result.name = name;
    result.offset = offset;
    result.datatype = datatype;
    result.count = 1;
    return result;
  }

  static int findChannel(const sensor_msgs::PointCloud& cloud, const std::string& name)
  {
    for (std::size_t index = 0; index < cloud.channels.size(); ++index)
    {
      if (cloud.channels[index].name == name)
      {
        return static_cast<int>(index);
      }
    }
    return -1;
  }

  static void writeFloat(std::uint8_t* point, std::size_t offset, float value)
  {
    std::memcpy(point + offset, &value, sizeof(value));
  }

  void cloudCallback(const sensor_msgs::PointCloudConstPtr& input)
  {
    const int intensity_channel = findChannel(*input, "intensity");
    const std::size_t point_count = input->points.size();
    sensor_msgs::PointCloud2 output;
    output.header = input->header;
    output.height = 1;
    output.width = point_count;
    output.is_bigendian = false;
    output.is_dense = true;
    output.fields = {
      field("x", 0, sensor_msgs::PointField::FLOAT32),
      field("y", 4, sensor_msgs::PointField::FLOAT32),
      field("z", 8, sensor_msgs::PointField::FLOAT32),
      field("intensity", 16, sensor_msgs::PointField::FLOAT32),
      field("time", 20, sensor_msgs::PointField::FLOAT32),
      field("ring", 24, sensor_msgs::PointField::UINT16)
    };
    output.point_step = 32;
    output.row_step = output.point_step * output.width;
    output.data.resize(output.row_step, 0);

    const std::size_t safe_horizontal_samples = static_cast<std::size_t>(
        std::max(1, horizontal_samples_));
    const std::size_t safe_scan_lines = static_cast<std::size_t>(std::max(1, scan_lines_));
    for (std::size_t index = 0; index < point_count; ++index)
    {
      std::uint8_t* destination = output.data.data() + index * output.point_step;
      writeFloat(destination, 0, input->points[index].x);
      writeFloat(destination, 4, input->points[index].y);
      writeFloat(destination, 8, input->points[index].z);
      const float intensity = intensity_channel >= 0 &&
          index < input->channels[static_cast<std::size_t>(intensity_channel)].values.size() ?
          input->channels[static_cast<std::size_t>(intensity_channel)].values[index] : 1.0F;
      writeFloat(destination, 16, intensity);
      // Gazebo's ray sensor produces the complete cloud at one simulation
      // instant. FAST-LIO's simulation config therefore keeps deskew off.
      writeFloat(destination, 20, 0.0F);
      const std::size_t ring_index = (index / safe_horizontal_samples) % safe_scan_lines;
      const std::uint16_t ring = static_cast<std::uint16_t>(ring_index);
      std::memcpy(destination + 24, &ring, sizeof(ring));
    }
    publisher_.publish(output);
  }

  ros::NodeHandle nh_;
  ros::Subscriber subscriber_;
  ros::Publisher publisher_;
  std::string input_topic_;
  std::string output_topic_;
  int scan_lines_;
  int horizontal_samples_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "velodyne_adapter");
  VelodyneAdapter adapter;
  ros::spin();
  return 0;
}
