#ifndef IMAGE_REPRESENTATION_HPP_
#define IMAGE_REPRESENTATION_HPP_

#include <rclcpp/rclcpp.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/multi_array_dimension.hpp>

#include <dvs_msgs/msg/event.hpp>
#include <dvs_msgs/msg/event_array.hpp>
#include <sdevo_msgs/msg/timed_float32_multi_array.hpp>

#include <image_representation/TicToc.hpp>

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <Eigen/Eigen>

#include <algorithm>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace image_representation
{
  using Event = dvs_msgs::msg::Event;
  using EventArray = dvs_msgs::msg::EventArray;
  using EventQueue = std::deque<Event>;

  inline double event_time_sec(const Event &e)
  {
    return static_cast<double>(e.ts.sec) + static_cast<double>(e.ts.nanosec) * 1e-9;
  }

  inline int64_t event_time_nsec(const Event &e)
  {
    return static_cast<int64_t>(e.ts.sec) * 1000000000LL +
           static_cast<int64_t>(e.ts.nanosec);
  }

  inline static std::vector<Event>::iterator EventVector_lower_bound(
      std::vector<Event> &ev, double &t)
  {
    return std::lower_bound(ev.begin(), ev.end(), t,
                            [](const Event &e, const double &t)
                            { return event_time_sec(e) < t; });
  }

  inline static std::vector<Event>::iterator EventVector_upper_bound(
      std::vector<Event> &ev, double &t)
  {
    return std::upper_bound(ev.begin(), ev.end(), t,
                            [](const double &t, const Event &e)
                            { return t < event_time_sec(e); });
  }

  class ImageRepresentation : public rclcpp::Node
  {
  public:
    explicit ImageRepresentation(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~ImageRepresentation() override;

  private:
    // core
    void init(int width, int height);
    void createImageRepresentationAtTime(const rclcpp::Time &external_sync_time);

    // callbacks
    void eventsCallback(const EventArray::ConstSharedPtr msg);
    void syncCallback(const builtin_interfaces::msg::Time::ConstSharedPtr msg);

    // utils
    void clearEventQueue();
    bool loadCalibInfo(const std::string &cameraSystemDir, bool is_left);
    Eigen::Matrix<double, 2, 1> getRectifiedUndistortedCoordinate(int xcoor, int ycoor);
    void clearEvents(int distance, std::vector<Event>::iterator ptr_e);

    void remove_hot_pixels(std::vector<float> &voxel,
                           int num_hot_pixels = -1, int num_stds = 10);

    bool toVoxelGrid(std_msgs::msg::Float32MultiArray &voxel_msg,
                     std::vector<Event>::iterator &ptr_e,
                     int distance, int nb_of_time_bins);

    bool fileExists(const std::string &filename);

    // calibration parameters
    cv::Mat camera_matrix_, dist_coeffs_;
    cv::Mat rectification_matrix_, projection_matrix_;
    std::string distortion_model_;
    cv::Mat undistort_map1_, undistort_map2_;
    Eigen::Matrix2Xd precomputed_rectified_points_;

    // sub & pub
    rclcpp::Subscription<EventArray>::SharedPtr event_sub_;
    rclcpp::Subscription<builtin_interfaces::msg::Time>::SharedPtr sync_sub_;
    rclcpp::Publisher<sdevo_msgs::msg::TimedFloat32MultiArray>::SharedPtr voxel_pub_;

    sdevo_msgs::msg::TimedFloat32MultiArray timed_voxel_msg_;
    bool pub_flag_;
    bool left_;

    // online parameters
    bool bCamInfoAvailable_;
    bool bUse_Sim_Time_;
    cv::Size sensor_size_;
    rclcpp::Time sync_time_{0, 0, RCL_ROS_TIME};
    bool bSensorInitialized_;
    double first_event_time_;

    int max_event_queue_length_;
    int events_maintained_size_;
    int max_event_num_per_frame_;

    // containers
    EventQueue events_;
    std::vector<Event> vEvents_, selectedEvents_;

    bool is_left_, bcreat_, isTUMDataset_;

    std::mutex data_mutex_;

    enum RepresentationMode
    {
      Voxel = 0,
    } representation_mode_;

    // parameters
    double duration_ms_;
    bool bUseStereoCam_;
    double generation_rate_hz_;

    std::string calibInfoDir_;
  };
} // namespace image_representation

#endif // IMAGE_REPRESENTATION_HPP_
