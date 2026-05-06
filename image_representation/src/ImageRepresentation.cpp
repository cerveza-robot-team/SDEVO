#include <image_representation/ImageRepresentation.hpp>

#include <opencv2/calib3d/calib3d.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>

#include <cmath>
#include <fstream>
#include <vector>

namespace image_representation
{
  ImageRepresentation::ImageRepresentation(const rclcpp::NodeOptions &options)
      : rclcpp::Node("image_representation", options)
  {
    pub_flag_ = false;
    bcreat_ = false;
    bSensorInitialized_ = false;
    bCamInfoAvailable_ = false;
    sensor_size_ = cv::Size(0, 0);
    first_event_time_ = -1.0;

    is_left_ = this->declare_parameter<bool>("is_left", true);

    // use_sim_time is auto-declared by rclcpp::Node — read it without redeclaring.
    bUse_Sim_Time_ = this->get_parameter("use_sim_time").as_bool();

    int representation_mode = this->declare_parameter<int>("representation_mode", 0);
    representation_mode_ = static_cast<RepresentationMode>(representation_mode);

    max_event_num_per_frame_ = this->declare_parameter<int>("max_event_num_per_frame", 2000000);
    max_event_queue_length_ = this->declare_parameter<int>("max_event_queue_len", 20);
    isTUMDataset_ = this->declare_parameter<bool>("isTUMDataset", false);

    duration_ms_ = this->declare_parameter<double>("duration_ms", 100.0);
    bUseStereoCam_ = this->declare_parameter<bool>("use_stereo_cam", true);
    generation_rate_hz_ = this->declare_parameter<double>("generation_rate_hz", 100.0);
    calibInfoDir_ = this->declare_parameter<std::string>("calibInfoDir", "path is not given");

    RCLCPP_INFO(this->get_logger(), "isTUMDataset: %d", static_cast<int>(isTUMDataset_));

    voxel_pub_ = this->create_publisher<sdevo_msgs::msg::TimedFloat32MultiArray>(
        "voxel_grid", rclcpp::QoS(10));

    event_sub_ = this->create_subscription<EventArray>(
        "events", rclcpp::QoS(rclcpp::KeepAll()).best_effort(),
        std::bind(&ImageRepresentation::eventsCallback, this, std::placeholders::_1));

    sync_sub_ = this->create_subscription<builtin_interfaces::msg::Time>(
        "sync", rclcpp::QoS(1),
        std::bind(&ImageRepresentation::syncCallback, this, std::placeholders::_1));

    if (!loadCalibInfo(calibInfoDir_, is_left_))
    {
      RCLCPP_ERROR(this->get_logger(), "Load Calib Info Error!!!  Given path is: %s",
                   calibInfoDir_.c_str());
    }

    if (is_left_)
      RCLCPP_INFO(this->get_logger(), "\033[32mLeft event representation node is up\033[0m");
    else
      RCLCPP_INFO(this->get_logger(), "\033[32mRight event representation node is up\033[0m");
  }

  ImageRepresentation::~ImageRepresentation() = default;

  void ImageRepresentation::init(int width, int height)
  {
    sensor_size_ = cv::Size(width, height);
    bSensorInitialized_ = true;
    RCLCPP_INFO(this->get_logger(), "Sensor size: (%d x %d)",
                sensor_size_.width, sensor_size_.height);
    vEvents_.reserve(100000000);
  }

  void ImageRepresentation::syncCallback(
      const builtin_interfaces::msg::Time::ConstSharedPtr msg)
  {
    TicToc t;
    if (pub_flag_)
    {
      voxel_pub_->publish(timed_voxel_msg_);
      pub_flag_ = false;
    }

    if (bUse_Sim_Time_)
      sync_time_ = this->now();
    else
      sync_time_ = rclcpp::Time(*msg);

    if (sync_time_.nanoseconds() > static_cast<int64_t>(1e8))
    {
      createImageRepresentationAtTime(sync_time_);
    }
  }

  void ImageRepresentation::remove_hot_pixels(std::vector<float> &voxel,
                                              int num_hot_pixels, int num_stds)
  {
    RCLCPP_INFO(this->get_logger(), "num_hot_pixels: %d", num_hot_pixels);
    RCLCPP_INFO(this->get_logger(), "num_stds: %d", num_stds);
    if (voxel.empty())
      return;

    float mean = 0.0f;
    float m2 = 0.0f;
    size_t n = voxel.size();

    for (size_t i = 0; i < n; ++i)
    {
      float value = voxel[i];
      float delta = value - mean;
      mean += delta / static_cast<float>(i + 1);
      m2 += delta * (value - mean);
    }

    float std_dev = std::sqrt(m2 / static_cast<float>(n));

    if (num_hot_pixels != -1)
    {
      std::vector<int> indices(voxel.size());
      for (size_t i = 0; i < voxel.size(); ++i)
        indices[i] = static_cast<int>(i);

      std::sort(indices.begin(), indices.end(), [&voxel](int i, int j)
                { return voxel[i] > voxel[j]; });

      for (int i = 0; i < num_hot_pixels && i < static_cast<int>(indices.size()); ++i)
        voxel[indices[i]] = 0.0f;
    }
    else
    {
      float threshold = mean + static_cast<float>(num_stds) * std_dev;
      for (size_t i = 0; i < voxel.size(); ++i)
      {
        if (std::abs(voxel[i]) > threshold)
          voxel[i] = 0.0f;
      }
    }
  }

  bool ImageRepresentation::toVoxelGrid(
      std_msgs::msg::Float32MultiArray &voxel_msg,
      std::vector<Event>::iterator &ptr_b, int distance, int nb_of_time_bins)
  {
    int H = sensor_size_.height;
    int W = sensor_size_.width;
    voxel_msg.data.assign(static_cast<size_t>(nb_of_time_bins) * H * W, 0.0f);

    double duration = duration_ms_ * 1000.0; // microseconds
    double start_timestamp = static_cast<double>(event_time_nsec(*ptr_b)) / 1000.0;

    int max_event_num = max_event_num_per_frame_;
    double sampling_rate = distance > max_event_num
                               ? static_cast<double>(distance) / static_cast<double>(max_event_num)
                               : 1.0;
    double curr_num = 0.0;
    double last_num = 0.0;

    for (int i = 0; i < distance; i += 1)
    {
      curr_num = 1 + curr_num;
      if (curr_num - last_num < sampling_rate)
      {
        ++ptr_b;
        continue;
      }
      last_num += sampling_rate;
      const Event &e = *ptr_b;

      Eigen::Matrix<double, 2, 1> undistorted_coords =
          getRectifiedUndistortedCoordinate(e.x, e.y);
      float x = static_cast<float>(undistorted_coords(0));
      float y = static_cast<float>(undistorted_coords(1));
      double t_us = (static_cast<double>(event_time_nsec(e)) / 1000.0) - start_timestamp;
      double t = t_us * (nb_of_time_bins - 1) / duration;
      int polarity = e.polarity ? 1 : -1;

      int left_x = static_cast<int>(std::floor(x));
      int right_x = left_x + 1;
      int left_y = static_cast<int>(std::floor(y));
      int right_y = left_y + 1;
      int left_t = static_cast<int>(std::floor(t));
      int right_t = left_t + 1;

      for (int lim_x : {left_x, right_x})
      {
        if (lim_x < 0 || lim_x >= W)
          continue;
        for (int lim_y : {left_y, right_y})
        {
          if (lim_y < 0 || lim_y >= H)
            continue;
          for (int lim_t : {left_t, right_t})
          {
            if (lim_t < 0 || lim_t >= nb_of_time_bins)
              continue;

            float weight = static_cast<float>(polarity) *
                           static_cast<float>(1.0 - std::abs(lim_x - x)) *
                           static_cast<float>(1.0 - std::abs(lim_y - y)) *
                           static_cast<float>(1.0 - std::abs(lim_t - t));

            voxel_msg.data[static_cast<size_t>(lim_t) * H * W +
                           static_cast<size_t>(lim_y) * W + lim_x] += weight;
          }
        }
      }
      ++ptr_b;
    }
    if (isTUMDataset_)
      remove_hot_pixels(voxel_msg.data, -1, 10);

    return true;
  }

  void ImageRepresentation::createImageRepresentationAtTime(
      const rclcpp::Time &external_sync_time)
  {
    (void)external_sync_time;
    if (!bcreat_)
      return;
    bcreat_ = false;

    if (vEvents_.empty())
      return;

    if (representation_mode_ == Voxel)
    {
      if (first_event_time_ < 0)
      {
        first_event_time_ = event_time_sec(vEvents_.front());
      }

      if (event_time_sec(vEvents_.back()) - first_event_time_ < (duration_ms_ / 1000.0 * 1.1))
        return;

      int distance = 0;
      double external_t_end = first_event_time_ + duration_ms_ / 1000.0;
      double external_t_begin = first_event_time_;

      std::vector<Event>::iterator ptr_e, ptr_b, ptr_next;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!bSensorInitialized_ || !bCamInfoAvailable_)
          return;

        first_event_time_ += (1.0 / generation_rate_hz_);
        ptr_next = EventVector_lower_bound(vEvents_, first_event_time_);

        ptr_e = EventVector_lower_bound(vEvents_, external_t_end);
        ptr_b = EventVector_lower_bound(vEvents_, external_t_begin);

        distance = static_cast<int>(std::distance(ptr_b, ptr_e));
        selectedEvents_.assign(ptr_b, ptr_e);
        clearEvents(distance, ptr_next);
      }

      ptr_b = selectedEvents_.begin();
      distance = static_cast<int>(selectedEvents_.size());

      int depth = 5;
      std_msgs::msg::Float32MultiArray voxel_msg;

      voxel_msg.layout.dim.resize(3);

      voxel_msg.layout.dim[0].label = "depth";
      voxel_msg.layout.dim[0].size = depth;
      voxel_msg.layout.dim[0].stride = depth * sensor_size_.height * sensor_size_.width;

      voxel_msg.layout.dim[1].label = "height";
      voxel_msg.layout.dim[1].size = sensor_size_.height;
      voxel_msg.layout.dim[1].stride = sensor_size_.height * sensor_size_.width;

      voxel_msg.layout.dim[2].label = "width";
      voxel_msg.layout.dim[2].size = sensor_size_.width;
      voxel_msg.layout.dim[2].stride = sensor_size_.width;

      double centre_sec = event_time_sec(*ptr_b) + 0.5 * duration_ms_ / 1000.0;
      timed_voxel_msg_.header.stamp.sec = static_cast<int32_t>(centre_sec);
      timed_voxel_msg_.header.stamp.nanosec =
          static_cast<uint32_t>((centre_sec - timed_voxel_msg_.header.stamp.sec) * 1e9);

      toVoxelGrid(voxel_msg, ptr_b, distance, depth);

      timed_voxel_msg_.data = voxel_msg;
      pub_flag_ = true;
    }
  }

  void ImageRepresentation::clearEvents(int distance,
                                        std::vector<Event>::iterator ptr_e)
  {
    if (static_cast<int>(vEvents_.size()) > distance + 2)
      vEvents_.erase(vEvents_.begin(), ptr_e);
    else
      vEvents_.clear();
  }

  void ImageRepresentation::eventsCallback(const EventArray::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!bSensorInitialized_)
      init(msg->width, msg->height);
    for (const Event &e : msg->events)
    {
      if (e.x > sensor_size_.width || e.y > sensor_size_.height)
        continue;
      vEvents_.push_back(e);

      // insertion sort - only the tail might be out of order due to packet boundaries
      int i = static_cast<int>(vEvents_.size()) - 2;
      while (i >= 0 && event_time_nsec(vEvents_[i]) > event_time_nsec(e))
      {
        vEvents_[i + 1] = vEvents_[i];
        --i;
      }
      vEvents_[i + 1] = e;
    }
    clearEventQueue();
    bcreat_ = true;
  }

  void ImageRepresentation::clearEventQueue()
  {
    static constexpr size_t MAX_EVENT_QUEUE_LENGTH = 50000000;
    if (vEvents_.size() > MAX_EVENT_QUEUE_LENGTH)
    {
      size_t remove_events = vEvents_.size() - MAX_EVENT_QUEUE_LENGTH;
      vEvents_.erase(vEvents_.begin(), vEvents_.begin() + remove_events);
    }
  }

  bool ImageRepresentation::loadCalibInfo(const std::string &cameraSystemDir,
                                          bool is_left)
  {
    bCamInfoAvailable_ = false;
    std::string cam_calib_dir = cameraSystemDir + (is_left ? "/left.yaml" : "/right.yaml");
    if (!fileExists(cam_calib_dir))
    {
      RCLCPP_ERROR(this->get_logger(), "Calib YAML not found: %s", cam_calib_dir.c_str());
      return bCamInfoAvailable_;
    }
    YAML::Node CamCalibInfo = YAML::LoadFile(cam_calib_dir);

    size_t width = CamCalibInfo["image_width"].as<int>();
    size_t height = CamCalibInfo["image_height"].as<int>();
    std::string distortion_model = CamCalibInfo["distortion_model"].as<std::string>();
    std::vector<double> vD, vK, vRectMat, vP;

    vD = CamCalibInfo["distortion_coefficients"]["data"].as<std::vector<double>>();
    vK = CamCalibInfo["camera_matrix"]["data"].as<std::vector<double>>();
    vRectMat = CamCalibInfo["rectification_matrix"]["data"].as<std::vector<double>>();
    vP = CamCalibInfo["projection_matrix"]["data"].as<std::vector<double>>();

    cv::Size sensor_size(width, height);
    camera_matrix_ = cv::Mat(3, 3, CV_64F);
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        camera_matrix_.at<double>(cv::Point(i, j)) = vK[i + j * 3];

    distortion_model_ = distortion_model;
    dist_coeffs_ = cv::Mat(static_cast<int>(vD.size()), 1, CV_64F);
    for (size_t i = 0; i < vD.size(); i++)
      dist_coeffs_.at<double>(static_cast<int>(i)) = vD[i];

    if (bUseStereoCam_)
    {
      rectification_matrix_ = cv::Mat(3, 3, CV_64F);
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
          rectification_matrix_.at<double>(cv::Point(i, j)) = vRectMat[i + j * 3];

      projection_matrix_ = cv::Mat(3, 4, CV_64F);
      for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++)
          projection_matrix_.at<double>(cv::Point(i, j)) = vP[i + j * 4];

      if (distortion_model_ == "equidistant")
      {
        cv::fisheye::initUndistortRectifyMap(camera_matrix_, dist_coeffs_,
                                             rectification_matrix_, projection_matrix_,
                                             sensor_size, CV_32FC1,
                                             undistort_map1_, undistort_map2_);
        bCamInfoAvailable_ = true;
        RCLCPP_INFO(this->get_logger(), "Camera information is loaded (Distortion model %s).",
                    distortion_model_.c_str());
      }
      else if (distortion_model_ == "plumb_bob")
      {
        cv::initUndistortRectifyMap(camera_matrix_, dist_coeffs_,
                                    rectification_matrix_, projection_matrix_,
                                    sensor_size, CV_32FC1,
                                    undistort_map1_, undistort_map2_);
        bCamInfoAvailable_ = true;
        RCLCPP_INFO(this->get_logger(), "Camera information is loaded (Distortion model %s).",
                    distortion_model_.c_str());
      }
      else
      {
        RCLCPP_ERROR(this->get_logger(), "Distortion model %s is not supported.",
                     distortion_model_.c_str());
        return bCamInfoAvailable_;
      }

      precomputed_rectified_points_ =
          Eigen::Matrix2Xd(2, sensor_size.height * sensor_size.width);
      cv::Mat_<cv::Point2f> RawCoordinates(1, sensor_size.height * sensor_size.width);
      for (int y = 0; y < sensor_size.height; y++)
      {
        for (int x = 0; x < sensor_size.width; x++)
        {
          int index = y * sensor_size.width + x;
          RawCoordinates(index) = cv::Point2f(static_cast<float>(x), static_cast<float>(y));
        }
      }
      cv::Mat_<cv::Point2f> RectCoordinates(1, sensor_size.height * sensor_size.width);
      if (distortion_model_ == "plumb_bob")
      {
        cv::undistortPoints(RawCoordinates, RectCoordinates, camera_matrix_, dist_coeffs_,
                            rectification_matrix_, projection_matrix_);
      }
      else
      {
        cv::fisheye::undistortPoints(
            RawCoordinates, RectCoordinates, camera_matrix_, dist_coeffs_,
            rectification_matrix_, projection_matrix_);
      }
      RCLCPP_INFO(this->get_logger(),
                  "Undistorted-Rectified Look-Up Table with Distortion model: %s",
                  distortion_model_.c_str());

      for (int i = 0; i < sensor_size.height * sensor_size.width; i++)
      {
        precomputed_rectified_points_.col(i) = Eigen::Matrix<double, 2, 1>(
            RectCoordinates(i).x, RectCoordinates(i).y);
      }
      RCLCPP_INFO(this->get_logger(),
                  "Undistorted-Rectified Look-Up Table has been computed.");
    }
    else
    {
      bCamInfoAvailable_ = true;
    }
    return bCamInfoAvailable_;
  }

  Eigen::Matrix<double, 2, 1>
  ImageRepresentation::getRectifiedUndistortedCoordinate(int xcoor, int ycoor)
  {
    size_t index = static_cast<size_t>(ycoor) * sensor_size_.width + xcoor;
    return precomputed_rectified_points_.block<2, 1>(0, index);
  }

  bool ImageRepresentation::fileExists(const std::string &filename)
  {
    std::ifstream file(filename);
    return file.good();
  }
} // namespace image_representation
