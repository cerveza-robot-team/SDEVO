#include <image_representation/ImageRepresentation.hpp>

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<image_representation::ImageRepresentation>());
  rclcpp::shutdown();
  return 0;
}
