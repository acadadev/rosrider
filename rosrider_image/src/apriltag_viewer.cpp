// Show the apriltag_overlay JPEG stream in an OpenCV window (stand-in for rqt_image_view).
//
//   ros2 run rosrider_image apriltag_viewer [topic]     default /apriltag_overlay/compressed
//
// Keys: q / Esc quit, s saves the current frame to the working directory.
//
// The node only subscribes. /rosout, /parameter_events and the parameter and
// type-description services are all switched off, so it publishes nothing.

#include <chrono>
#include <ctime>
#include <string>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

using sensor_msgs::msg::CompressedImage;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Topic is a plain argument, not a ROS parameter: nothing to declare, no event to send
  const std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);
  const std::string topic = args.size() > 1 ? args[1] : "/apriltag_overlay/compressed";

  rclcpp::NodeOptions options;
  options.enable_rosout(false)
    .start_parameter_services(false)
    .start_parameter_event_publisher(false)
    .parameter_overrides({rclcpp::Parameter("start_type_description_service", false)});
  auto node = std::make_shared<rclcpp::Node>("apriltag_viewer", options);

  // Best effort, matching the overlay publisher; only the newest frame matters
  CompressedImage::ConstSharedPtr latest;
  auto sub = node->create_subscription<CompressedImage>(
    topic, rclcpp::SensorDataQoS(),
    [&latest](CompressedImage::ConstSharedPtr msg) { latest = std::move(msg); });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  RCLCPP_INFO(node->get_logger(), "Viewing %s", topic.c_str());

  const std::string win = "apriltag overlay";
  cv::namedWindow(win, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
  cv::Mat waiting(400, 640, CV_8UC3, cv::Scalar::all(0));
  cv::putText(waiting, "waiting for " + topic, {20, 200},
              cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar::all(200), 1, cv::LINE_AA);
  cv::imshow(win, waiting);

  cv::Mat frame;
  int frames = 0;
  auto last_rate = std::chrono::steady_clock::now();

  while (rclcpp::ok()) {
    exec.spin_some();

    if (latest) {
      CompressedImage::ConstSharedPtr msg = std::move(latest);
      latest.reset();
      cv::Mat img = cv::imdecode(msg->data, cv::IMREAD_COLOR);
      if (!img.empty()) {
        if (frame.empty()) {
          cv::resizeWindow(win, img.cols, img.rows);  // start at 1:1
        }
        frame = img;
        ++frames;
        cv::imshow(win, frame);
      }
    }

    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_rate).count();
    if (dt >= 1.0) {
      char title[256];
      std::snprintf(title, sizeof(title), "%s  %.1f fps", topic.c_str(), frames / dt);
      cv::setWindowTitle(win, title);
      frames = 0;
      last_rate = now;
    }

    const int key = cv::waitKey(5) & 0xFF;
    if (key == 'q' || key == 27) {
      break;
    }
    if (key == 's' && !frame.empty()) {
      char name[64];
      const std::time_t t = std::time(nullptr);
      std::strftime(name, sizeof(name), "apriltag_%Y%m%d_%H%M%S.png", std::localtime(&t));
      cv::imwrite(name, frame);
      RCLCPP_INFO(node->get_logger(), "saved %s", name);
    }
    if (cv::getWindowProperty(win, cv::WND_PROP_VISIBLE) < 1) {
      break;  // window closed with the mouse
    }
  }

  cv::destroyAllWindows();
  rclcpp::shutdown();
  return 0;
}
