#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

#include "rm_vehicle_perception/msg/vehicle.hpp"
#include "rm_vehicle_perception/msg/vehicle_array.hpp"
#include "rm_vehicle_perception/tracker.hpp"

using std::placeholders::_1;

class DetectorTrackerNode : public rclcpp::Node {
public:
  DetectorTrackerNode()
  : Node("detector_tracker_node")
  {
    video_path_ = this->declare_parameter<std::string>("video_path", "sample.mp4");
    detector_ = this->declare_parameter<std::string>("detector", "dummy"); // "dnn" or "dummy"
    model_path_ = this->declare_parameter<std::string>("model_path", "");
    conf_thres_ = this->declare_parameter<double>("conf_thres", 0.35);
    nms_thres_ = this->declare_parameter<double>("nms_thres", 0.50);
    team_hint_  = this->declare_parameter<std::string>("team", "unknown"); // red/blue/unknown
    fps_limit_  = this->declare_parameter<double>("fps_limit", 60.0);

    veh_pub_   = this->create_publisher<rm_vehicle_perception::msg::VehicleArray>(
                  "/detector_tracker_node/vehicles", 10);
    debug_pub_ = image_transport::create_publisher(
                  this, "/detector_tracker_node/debug/image");

    // Open video
    bool opened = false;
    #if CV_VERSION_MAJOR >= 4
        opened = cap_.open(video_path_, cv::CAP_FFMPEG);
        if (!opened) {
          RCLCPP_WARN(this->get_logger(), "FFmpeg backend failed, falling back to default backend");
          opened = cap_.open(video_path_);
        }
    #else
        opened = cap_.open(video_path_);
    #endif
        if (!opened) {
          RCLCPP_ERROR(this->get_logger(), "Failed to open video: %s", video_path_.c_str());
          throw std::runtime_error("cannot open video");
        }
    #if CV_VERSION_MAJOR >= 4
        RCLCPP_INFO(this->get_logger(), "Video successfully opened. Backend=%s", cap_.getBackendName().c_str());
    #else
        RCLCPP_INFO(this->get_logger(), "Video successfully opened (no backend name API)");
    #endif

    // DNN init (optional)
    if(detector_ == "dnn"){
      if(model_path_.empty()){
        RCLCPP_ERROR(this->get_logger(), "detector=dnn but model_path is empty");
        throw std::runtime_error("no model");
      }
      try{
        net_ = cv::dnn::readNet(model_path_);
        // Try to use CUDA if available, fallback to CPU
        try { net_.setPreferableBackend(cv::dnn::DNN_BACKEND_CUDA); net_.setPreferableTarget(cv::dnn::DNN_TARGET_CUDA_FP16);} catch(...) {}
      }catch(const std::exception &e){
        RCLCPP_ERROR(this->get_logger(), "Failed to load model: %s", e.what());
        throw;
      }
    }

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds((int)(1000.0 / std::max(1.0, fps_limit_))),
      std::bind(&DetectorTrackerNode::onTimer, this)
    );

    RCLCPP_INFO(this->get_logger(), "Started. video=%s detector=%s", video_path_.c_str(), detector_.c_str());
  }

private:
  void onTimer(){
    if (!cap_.isOpened()) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                            "cap_ not opened in timer()");
      return;
    }

    cv::Mat frame;

    // 先直接 read
    if (!cap_.read(frame) || frame.empty()) {
      // 尝试 grab/retrieve 一次，避免某些后端第一次 read 失败
      if (cap_.grab()) {
        cv::Mat tmp;
        if (cap_.retrieve(tmp) && !tmp.empty()) {
          frame = tmp;
        }
      }
    }

    if (frame.empty()) {
      RCLCPP_WARN(this->get_logger(), "Frame read failed or video ended, restarting...");
      cap_.set(cv::CAP_PROP_POS_FRAMES, 0);  // 循环播放
      return;
    }

    // —— 以下保持不变 ——（时间戳、检测、追踪、publish）
    rclcpp::Time now = this->now();
    double dt = last_time_.nanoseconds() > 0 ? (now - last_time_).seconds() : (1.0/30.0);
    last_time_ = now;

    std::vector<Detection> dets;
    if(detector_ == "dnn") dets = runDnn(frame);
    else dets = runDummy(frame);

    tracker_.step(dets, (float)dt);

    // 便于确认尺寸，2 秒节流打印一次
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                        "Publishing debug frame %dx%d", frame.cols, frame.rows);

    publish(frame, now);
  }


  std::vector<Detection> runDummy(const cv::Mat &img){
    // 占位：在中心生成一个固定框，演示链路
    int w = img.cols, h = img.rows;
    cv::Rect2f r(w*0.4f, h*0.4f, w*0.2f, h*0.2f);
    return { Detection{r, 0.9f, 0} };
  }

  std::vector<Detection> runDnn(const cv::Mat &img)
  {
      std::vector<Detection> out;

      // 1. 推理
      cv::Mat blob = cv::dnn::blobFromImage(img, 1/255.0, cv::Size(640,640), cv::Scalar(), true, false);
      net_.setInput(blob);
      cv::Mat pred = net_.forward();

      // 2. 解析
      const int n = pred.size[1] > pred.rows ? pred.size[1] : pred.rows;
      const float confT = static_cast<float>(conf_thres_);

      std::vector<cv::Rect> boxes;
      std::vector<float> scores;
      std::vector<int> classes;

      for(int i = 0; i < n; ++i){
          const float* p = pred.ptr<float>(i);
          if(!p) continue;
          float cx = p[0]*img.cols;
          float cy = p[1]*img.rows;
          float w  = p[2]*img.cols;
          float h  = p[3]*img.rows;
          float obj = p[4];
          float conf = obj;
          if(conf < confT) continue;

          cv::Rect r(
              static_cast<int>(cx - w*0.5f),
              static_cast<int>(cy - h*0.5f),
              static_cast<int>(w),
              static_cast<int>(h)
          );
          boxes.push_back(r);
          scores.push_back(conf);
          classes.push_back(0);
      }

      // 3. NMS
      std::vector<int> keep;
      cv::dnn::NMSBoxes(boxes, scores, confT, static_cast<float>(nms_thres_), keep);

      for(int idx : keep){
          Detection d;
          d.bbox = cv::Rect2f(boxes[idx]);
          d.score = scores[idx];
          d.cls = classes[idx];
          out.push_back(d);
      }

      return out;
  }


  void publish(cv::Mat &frame, const rclcpp::Time &stamp){
    rm_vehicle_perception::msg::VehicleArray arr;
    arr.stamp = stamp;

    for(const auto &t : tracker_.tracks){
      rm_vehicle_perception::msg::Vehicle v;
      v.id = t.id;
      v.team = team_hint_;
      v.confidence = 1.0f; // 追踪阶段默认填充，可结合检测分数融合
      v.xmin = t.bbox.x; v.ymin = t.bbox.y; v.xmax = t.bbox.x + t.bbox.width; v.ymax = t.bbox.y + t.bbox.height;
      auto c = t.centerPred(); auto vel = t.vel();
      v.cx = c.x; v.cy = c.y; v.vx = vel.x; v.vy = vel.y; v.yaw = t.yaw();
      v.stamp = stamp;
      arr.vehicles.push_back(v);

      // draw
      cv::rectangle(frame, t.bbox, {0,255,0}, 2);
      char text[128]; snprintf(text, sizeof(text), "ID:%d v=(%.1f,%.1f)", t.id, vel.x, vel.y);
      cv::putText(frame, text, { (int)t.bbox.x, (int)std::max(0.f,t.bbox.y-5) }, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255,255,255}, 2);
      cv::arrowedLine(frame, cv::Point((int)c.x,(int)c.y), cv::Point((int)(c.x+vel.x),(int)(c.y+vel.y)), {255,0,0}, 2);
    }

    veh_pub_->publish(arr);

    // debug image
    std_msgs::msg::Header hdr; hdr.stamp = stamp; hdr.frame_id = "camera";
    auto msg = cv_bridge::CvImage(hdr, "bgr8", frame).toImageMsg();
    debug_pub_.publish(msg);
  }

  // params
  std::string video_path_;
  std::string detector_;
  std::string model_path_;
  double conf_thres_{0.35};
  double nms_thres_{0.50};
  std::string team_hint_{"unknown"};
  double fps_limit_{30.0};

  // state
  cv::VideoCapture cap_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time last_time_;

  image_transport::Publisher debug_pub_;
  rclcpp::Publisher<rm_vehicle_perception::msg::VehicleArray>::SharedPtr veh_pub_;

  cv::dnn::Net net_;
  Tracker tracker_;
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DetectorTrackerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}