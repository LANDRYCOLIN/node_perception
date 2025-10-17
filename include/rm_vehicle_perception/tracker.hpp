#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <deque>
#include <optional>

struct Detection {
  cv::Rect2f bbox;  // x,y,w,h
  float score{1.0f};
  int cls{0};
};

inline float IoU(const cv::Rect2f &a, const cv::Rect2f &b){
  float inter = (a & b).area();
  float uni = a.area() + b.area() - inter;
  return uni > 0 ? inter / uni : 0.0f;
}

struct Track {
  int id{-1};
  int missed{0};
  cv::KalmanFilter kf; // state: [cx, cy, vx, vy]
  cv::Rect2f bbox;     // latest bbox
  std::deque<cv::Point2f> hist; // for yaw

  Track(int id_, const cv::Rect2f &b, float dt=1.f){
    id = id_;
    bbox = b;
    kf = cv::KalmanFilter(4, 2, 0, CV_32F);
    // F
    kf.transitionMatrix = (cv::Mat_<float>(4,4) <<
      1,0,dt,0,
      0,1,0,dt,
      0,0,1,0,
      0,0,0,1);
    // H
    kf.measurementMatrix = (cv::Mat_<float>(2,4) <<
      1,0,0,0,
      0,1,0,0);
    setIdentity(kf.processNoiseCov, cv::Scalar(1e-2));
    setIdentity(kf.measurementNoiseCov, cv::Scalar(1e-1));
    setIdentity(kf.errorCovPost, cv::Scalar(1));

    cv::Point2f c = center(b);
    kf.statePost = (cv::Mat_<float>(4,1) << c.x, c.y, 0, 0);
    hist.push_back(c);
  }

  static cv::Point2f center(const cv::Rect2f &r){
    return {r.x + r.width*0.5f, r.y + r.height*0.5f};
  }

  void predict(float dt){
    kf.transitionMatrix.at<float>(0,2) = dt;
    kf.transitionMatrix.at<float>(1,3) = dt;
    kf.predict();
  }

  void update(const std::optional<cv::Rect2f> &meas){
    if(meas){
      cv::Point2f c = center(*meas);
      cv::Mat z = (cv::Mat_<float>(2,1) << c.x, c.y);
      kf.correct(z);
      bbox = *meas;
      hist.push_back(c);
      if(hist.size()>10) hist.pop_back();
      missed = 0;
    }else{
      missed++;
    }
  }

  cv::Point2f centerPred() const { return {kf.statePost.at<float>(0), kf.statePost.at<float>(1)}; }
  cv::Point2f vel() const { return {kf.statePost.at<float>(2), kf.statePost.at<float>(3)}; }

  float yaw() const {
    if(hist.size()<2) return 0.f;
    auto a = hist[std::max<int>(0, (int)hist.size()-2)];
    auto b = hist.back();
    return std::atan2(b.y - a.y, b.x - a.x);
  }
};

class Tracker {
 public:
  int next_id{0};
  std::vector<Track> tracks;
  int max_missed{10};
  float match_iou{0.3f};

  void step(const std::vector<Detection> &dets, float dt){
    for(auto &t: tracks) t.predict(dt);

    // greedy IoU matching
    std::vector<int> det_assigned(dets.size(), -1);
    std::vector<int> trk_assigned(tracks.size(), -1);

    for(size_t di=0; di<dets.size(); ++di){
      float best = match_iou; int best_idx=-1;
      for(size_t ti=0; ti<tracks.size(); ++ti){
        if(trk_assigned[ti]!=-1) continue;
        float iou = IoU(dets[di].bbox, tracks[ti].bbox);
        if(iou > best){ best = iou; best_idx = (int)ti; }
      }
      if(best_idx!=-1){
        det_assigned[di] = best_idx;
        trk_assigned[best_idx] = (int)di;
      }
    }

    // update matched
    for(size_t ti=0; ti<tracks.size(); ++ti){
      int di = trk_assigned[ti];
      if(di!=-1) tracks[ti].update(dets[di].bbox);
      else tracks[ti].update(std::nullopt);
    }

    // new tracks for unmatched detections
    for(size_t di=0; di<dets.size(); ++di){
      if(det_assigned[di]==-1){
        tracks.emplace_back(next_id++, dets[di].bbox);
      }
    }

    // remove stale
    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [&](const Track &t){return t.missed>max_missed;}), tracks.end());
  }
};