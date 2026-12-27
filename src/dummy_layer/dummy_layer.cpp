#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>
#include "nav2_costmap_2d/layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace dummy_layer
{
using Point = geometry_msgs::msg::PointStamped;

// 더미 회피 옵션용 Nav2 플러그인이다. Python이 보낸 odom 좌표를 받아 비용지도에 통행할 수 없는 원으로 표시한다.
// observe가 관측을 모으고, updateBounds가 다시 계산할 범위를 정하고, updateCosts가 해당 칸의 비용을 쓴다.
class DummyLayer : public nav2_costmap_2d::Layer
{
  std::mutex mutex_;
  std::vector<Point> observations_, drawn_;
  double radius_, hold_;
  rclcpp::Subscription<Point>::SharedPtr sub_;

  double age(const Point & p) const
  {
    return (clock_->now() - rclcpp::Time(p.header.stamp, clock_->get_clock_type())).seconds();
  }

  // 지연되거나 좌표계가 다른 관측을 거른다. 4 cm보다 가까운 관측은 기존 점을 갱신한다.
  // 현재 구현은 마지막 관측 뒤 hold_seconds가 지나면 지운다. 한 주행 동안 위치를 영구 고정하는 방식과 다르다.
  void observe(const Point & p)
  {
    if (p.header.frame_id != "odom" || !std::isfinite(p.point.x) ||
      !std::isfinite(p.point.y) || !std::isfinite(p.point.z) || age(p) > 0.5 || age(p) < -0.1)
    {
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    for (auto & old : observations_) {
      if (std::hypot(old.point.x - p.point.x, old.point.y - p.point.y) < 0.04) {
        old = p;
        return;
      }
    }
    observations_.push_back(p);
  }

public:
  // 각 비용지도가 이 클래스를 만들 때 설정에서 토픽, 반경(m), 유지 시간(초)을 읽고 구독을 시작한다.
  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {throw std::runtime_error("Missing costmap node");}
    declareParameter("radius", rclcpp::ParameterValue(0.18));
    declareParameter("hold_seconds", rclcpp::ParameterValue(8.0));
    declareParameter("topic", rclcpp::ParameterValue(std::string("dummy_obstacle")));
    std::string topic;
    node->get_parameter(name_ + ".topic", topic);
    node->get_parameter(name_ + ".radius", radius_);
    node->get_parameter(name_ + ".hold_seconds", hold_);
    if (!(radius_ > 0 && radius_ <= 2 && hold_ > 0 && hold_ <= 120)) {
      throw std::invalid_argument("Invalid dummy radius or hold_seconds");
    }
    sub_ = node->create_subscription<Point>(topic, 10, [this](Point::ConstSharedPtr p) {
        observe(*p);
      });
    enabled_ = current_ = true;
  }

  // Nav2 복구가 발생해도 최근 관측을 즉시 잊지 않는다. 시간 만료는 아래 updateBounds에서 처리한다.
  bool isClearable() override {return false;}
  void reset() override {}  // Recovery must not erase a recently seen obstacle.

  // 예전 원의 영역도 포함해야 만료된 자리를 앞선 지도 계층의 값으로 다시 채울 수 있다.
  // 입력은 odom이다. 비용지도가 map을 쓰면 현재 TF를 적용해 지도 기준으로 옮긴다.
  void updateBounds(double, double, double, double * x0, double * y0,
    double * x1, double * y1) override
  {
    auto include = [&](const Point & p) {
        const double pad = radius_ + layered_costmap_->getCostmap()->getResolution();
        *x0 = std::min(*x0, p.point.x - pad);
        *y0 = std::min(*y0, p.point.y - pad);
        *x1 = std::max(*x1, p.point.x + pad);
        *y1 = std::max(*y1, p.point.y + pad);
      };
    // Rebuild old bounds from preceding layers on expiry or map correction.
    for (const auto & p : drawn_) {include(p);}
    std::lock_guard<std::mutex> guard(mutex_);
    observations_.erase(std::remove_if(observations_.begin(), observations_.end(),
      [this](const Point & p) {return age(p) > hold_ || age(p) < -0.1;}), observations_.end());
    const auto frame = layered_costmap_->getGlobalFrameID();
    geometry_msgs::msg::TransformStamped transform;
    if (!observations_.empty() && frame != "odom") {
      try {
        transform = tf_->lookupTransform(frame, "odom", tf2::TimePointZero);
      } catch (const tf2::TransformException & e) {
        current_ = false;
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "%s", e.what());
        return;
      }
    }
    current_ = true;
    drawn_.clear();
    for (const auto & p : observations_) {
      Point out = p;
      if (frame != "odom") {tf2::doTransform(p, out, transform);}
      include(out);
      drawn_.push_back(out);
    }
  }

  // 반경을 격자 칸 수로 환산하고 각 칸 중심이 원 안에 들어올 때만 장애물 비용을 쓴다.
  // 원의 바깥쪽에 거리별 여유 비용을 붙이는 일은 다음 inflation_layer가 맡는다.
  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int i0, int j0, int i1, int j1) override
  {
    for (const auto & p : drawn_) {
      int cx, cy;
      grid.worldToMapNoBounds(p.point.x, p.point.y, cx, cy);
      const int n = std::ceil(radius_ / grid.getResolution()) + 1;
      for (int j = std::max(j0, cy - n); j < std::min(j1, cy + n + 1); ++j) {
        for (int i = std::max(i0, cx - n); i < std::min(i1, cx + n + 1); ++i) {
          double x, y;
          grid.mapToWorld(i, j, x, y);
          if (std::hypot(x - p.point.x, y - p.point.y) <= radius_) {
            grid.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
          }
        }
      }
    }
  }
};
}
PLUGINLIB_EXPORT_CLASS(dummy_layer::DummyLayer, nav2_costmap_2d::Layer)
