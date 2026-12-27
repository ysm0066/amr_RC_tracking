#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>
#include "nav2_costmap_2d/layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace dummy_layer_v3_6
{
using Point = geometry_msgs::msg::PointStamped;

// 더미 회피 옵션용 Nav2 플러그인이다. Python이 보낸 map 고정점 또는 odom 관측을 받아 비용지도에 통행할 수 없는 원으로 표시한다.
// observe가 관측을 모으고, updateBounds가 다시 계산할 범위를 정하고, updateCosts가 해당 칸의 비용을 쓴다.
class DummyLayer : public nav2_costmap_2d::Layer
{
  std::mutex mutex_;
  // observations_는 수신한 원래 좌표, drawn_은 비용지도 좌표로 변환해 그릴 점들이다.
  std::vector<Point> observations_, drawn_;
  double radius_, hold_;
  rclcpp::Subscription<Point>::SharedPtr sub_, fixed_sub_;

  double age(const Point & p) const
  {
    return (clock_->now() - rclcpp::Time(p.header.stamp, clock_->get_clock_type())).seconds();
  }

  // /fixed의 map 한 점이 들어오면 기존 목록을 교체한다. 이 점이 남아 있는 동안 odom 입력은 무시한다.
  // 일반 odom 관측끼리만 4 cm 이내의 점을 합친다. 발행 중단이나 통신 단절로 갱신이 끊기면 만료될 수 있다.
  void observe(const Point & p, bool fixed = false)
  {
    if (p.header.frame_id != (fixed ? "map" : "odom") || !std::isfinite(p.point.x) ||
      !std::isfinite(p.point.y) || !std::isfinite(p.point.z) || age(p) > 0.5 || age(p) < -0.1)
    {
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    if (fixed) {
      observations_.assign(1, p);
      return;
    }
    if (!observations_.empty() && observations_.front().header.frame_id == "map") {return;}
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
    // Python의 FixedDummy.publish가 여기에 연결된다. 전역과 지역 비용지도가 각각 같은 점을 받는다.
    fixed_sub_ = node->create_subscription<Point>(topic + "/fixed", 1,
      [this](Point::ConstSharedPtr p) {observe(*p, true);});
    enabled_ = current_ = true;
  }

  // Nav2 복구가 발생해도 최근 관측을 즉시 잊지 않는다. 시간 만료는 아래 updateBounds에서 처리한다.
  bool isClearable() override {return false;}
  void reset() override {}  // Recovery must not erase a recently seen obstacle.

  // 예전 원의 영역도 포함해야 만료된 자리를 앞선 지도 계층의 값으로 다시 채울 수 있다.
  // 고정점은 map에 남고, odom을 사용하는 지역 지도 쪽만 최신 TF에 맞춰 이동한다.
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
    // 이전 위치와 새 위치 모두 갱신 범위에 넣어 좌표 보정 뒤 옛 위치에 원이 남지 않게 한다.
    for (const auto & p : drawn_) {include(p);}
    std::lock_guard<std::mutex> guard(mutex_);
    observations_.erase(std::remove_if(observations_.begin(), observations_.end(),
      [this](const Point & p) {return age(p) > hold_ || age(p) < -0.1;}), observations_.end());
    const auto frame = layered_costmap_->getGlobalFrameID();
    geometry_msgs::msg::TransformStamped transform;
    const bool convert = !observations_.empty() && frame != observations_.front().header.frame_id;
    if (convert) {
      try {
        // 최신 TF를 사용해 map에 고정된 점을 현재 지역 비용지도의 좌표계로 옮긴다.
        transform = tf_->lookupTransform(frame, observations_.front().header.frame_id, tf2::TimePointZero);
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
      if (convert) {tf2::doTransform(p, out, transform);}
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
      // 먼저 원을 감싸는 사각형과 이번 갱신 범위가 겹치는 칸만 순회한다. 마지막에 실제 거리로 원을 자른다.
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
// plugins.xml에 적은 클래스가 Nav2의 Layer로 생성될 수 있도록 등록한다.
PLUGINLIB_EXPORT_CLASS(dummy_layer_v3_6::DummyLayer, nav2_costmap_2d::Layer)
