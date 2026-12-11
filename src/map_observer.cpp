// Read-only native active-map observer. It does not authorize shoulder execution.
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRules.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <cmath>
#include <iomanip>
#include <sstream>

class MapObserver : public rclcpp::Node
{
public:
  MapObserver() : Node("emergency_yield_map_observer")
  {
    output_ = create_publisher<std_msgs::msg::String>(
      "/v2x/emergency_yield/active_map", rclcpp::QoS(1).transient_local());
    heartbeat_ = create_publisher<std_msgs::msg::Empty>("/v2x/emergency_yield/map_heartbeat", 1);
    sub_ = create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
      "/map/vector_map", rclcpp::QoS(1).transient_local(),
      [this](autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg) { load(*msg); });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      if (valid_) heartbeat_->publish(std_msgs::msg::Empty{});
    });
  }
private:
  bool valid_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr output_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  void load(const autoware_map_msgs::msg::LaneletMapBin & msg)
  {
    std_msgs::msg::String out;
    valid_ = false;
    try {
      if (msg.header.frame_id != "map") throw std::runtime_error("map frame is not map");
      auto map = std::make_shared<lanelet::LaneletMap>();
      lanelet::traffic_rules::TrafficRulesPtr rules;
      lanelet::routing::RoutingGraphPtr graph;
      lanelet::utils::conversion::fromBinMsg(msg, map, &rules, &graph);
      if (!graph || !rules) throw std::runtime_error("routing graph unavailable");
      size_t shoulders = 0;
      for (const auto & lane : map->laneletLayer) {
        if (lane.attributeOr("subtype", std::string()) == "road_shoulder") ++shoulders;
      }
      std::ostringstream s;
      s << std::setprecision(17) << "{\"valid\":true,\"frame_id\":\"map\",\"shoulder_count\":"
        << shoulders << ",\"lanes\":{";
      auto points = [&s](const auto & line) {
        bool initial = true;
        for (const auto & p : line) {
          if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
            throw std::runtime_error("nonfinite active map point");
          }
          if (!initial) s << ',';
          initial = false;
          s << '[' << p.x() << ',' << p.y() << ']';
        }
      };
      // Raw map facts only. Eligibility policy (boundary line types, turn
      // direction, intersection proximity) is applied by shoulder_rules.py.
      auto text = [&s](const std::string & value) {
        s << '"';
        for (const char c : value) {
          if (c == '"' || c == '\\') s << '\\';
          if (static_cast<unsigned char>(c) >= 0x20) s << c;
        }
        s << '"';
      };
      auto lane_facts = [&](const lanelet::ConstLanelet & lane) {
        s << ",\"turn_direction\":"; text(lane.attributeOr("turn_direction", std::string()));
        s << ",\"intersection_area\":";
        text(lane.hasAttribute("intersection_area") ? lane.attribute("intersection_area").value() : std::string());
      };
      bool first = true;
      for (const auto & lane : map->laneletLayer) {
        if (lane.attributeOr("subtype", std::string()) != "road" || !rules->canPass(lane)) continue;
        if (lane.centerline().size() < 2) throw std::runtime_error("degenerate road lane");
        if (!first) s << ',';
        first = false;
        s << '"' << lane.id() << "\":{\"center\":[";
        points(lane.centerline());
        // Road elevation: Autoware's mission planner gives a route goal the
        // height of the route lanelet, not of the (possibly sloped) shoulder.
        s << "],\"center3d\":[";
        bool first_road_point = true;
        for (const auto & point : lane.centerline()) {
          if (!std::isfinite(point.z())) throw std::runtime_error("nonfinite road elevation");
          if (!first_road_point) s << ',';
          first_road_point = false;
          s << '[' << point.x() << ',' << point.y() << ',' << point.z() << ']';
        }
        s << "],\"polygon\":["; points(lane.polygon2d());
        s << "],\"following\":[";
        bool initial = true;
        for (const auto & next : graph->following(lane)) {
          if (!initial) s << ',';
          initial = false; s << next.id();
        }
        s << "],\"adjacent\":[";
        initial = true;
        for (const auto & next : {graph->left(lane), graph->right(lane),
                                 graph->adjacentLeft(lane), graph->adjacentRight(lane)}) {
          if (!next) continue;
          if (!initial) s << ',';
          initial = false; s << next->id();
        }
        s << "]";
        lane_facts(lane);
        s << ",\"right_shoulders\":[";
        initial = true;
        // Same native boundary identity and orientation as RouteHandler::getRightShoulderLanelet.
        // This is adjacency evidence, NOT permission to cross or an executable maneuver.
        for (const auto & other : map->laneletLayer.findUsages(lane.rightBound())) {
          if (other.attributeOr("subtype", std::string()) != "road_shoulder" ||
              other.leftBound() != lane.rightBound()) continue;
          if (!initial) s << ',';
          initial = false; s << other.id();
        }
        // Shared boundary line type/subtype (no permission is decided here).
        s << "],\"right_shoulder_boundaries\":{";
        initial = true;
        for (const auto & other : map->laneletLayer.findUsages(lane.rightBound())) {
          if (other.attributeOr("subtype", std::string()) != "road_shoulder" ||
              other.leftBound() != lane.rightBound()) continue;
          if (!initial) s << ',';
          initial = false;
          s << '"' << other.id() << "\":{\"type\":";
          text(lane.rightBound().attributeOr("type", std::string()));
          s << ",\"subtype\":"; text(lane.rightBound().attributeOr("subtype", std::string()));
          s << '}';
        }
        s << "}}";
      }
      if (first) throw std::runtime_error("no traversable road lanelets");
      s << "},\"shoulders\":{";
      first = true;
      for (const auto & lane : map->laneletLayer) {
        if (lane.attributeOr("subtype", std::string()) != "road_shoulder") continue;
        if (!first) s << ',';
        first = false;
        s << '"' << lane.id() << "\":{\"center\":["; points(lane.centerline());
        s << "],\"center3d\":[";
        bool first_point = true;
        for (const auto & point : lane.centerline()) {
          if (!std::isfinite(point.z())) throw std::runtime_error("nonfinite shoulder elevation");
          if (!first_point) s << ',';
          first_point = false;
          s << '[' << point.x() << ',' << point.y() << ',' << point.z() << ']';
        }
        s << "],\"polygon\":["; points(lane.polygon2d());
        s << "],\"left\":["; points(lane.leftBound());
        s << "],\"right\":["; points(lane.rightBound());
        const bool parking_refuge = lane.attributeOr("native_lane_type", std::string()) == "parking";
        s << "],\"native_lane_type\":\"" << (parking_refuge ? "parking" : "shoulder") << "\"";
        s << ",\"simulation_refuge\":" <<
          (lane.attributeOr("simulation_refuge", std::string()) == "yes" ? "true" : "false");
        lane_facts(lane);
        s << '}';
      }
      s << "},\"crosswalks\":[";
      first = true;
      for (const auto & lane : map->laneletLayer) {
        if (lane.attributeOr("subtype", std::string()) != "crosswalk") continue;
        if (!first) s << ',';
        first = false; s << '['; points(lane.polygon2d()); s << ']';
      }
      s << "],\"intersection_areas\":[";
      first = true;
      for (const auto & area : map->polygonLayer) {
        if (area.attributeOr("type", std::string()) != "intersection_area" || area.size() < 3) continue;
        if (!first) s << ',';
        first = false; s << '['; points(area); s << ']';
      }
      s << "],\"stop_lines\":[";
      first = true;
      for (const auto & line : map->lineStringLayer) {
        if (line.attributeOr("type", std::string()) != "stop_line" || line.size() < 2) continue;
        if (!first) s << ',';
        first = false; s << '['; points(line); s << ']';
      }
      s << "]}";
      out.data = s.str(); valid_ = true;
      RCLCPP_INFO(get_logger(), "Active map loaded; %zu shoulder lanelets (read-only candidate geometry)", shoulders);
    } catch (const std::exception & e) {
      out.data = "{\"valid\":false,\"reason\":\"active_map_unavailable\"}";
      RCLCPP_ERROR(get_logger(), "Map observation failed: %s", e.what());
    }
    output_->publish(out);
  }
};
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapObserver>());
  rclcpp::shutdown();
}
