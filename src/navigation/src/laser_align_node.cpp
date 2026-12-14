// Allineamento fine della base davanti al muro con il lidar anteriore (struttura dei nodi publisher/subscriber del
// pacchetto del corso ros2_package).
//
// Action server /platform/align_base: dopo che blocked_passage.py ha fermato la base davanti al passaggio bloccato,
// il nodo adatta una retta alla faccia del muro nella scansione e porta la base davanti alla faccia, alla distanza
// richiesta e rivolta verso di essa (come in Basiri et al., fig. 9: si va al punto, poi si ruota verso il muro). Il
// goal resta nel frame odom, così la base lo raggiunge anche quando il muro esce dal campo visivo. A ogni scansione,
// anche senza goal, il nodo pubblica su wall_segments i segmenti della scansione lunghi quanto la faccia del muro
// (Basiri et al., sez. 3.4), per il riconoscimento del passaggio bloccato in blocked_passage.py. Un muro visto da un
// angolo dà due facce in un unico tratto di scansione (la faccia lunga e la testata del muro): i tratti si dividono
// nei loro angoli prima di controllarne la lunghezza (fase 6.4).

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/align_base.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"


using std::placeholders::_1;
using std::placeholders::_2;
using AlignBase = husky_ur_interfaces::action::AlignBase;
using GoalHandleAlignBase = rclcpp_action::ServerGoalHandle<AlignBase>;


class LaserAlignNode : public rclcpp::Node
{
public:
  LaserAlignNode()
  : Node("laser_align_node")
  {
    search_angle_ = this->declare_parameter("search_angle", 0.5);         // rad, semiampiezza del cono di ricerca
    jump_distance_ = this->declare_parameter("jump_distance", 0.10);      // m, salto che chiude il segmento del muro
    corner_distance_ = this->declare_parameter("corner_distance", 0.03);  // m, un punto così lontano dalla corda è un angolo
    k_v_ = this->declare_parameter("k_v", 0.8);                           // 1/s, guadagno dell'errore di distanza
    k_w_ = this->declare_parameter("k_w", 1.0);                           // 1/s, guadagno dell'errore di direzione
    max_v_ = this->declare_parameter("max_v", 0.25);                      // m/s
    min_v_ = this->declare_parameter("min_v", 0.05);                      // m/s, verso il punto del goal: niente coda lenta
    max_w_ = this->declare_parameter("max_w", 0.3);                       // rad/s, rotazioni lente: slittamento dello skid-steer
    align_angle_ = this->declare_parameter("align_angle", 0.5);           // rad, oltre questa direzione la base gira soltanto
    tolerance_distance_ = this->declare_parameter("tolerance_distance", 0.05);  // m, punto del goal raggiunto
    tolerance_angle_ = this->declare_parameter("tolerance_angle", 0.02);        // rad
    tolerance_normal_ = this->declare_parameter("tolerance_normal", 0.02);    // m, distanza dalla faccia alla fine
    reposition_distance_ = this->declare_parameter("reposition_distance", 0.10);  // m, riparte se si è allontanata
    track_distance_ = this->declare_parameter("track_distance", 0.30);    // m, raggio di ricerca attorno al muro precedente
    hint_distance_ = this->declare_parameter("hint_distance", 0.40);      // m, raggio di ricerca attorno all'indicazione del muro
    segment_radius_ = this->declare_parameter("segment_radius", 0.45);    // m, punti del muro entro questa distanza dal seme
    wall_length_ = this->declare_parameter("wall_length", 0.40);          // m, faccia del muro
    length_tolerance_ = this->declare_parameter("length_tolerance", 0.05);  // m, faccia vista per intero
    min_points_ = this->declare_parameter("min_points", 5);               // punti necessari per adattare la retta
    lost_timeout_ = this->declare_parameter("lost_timeout", 2.0);         // s, muro non visto: il goal fallisce
    min_clearance_ = this->declare_parameter("min_clearance", 0.60);      // m, raggio circoscritto dell'ingombro
    min_target_distance_ = this->declare_parameter("min_target_distance", 0.75);  // m, goal più vicini rifiutati
    odom_frame_ = this->declare_parameter("odom_frame", std::string("odom"));  // frame in cui si tiene il goal
    base_frame_ = this->declare_parameter("base_frame", std::string("base_footprint"));  // frame della base
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // nomi di topic relativi, rimappati dal launch file (cmd_vel: l'ingresso di allineamento di twist_mux)
    cmd_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    segments_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("wall_segments", 10);
    scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", 10, std::bind(&LaserAlignNode::scan_callback, this, _1));
  

    action_server_ = rclcpp_action::create_server<AlignBase>(this, "/platform/align_base",
      std::bind(&LaserAlignNode::handle_goal, this, _1, _2),
      std::bind(&LaserAlignNode::handle_cancel, this, _1),
      std::bind(&LaserAlignNode::handle_accepted, this, _1));

    RCLCPP_INFO(this->get_logger(), "Waiting for alignment goals on /platform/align_base");
  }

private:
  // come finisce un goal
  enum class Outcome { kSucceeded, kAborted, kCanceled };

  // action server (tutorial "Writing an action server and client (C++)"): un allineamento alla volta
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                          std::shared_ptr<const AlignBase::Goal> goal)
  {
    (void)uuid;
    if (goal_handle_) {
      RCLCPP_WARN(this->get_logger(), "Alignment goal rejected: an alignment is already running");
      return rclcpp_action::GoalResponse::REJECT;
    }
    // la base gira sul posto vicino al bersaglio: la faccia deve restare oltre il raggio circoscritto della base,
    // con margine (in una prova a 0,70 m la base aveva fatto cadere il muro)
    if (goal->target_distance < min_target_distance_) {
      RCLCPP_WARN(this->get_logger(), "Alignment goal rejected: target distance below %.2f m",
        min_target_distance_);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleAlignBase> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(this->get_logger(), "Cancel request received");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // nessun thread di esecuzione come nel tutorial: scan_callback esegue l'allineamento a ogni scansione e chiude il
  // goal
  void handle_accepted(const std::shared_ptr<GoalHandleAlignBase> goal_handle)
  {
    goal_handle_ = goal_handle;
    target_distance_ = goal_handle->get_goal()->target_distance;
    has_goal_ = false;       // nessun goal finché non si vede il muro: lo si cerca nel cono davanti alla base
    // oppure attorno all'indicazione del muro data dal goal, se c'è (per esempio il muro visto dalla telecamera),
    // tenuta in odom
    has_hint_ = false;
    has_whole_ = false;
    const auto & hint = goal_handle->get_goal()->wall_hint;
    if (!hint.header.frame_id.empty()) {
      tf2::Transform hint_frame;
      if (lookup_pose(odom_frame_, hint.header.frame_id, hint_frame)) {
        wall_odom_ = hint_frame * tf2::Vector3(hint.point.x, hint.point.y, 0.0);
        wall_odom_.setZ(0.0);
        has_hint_ = true;
      }
    }
    at_goal_ = false;
    last_seen_ = this->now();
    RCLCPP_INFO(this->get_logger(), "Aligning the base: facing the wall, face at %.2f m", target_distance_);
  }

  // retta adattata ai punti di un segmento (minimi quadrati totali): baricentro, direzione (asse principale dei
  // punti), normale che punta dall'origine della base dentro il muro, lunghezza (estensione dei punti lungo la
  // direzione)
  struct Line
  {
    tf2::Vector3 centre, direction, normal;
    double length;
  };

  static Line fit_line(const std::vector<tf2::Vector3> & points)
  {
    Line line;
    line.centre = tf2::Vector3(0.0, 0.0, 0.0);
    for (const auto & p : points) {
      line.centre += p;
    }
    line.centre /= static_cast<double>(points.size());
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (const auto & p : points) {
      const tf2::Vector3 d = p - line.centre;
      sxx += d.x() * d.x();
      syy += d.y() * d.y();
      sxy += d.x() * d.y();
    }
    const double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);   // direzione della faccia
    line.direction = tf2::Vector3(std::cos(phi), std::sin(phi), 0.0);
    line.normal = tf2::Vector3(-std::sin(phi), std::cos(phi), 0.0);
    if (line.normal.dot(line.centre) < 0.0) {
      line.normal = -line.normal;
    }
    double low = 0.0, high = 0.0;
    for (const auto & p : points) {
      const double s = (p - line.centre).dot(line.direction);
      low = std::min(low, s);
      high = std::max(high, s);
    }
    line.length = high - low;
    return line;
  }

  // facce di un tratto di scansione (punti in ordine di scansione): il tratto si divide nel punto più lontano dalla
  // corda tra i suoi estremi, finché quel punto dista dalla corda più di corner_distance (divisione ricorsiva del
  // metodo split-and-merge). Un muro visto da un angolo dà la faccia lunga e la testata
  void split_at_corners(const std::vector<tf2::Vector3> & points, std::vector<std::vector<tf2::Vector3>> & faces) const
  {
    const int n = points.size();
    if (n >= 3) {
      const tf2::Vector3 & a = points.front();
      const tf2::Vector3 chord = points.back() - a;
      const double length = chord.length();
      int corner = -1;
      double farthest = corner_distance_;
      for (int i = 1; i < n - 1 && length > 0.0; ++i) {
        const double d = std::abs(chord.cross(points[i] - a).z()) / length;   // distanza dalla corda
        if (d > farthest) {
          farthest = d;
          corner = i;
        }
      }
      if (corner > 0) {
        // il punto d'angolo appartiene a tutte e due le facce
        split_at_corners(std::vector<tf2::Vector3>(points.begin(), points.begin() + corner + 1), faces);
        split_at_corners(std::vector<tf2::Vector3>(points.begin() + corner, points.end()), faces);
        return;
      }
    }
    faces.push_back(points);
  }

  // segmenti della scansione lunghi quanto la faccia del muro (Basiri et al., sez. 3.4, fig. 9). La scansione si
  // divide nei raggi senza eco, dove due punti consecutivi distano più di jump_distance, e negli angoli. Ogni
  // segmento si pubblica per blocked_passage.py come centro e normale (asse x, dalla base dentro il muro) nel frame
  // della base, all'istante della scansione
  void publish_wall_segments(const sensor_msgs::msg::LaserScan & msg, const std::vector<tf2::Vector3> & points,
                             const std::vector<bool> & valid)
  {
    geometry_msgs::msg::PoseArray segments;
    segments.header.stamp = msg.header.stamp;
    segments.header.frame_id = base_frame_;
    std::vector<tf2::Vector3> segment;
    const int n = points.size();
    for (int i = 0; i <= n; ++i) {
      const bool ends = i == n || !valid[i] ||
        (!segment.empty() && points[i].distance(segment.back()) > jump_distance_);
      if (ends) {
        std::vector<std::vector<tf2::Vector3>> faces;
        split_at_corners(segment, faces);
        for (const auto & face : faces) {
          if (static_cast<int>(face.size()) < min_points_) {
            continue;
          }
          const Line line = fit_line(face);
          if (std::abs(line.length - wall_length_) <= length_tolerance_) {
            geometry_msgs::msg::Pose pose;
            pose.position.x = line.centre.x();
            pose.position.y = line.centre.y();
            tf2::Quaternion facing;
            facing.setRPY(0.0, 0.0, std::atan2(line.normal.y(), line.normal.x()));
            pose.orientation = tf2::toMsg(facing);
            segments.poses.push_back(pose);
          }
        }
        segment.clear();
      }
      if (i < n && valid[i]) {
        segment.push_back(points[i]);
      }
    }
    segments_publisher_->publish(segments);
  }

  void scan_callback(const sensor_msgs::msg::LaserScan & msg)
  {
    // posa del lidar nel frame della base (giunto fisso, letta una volta)
    if (!lidar_found_) {
      lidar_found_ = lookup_pose(base_frame_, msg.header.frame_id, lidar_);
      if (!lidar_found_) {
        return;
      }
    }

    // punti della scansione nel frame della base, calcolati una volta: coordinate polari nel frame del lidar,
    // spostate della posa del lidar; valid è false dove il raggio non ha eco
    const int n = msg.ranges.size();
    std::vector<tf2::Vector3> points(n);
    std::vector<bool> valid(n, false);
    for (int i = 0; i < n; ++i) {
      const double r = msg.ranges[i];
      if (r > msg.range_min && r < msg.range_max) {
        const double a = msg.angle_min + i * msg.angle_increment;
        points[i] = lidar_ * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0.0);
        points[i].setZ(0.0);   // il piano della scansione: si usano solo x e y
        valid[i] = true;
      }
    }
    publish_wall_segments(msg, points, valid);

    // nessun goal: nessun comando, la base la guida Nav2 sullo stesso topic
    if (!goal_handle_) {
      return;
    }
    // goal annullato dal client: ferma la base e chiude il goal
    if (goal_handle_->is_canceling()) {
      end_goal(Outcome::kCanceled, "Alignment canceled");
      return;
    }

    // posa della base nel frame odom (odometria)
    tf2::Transform base;
    if (!lookup_pose(odom_frame_, base_frame_, base)) {
      stop();
      return;
    }
    const tf2::Transform odom_to_base = base.inverse();   // coordinate odom -> coordinate della base

    // centro atteso del muro nel frame della base: l'ultimo centro visto (o l'indicazione), tenuto in odom
    const tf2::Vector3 track = odom_to_base * wall_odom_;

    // seme del segmento del muro. Muro non ancora visto: il punto più vicino nel cono di ricerca davanti alla base,
    // oppure il punto più vicino all'indicazione del muro. Poi: il punto più vicino al centro atteso del muro, così
    // si segue il muro mentre la base si muove invece di saltare sugli stipiti della porta
    int seed = -1;
    double best = 0.0;
    for (int i = 0; i < n; ++i) {
      if (!valid[i]) {
        continue;
      }
      const tf2::Vector3 & p = points[i];
      double key;
      if (has_goal_ || has_hint_) {
        key = p.distance(track);
        if (key > (has_goal_ ? track_distance_ : hint_distance_)) {
          continue;
        }
      } else {
        const double a = msg.angle_min + i * msg.angle_increment;
        if (std::abs(a) > search_angle_) {
          continue;
        }
        key = msg.ranges[i];
      }
      if (seed < 0 || key < best) {
        seed = i;
        best = key;
      }
    }

    // segmento del muro: punti accanto al seme, da entrambi i lati, fino a un salto più grande di jump_distance o
    // oltre segment_radius dal seme (il muro è lungo 0,40 m: gli stipiti della porta non ne fanno parte)
    int low = seed, high = seed;
    if (seed >= 0) {
      for (int dir : {-1, 1}) {
        int last = seed;
        for (int i = seed + dir; i >= 0 && i < n; i += dir) {
          if (!valid[i] || points[i].distance(points[last]) > jump_distance_ ||
            points[i].distance(points[seed]) > segment_radius_)
          {
            break;
          }
          last = i;
        }
        (dir < 0 ? low : high) = last;
      }
    }
    // visto da un angolo il segmento contiene la faccia lunga e la testata del muro: la faccia è il tratto più lungo
    // tra gli angoli (la testata è lunga 0,10 m). Una faccia sola, non tutte e due: la loro retta comune darebbe una
    // normale sbagliata
    std::vector<tf2::Vector3> wall;
    int faces_seen = 0;
    if (seed >= 0) {
      std::vector<std::vector<tf2::Vector3>> faces;
      split_at_corners(std::vector<tf2::Vector3>(points.begin() + low, points.begin() + high + 1), faces);
      faces_seen = faces.size();
      double longest = -1.0;
      for (const auto & face : faces) {
        const double length = face.front().distance(face.back());
        if (static_cast<int>(face.size()) >= min_points_ && length > longest) {
          longest = length;
          wall = face;
        }
      }
    }
    const bool seen = static_cast<int>(wall.size()) >= min_points_;

    double face_distance = 0.0;
    if (seen) {
      // retta della faccia del muro: baricentro, normale che punta dalla base dentro il muro, lunghezza della faccia
      // vista
      const Line line = fit_line(wall);
      tf2::Vector3 c = line.centre;
      tf2::Vector3 normal = line.normal;

      // vista solo in parte (un estremo fuori dal campo visivo del lidar, o nascosto), il baricentro non è il centro
      // del muro e la retta è tirata dalla testata: si tiene la faccia vista per intero l'ultima volta, in odom (il
      // muro non si muove)
      const bool whole = line.length >= wall_length_ - length_tolerance_;
      const double base_yaw = tf2::getYaw(base.getRotation());
      if (whole || !has_whole_) {
        normal_yaw_odom_ = std::atan2(normal.y(), normal.x()) + base_yaw;
        has_whole_ = whole;
      } else {
        c = track;
        normal = tf2::Vector3(std::cos(normal_yaw_odom_ - base_yaw), std::sin(normal_yaw_odom_ - base_yaw), 0.0);
      }
      const double normal_yaw = std::atan2(normal.y(), normal.x());

      // sicurezza: faccia più vicina del raggio circoscritto, la base colpirebbe il muro girando. Distanza dalla
      // faccia, non dalla sua retta: vista da un angolo, la base può essere a fianco del muro, vicina alla retta
      // della faccia ma lontana dalla faccia
      face_distance = normal.dot(c);
      const double along = std::max(std::abs(normal.y() * c.x() - normal.x() * c.y()) - 0.5 * wall_length_, 0.0);
      if (std::hypot(face_distance, along) < min_clearance_) {
        end_goal(Outcome::kAborted, "too close to the wall", face_distance, normal_yaw);
        return;
      }

      // posa del goal: sulla normale per il centro della faccia, a target_distance, asse x lungo la normale.
      // Costruita nel frame della base, tenuta in odom insieme al centro del muro
      tf2::Quaternion facing;
      facing.setRPY(0.0, 0.0, normal_yaw);
      goal_odom_ = base * tf2::Transform(facing, c - target_distance_ * normal);
      wall_odom_ = base * c;
      has_goal_ = true;
      last_seen_ = this->now();
    } else if (!has_goal_) {
      // muro mai visto da quando il goal è stato accettato: nessun goal verso cui andare
      stop();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wall not found in the scan");
      check_lost("wall not found in the scan");
      return;
    }

    // posa del goal nel frame attuale della base: la sua posizione è l'errore di posizione, il suo yaw l'errore di
    // yaw
    const tf2::Transform goal = odom_to_base * goal_odom_;
    const double gx = goal.getOrigin().x();
    const double gy = goal.getOrigin().y();
    const double e_p = std::hypot(gx, gy);                  // distanza del centro della base dal punto del goal
    const double e_psi = tf2::getYaw(goal.getRotation());   // in (-pi, pi], da atan2

    // diagnostica, una volta al secondo: muro visibile, punto del goal (frame della base), errori
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "seen %d, points %zu, faces %d, goal (%.2f, %.2f), e_p %.3f, e_psi %.3f, at_goal %d",
      seen, wall.size(), faces_seen, gx, gy, e_p, e_psi, at_goal_);

    // feedback dell'action a ogni scansione (10 Hz)
    auto feedback = std::make_shared<AlignBase::Feedback>();
    feedback->position_error = e_p;
    feedback->yaw_error = e_psi;
    goal_handle_->publish_feedback(feedback);

    // punto del goal raggiunto: da qui solo rotazione; riparte solo se la base si allontana (isteresi)
    if (e_p < tolerance_distance_) {
      at_goal_ = true;
    } else if (e_p > reposition_distance_) {
      at_goal_ = false;
    }

    geometry_msgs::msg::Twist cmd;
    if (!at_goal_) {
      // verso il punto del goal: gira verso di esso mentre avanza (all'indietro se è dietro la base)
      double heading = std::atan2(gy, gx);
      double direction = 1.0;
      if (std::abs(heading) > M_PI / 2.0) {
        heading = std::atan2(-gy, -gx);
        direction = -1.0;
      }
      cmd.angular.z = std::clamp(k_w_ * heading, -max_w_, max_w_);
      // gira e avanza insieme: la velocità in avanti è scalata per cos(heading), così la base rallenta quando non è
      // rivolta verso il goal; oltre align_angle gira soltanto, per non allontanarsi dal goal
      if (std::abs(heading) < align_angle_) {
        cmd.linear.x = direction * std::clamp(k_v_ * e_p, min_v_, max_v_) * std::cos(heading);
      }
    } else if (std::abs(e_psi) > tolerance_angle_) {
      // verso il muro: ruota sul posto finché l'asse x della base non è lungo la normale
      cmd.angular.z = std::clamp(k_w_ * e_psi, -max_w_, max_w_);
    } else if (!seen) {
      // al goal e rivolta verso il muro, ma il muro non è nella scansione: non è più dov'era
      stop();
      check_lost("wall not found at the goal");
      return;
    } else if (std::abs(face_distance - target_distance_) > tolerance_normal_) {
      // rivolta verso il muro: corregge la distanza lungo la normale con un moto rettilineo, mantenendo la direzione
      cmd.linear.x = std::clamp(k_v_ * (face_distance - target_distance_), -max_v_, max_v_);
      cmd.angular.z = std::clamp(k_w_ * e_psi, -max_w_, max_w_);
    } else {
      RCLCPP_INFO(this->get_logger(),
        "Base aligned: wall face at %.3f m, yaw error %.3f rad, position error %.3f m (%zu points)",
        face_distance, e_psi, e_p, wall.size());
      end_goal(Outcome::kSucceeded, "Base aligned", face_distance, e_psi);
      return;
    }
    cmd_publisher_->publish(cmd);
  }

  void stop()
  {
    cmd_publisher_->publish(geometry_msgs::msg::Twist());
  }

  // chiude il goal se il muro non si vede da lost_timeout secondi
  void check_lost(const std::string & reason)
  {
    if ((this->now() - last_seen_).seconds() > lost_timeout_) {
      end_goal(Outcome::kAborted, reason);
    }
  }

  // posa di `child` in `parent` da TF; false, con un avviso, se non è disponibile
  bool lookup_pose(const std::string & parent, const std::string & child, tf2::Transform & pose)
  {
    try {
      tf2::fromMsg(tf_buffer_->lookupTransform(parent, child, tf2::TimePointZero).transform, pose);
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Pose of %s in %s not available: %s", child.c_str(), parent.c_str(), ex.what());
      return false;
    }
  }

  // chiude il goal in esecuzione con il suo risultato, fermando la base
  void end_goal(Outcome outcome, const std::string & message, double wall_distance = 0.0, double yaw_error = 0.0)
  {
    stop();
    auto result = std::make_shared<AlignBase::Result>();
    result->success = (outcome == Outcome::kSucceeded);
    result->message = message;
    result->wall_distance = wall_distance;
    result->yaw_error = yaw_error;
    if (outcome == Outcome::kSucceeded) {
      goal_handle_->succeed(result);
    } else if (outcome == Outcome::kAborted) {
      goal_handle_->abort(result);
      RCLCPP_WARN(this->get_logger(), "Alignment aborted: %s", message.c_str());
    } else {
      goal_handle_->canceled(result);
      RCLCPP_INFO(this->get_logger(), "Alignment canceled");
    }
    goal_handle_.reset();
  }




  double target_distance_, search_angle_, jump_distance_, corner_distance_;
  double k_v_, k_w_, max_v_, min_v_, max_w_, align_angle_;
  double tolerance_distance_, tolerance_angle_, tolerance_normal_;
  double reposition_distance_, track_distance_, hint_distance_, segment_radius_, lost_timeout_, min_clearance_;
  double min_target_distance_;
  double wall_length_, length_tolerance_;
  int min_points_;
  std::string odom_frame_, base_frame_;

  // posa del goal e centro del muro nel frame odom, validi da quando il muro è stato visto; fase del controllo
  bool has_goal_ = false;
  bool has_hint_ = false;
  bool has_whole_ = false;         // la faccia è stata vista per intero: normal_yaw_odom_ e wall_odom_ sono affidabili
  double normal_yaw_odom_ = 0.0;
  bool at_goal_ = false;
  tf2::Transform goal_odom_ = tf2::Transform::getIdentity();
  tf2::Vector3 wall_odom_{0.0, 0.0, 0.0};
  rclcpp::Time last_seen_;    // ultima scansione con il muro, per interrompere quando si perde

  // posa del lidar nel frame della base, letta una volta da TF
  bool lidar_found_ = false;
  tf2::Transform lidar_ = tf2::Transform::getIdentity();

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr segments_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp_action::Server<AlignBase>::SharedPtr action_server_;
  std::shared_ptr<GoalHandleAlignBase> goal_handle_;   // goal in esecuzione, null se non ce n'è
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserAlignNode>());
  rclcpp::shutdown();
  return 0;
}