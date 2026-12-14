// Rilevamento del muro senza marker dall'immagine di profondità della telecamera sul polso, con PCL (fase 6.3).
// Struttura dei nodi publisher/subscriber del pacchetto del corso ros2_package.
//
// Nuvola di punti dall'immagine di profondità, portata nel frame del braccio, senza il pavimento (fascia di
// altezze), sottocampionata (VoxelGrid) e divisa in oggetti (clustering euclideo). Due controlli per ogni oggetto:
// - da lontano (posa di trasporto, telecamera rivolta in avanti): l'oggetto poggia sul pavimento, il suo punto più
//   alto è all'altezza del muro, la sua impronta non è più grande di quella del muro e la maggior parte dei suoi
//   punti è rossa nell'immagine a colori (fase 6.4: i muri rimovibili sono rossi, quelli dell'edificio no); la sua
//   posizione va su wall_detector/far, per dire che l'ostacolo davanti è il muro;
// - dall'alto (posa di osservazione): il piano orizzontale della sommità (RANSAC) e il bounding box orientato della
//   sommità (assi principali delle sue coordinate orizzontali) danno centro, dimensioni e direzione; il muro è
//   l'oggetto con la sommità di 0,40 x 0,10 m a 0,35 m dal pavimento. La sua posa esce nella stessa forma di quella
//   di ArUco: PoseStamped in arm_base_link, all'altezza della piastra di presa.

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "cv_bridge/cv_bridge.h"
#include "image_geometry/pinhole_camera_model.h"
#include "tf2/exceptions.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "pcl_conversions/pcl_conversions.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/console/print.h>

using std::placeholders::_1;
// punto della nuvola: posizione e, nell'intensità, 1 se il suo pixel è rosso, 0 se no. Il VoxelGrid fa la media
// dell'intensità dei punti di una cella, quindi l'intensità media di un oggetto è la frazione dei suoi punti rossi
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

class WallDetectorNode : public rclcpp::Node
{
public:
  WallDetectorNode()
  : Node("wall_detector_node")
  {
    reference_frame_ = this->declare_parameter("reference_frame", std::string("arm_base_link"));  // frame della posa
    floor_frame_ = this->declare_parameter("floor_frame", std::string("base_footprint"));  // a terra
    stride_ = this->declare_parameter("stride", 1);                   // un pixel ogni stride, in u e in v (immagine
                                                                      // 320 x 240: gli stessi punti di 640 x 480 con 2)
    leaf_size_ = this->declare_parameter("leaf_size", 0.005);         // m, cella del VoxelGrid
    min_height_ = this->declare_parameter("min_height", 0.20);        // m dal pavimento: i punti più bassi vengono tolti
    max_height_ = this->declare_parameter("max_height", 1.00);        // m dal pavimento
    cluster_tolerance_ = this->declare_parameter("cluster_tolerance", 0.03);  // m tra i punti di uno stesso oggetto
    min_points_ = this->declare_parameter("min_points", 50);          // punti di un oggetto e della sua sommità
    plane_distance_ = this->declare_parameter("plane_distance", 0.01);  // m dal piano della sommità (RANSAC)
    plane_angle_ = this->declare_parameter("plane_angle", 0.15);      // rad tra la normale della sommità e la verticale
    long_side_ = this->declare_parameter("long_side", 0.40);          // m, sommità del muro
    short_side_ = this->declare_parameter("short_side", 0.10);        // m
    top_height_ = this->declare_parameter("top_height", 0.355);       // m, sommità della piastra di presa sopra il pavimento
    size_tolerance_ = this->declare_parameter("size_tolerance", 0.04);  // m, su lati e altezza
    // colore dei muri rimovibili (diffuse 0.7, 0.2, 0.1 nel modello: tinta 10 gradi, saturazione 0,86)
    min_red_fraction_ = this->declare_parameter("min_red_fraction", 0.5);  // punti rossi di un muro visto da lontano
    red_hue_tolerance_ = this->declare_parameter("red_hue_tolerance", 25.0);  // gradi dal rosso puro (tinta 0)
    min_saturation_ = this->declare_parameter("min_saturation", 0.5);  // bianco, grigio e nero non sono rossi
    min_value_ = this->declare_parameter("min_value", 0.15);           // luminosità: sotto, troppo scuro per capire il colore
    max_color_delay_ = this->declare_parameter("max_color_delay", 0.15);  // s tra l'immagine a colori e quella di profondità

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  
    // PCL stampa un errore ogni volta che RANSAC non trova la sommità, cosa normale per un muro visto da lontano con
    // la sommità di taglio. Il nodo controlla da sé il risultato, quindi PCL stampa solo i messaggi L_ALWAYS
    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);
    // nomi dei topic relativi, che il launch rimappa sui topic della telecamera sul polso
    info_subscription_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", 10, std::bind(&WallDetectorNode::info_callback, this, _1));
    // immagini a colori: tiene le ultime, per trovare quella scattata con ogni immagine di profondità
    color_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      "color_image", 1, std::bind(&WallDetectorNode::color_callback, this, _1));
    // coda di una sola immagine: si elabora la più recente e le più vecchie si scartano
    depth_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      "depth_image", 1, std::bind(&WallDetectorNode::depth_callback, this, _1));
    pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("wall_detector/pose", 10);
    // muri visti da lontano in un'immagine: posizione e yaw, nel frame del braccio
    far_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("wall_detector/far", 10);
    // sommità del muro trovata, da vedere in RViz
    top_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("wall_detector/top", 10);

    RCLCPP_INFO(this->get_logger(),
      "Wall detection from the depth image (PCL): pose on wall_detector/pose, from afar on wall_detector/far");
  }

private:
  // raggio di un pixel campionato nel frame ottico (z = 1): il punto del pixel è il raggio moltiplicato per la sua profondità
  struct PixelRay
  {
    int u, v;
    float x, y, z;
  };

  // parametri intrinseci della telecamera (modello pinhole), da camera_info. Non cambiano: i raggi dei pixel
  // campionati si calcolano una volta sola, non a ogni immagine
  void info_callback(const sensor_msgs::msg::CameraInfo & msg)
  {
    if (camera_ready_) {
      return;
    }
    image_geometry::PinholeCameraModel camera_model;
    camera_model.fromCameraInfo(msg);
    fx_ = camera_model.fx();
    for (int v = 0; v < static_cast<int>(msg.height); v += stride_) {
      for (int u = 0; u < static_cast<int>(msg.width); u += stride_) {
        const cv::Point3d ray = camera_model.projectPixelTo3dRay(cv::Point2d(u, v));
        rays_.push_back({u, v, static_cast<float>(ray.x), static_cast<float>(ray.y), static_cast<float>(ray.z)});
      }
    }
    camera_ready_ = true;
  }

  void color_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    colors_.push_back(msg);
    if (colors_.size() > 3) {
      colors_.pop_front();
    }
  }

  // immagine a colori scattata con l'immagine di profondità di stamp: quella con lo stesso stamp (la telecamera
  // RGB-D le genera insieme), altrimenti la più vicina entro max_color_delay; nullptr se non c'è
  sensor_msgs::msg::Image::ConstSharedPtr color_for(const rclcpp::Time & stamp) const
  {
    sensor_msgs::msg::Image::ConstSharedPtr best;
    double best_delay = max_color_delay_;
    for (const auto & color : colors_) {
      const double delay = std::abs((rclcpp::Time(color->header.stamp) - stamp).seconds());
      if (delay <= best_delay) {
        best = color;
        best_delay = delay;
      }
    }
    return best;
  }

  // il colore è rosso? Tinta entro red_hue_tolerance dal rosso, abbastanza saturo e luminoso. Tinta e saturazione
  // non cambiano con la luce sulla faccia (una faccia in ombra è più scura, non meno rossa)
  bool is_red(float r, float g, float b) const
  {
    const float high = std::max(r, std::max(g, b));
    const float low = std::min(r, std::min(g, b));
    if (high < min_value_ || high - low < min_saturation_ * high || r < high) {
      return false;
    }
    const float hue = 60.0f * (g - b) / (high - low);   // gradi, il rosso è 0 (il rosso è la componente più grande)
    return std::abs(hue) <= red_hue_tolerance_;
  }

  // bounding box orientato di una nuvola vista dall'alto, lungo gli assi principali delle sue coordinate
  // orizzontali (autovettori della loro covarianza 2 x 2): l'asse maggiore è lungo il lato lungo. Serve per
  // l'impronta di un oggetto (schiacciato sul pavimento) e per la sommità del muro (un piano orizzontale)
  struct Box
  {
    Eigen::Vector2f centre, major;
    float length, width;
  };

  static Box horizontal_box(const Cloud & cloud)
  {
    Eigen::Vector2f mean = Eigen::Vector2f::Zero();
    for (const auto & point : cloud.points) {
      mean += Eigen::Vector2f(point.x, point.y);
    }
    mean /= static_cast<float>(cloud.size());
    Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
    for (const auto & point : cloud.points) {
      const Eigen::Vector2f d = Eigen::Vector2f(point.x, point.y) - mean;
      covariance += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(covariance);
    Box box;
    box.major = solver.eigenvectors().col(1);   // autovalori in ordine crescente
    const Eigen::Vector2f minor(-box.major.y(), box.major.x());
    float major_low = 0.0f, major_high = 0.0f, minor_low = 0.0f, minor_high = 0.0f;
    for (const auto & point : cloud.points) {
      const Eigen::Vector2f d = Eigen::Vector2f(point.x, point.y) - mean;
      major_low = std::min(major_low, d.dot(box.major));
      major_high = std::max(major_high, d.dot(box.major));
      minor_low = std::min(minor_low, d.dot(minor));
      minor_high = std::max(minor_high, d.dot(minor));
    }
    box.length = major_high - major_low;
    box.width = minor_high - minor_low;
    box.centre = mean + 0.5f * (major_low + major_high) * box.major + 0.5f * (minor_low + minor_high) * minor;
    return box;
  }

  void depth_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    if (!camera_ready_) {
      return;
    }
    // posa della telecamera (frame ottico) e del pavimento nel frame del braccio
    Eigen::Isometry3d camera, floor;
    if (!lookup_pose(reference_frame_, msg->header.frame_id, camera) ||
      !lookup_pose(reference_frame_, floor_frame_, floor))
    {
      return;
    }
    const double floor_z = floor.translation().z();
    // immagine a colori dello stesso istante e delle stesse dimensioni di quella di profondità (pixel con gli stessi u, v)
    auto color_msg = color_for(rclcpp::Time(msg->header.stamp));
    if (color_msg && (color_msg->width != msg->width || color_msg->height != msg->height)) {
      color_msg = nullptr;
    }
    if (!color_msg) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "No colour image for the depth image: no wall seen from afar in this image");
    }
    cv_bridge::CvImageConstPtr color = color_msg ? cv_bridge::toCvShare(color_msg, "rgb8") : nullptr;

    // 1-3. Nuvola di punti nel frame del braccio, in un solo passaggio. Il raggio di ogni pixel campionato viene
    //      moltiplicato per la sua profondità (frame ottico) e spostato con la posa della telecamera. Restano solo i
    //      punti tra min_height e max_height dal pavimento, quindi il pavimento e i punti bassi spariscono. Ogni
    //      punto è segnato rosso o no dal suo pixel nell'immagine a colori.
    //      La fascia si taglia prima del VoxelGrid perché, con la portata di 10 m della telecamera, la nuvola intera
    //      ha più celle di leaf_size di quante il VoxelGrid ne sappia indicizzare (più di 2^31); la sola fascia no.
    //      Il ciclo usa semplici operazioni su float invece di Eigen: il pacchetto è compilato senza ottimizzazioni,
    //      e in quel caso i prodotti Eigen su ogni pixel di un'immagine sono abbastanza lenti da ritardare la posa
    cv_bridge::CvImageConstPtr depth = cv_bridge::toCvShare(msg, "32FC1");
    const Eigen::Matrix3f r = camera.linear().cast<float>();
    const Eigen::Vector3f t = camera.translation().cast<float>();
    const float r00 = r(0, 0), r01 = r(0, 1), r02 = r(0, 2), r10 = r(1, 0), r11 = r(1, 1), r12 = r(1, 2);
    const float r20 = r(2, 0), r21 = r(2, 1), r22 = r(2, 2), tx = t.x(), ty = t.y(), tz = t.z();
    const float z_low = floor_z + min_height_;
    const float z_high = floor_z + max_height_;
    Cloud::Ptr band(new Cloud);
    for (const auto & ray : rays_) {
      const float d = depth->image.ptr<float>(ray.v)[ray.u];
      if (std::isfinite(d) && d > 0.0f) {
        const float x = ray.x * d, y = ray.y * d, z = ray.z * d;
        const float pz = r20 * x + r21 * y + r22 * z + tz;
        if (pz >= z_low && pz <= z_high) {
          Point point;
          point.x = r00 * x + r01 * y + r02 * z + tx;
          point.y = r10 * x + r11 * y + r12 * z + ty;
          point.z = pz;
          point.intensity = 0.0f;
          if (color) {
            const cv::Vec3b & rgb = color->image.ptr<cv::Vec3b>(ray.v)[ray.u];
            point.intensity = is_red(rgb[0] / 255.0f, rgb[1] / 255.0f, rgb[2] / 255.0f) ? 1.0f : 0.0f;
          }
          band->push_back(point);
        }
      }
    }

    // 4. Un punto per ogni cella di leaf_size
    Cloud::Ptr above(new Cloud);
    pcl::VoxelGrid<Point> voxel;
    voxel.setInputCloud(band);
    voxel.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
    voxel.filter(*above);
    if (static_cast<int>(above->size()) < min_points_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Nothing above the floor");
      return;
    }

    // 5. Oggetti: gruppi di punti più vicini tra loro di cluster_tolerance
    pcl::search::KdTree<Point>::Ptr tree(new pcl::search::KdTree<Point>);
    tree->setInputCloud(above);
    std::vector<pcl::PointIndices> objects;
    pcl::EuclideanClusterExtraction<Point> clustering;
    clustering.setClusterTolerance(cluster_tolerance_);
    clustering.setMinClusterSize(min_points_);
    clustering.setMaxClusterSize(static_cast<int>(above->size()));
    clustering.setSearchMethod(tree);
    clustering.setInputCloud(above);
    clustering.extract(objects);

    geometry_msgs::msg::PoseArray far_walls;
    far_walls.header.stamp = msg->header.stamp;
    far_walls.header.frame_id = reference_frame_;
    for (const auto & indices : objects) {
      Cloud::Ptr object(new Cloud);
      pcl::copyPointCloud(*above, indices, *object);

      // 6. Controllo da lontano, sull'oggetto intero. È un muro se:
      //    - poggia sul pavimento, cioè scende fino al taglio a min_height;
      //    - il suo punto più alto è all'altezza del muro;
      //    - alla sua distanza copre nell'immagine almeno quanto la faccia più piccola del muro sopra il taglio
      //      (lato corto x altezza visibile). I pezzi di altri oggetti, tagliati da occlusioni o dal bordo
      //      dell'immagine, sono più piccoli. Punti per metro quadro: uno per pixel campionato, al massimo uno per
      //      cella del VoxelGrid;
      //    - la sua impronta non è più grande della sommità del muro;
      //    - almeno min_red_fraction dei suoi punti sono rossi.
      //    Prima vengono i controlli sul bounding box; solo gli oggetti che li passano hanno i controlli su impronta e colore
      Point object_min, object_max;
      pcl::getMinMax3D(*object, object_min, object_max);
      const double object_top = object_max.z - floor_z;
      const double object_bottom = object_min.z - floor_z;
      const Eigen::Vector3d object_centre(0.5 * (object_min.x + object_max.x), 0.5 * (object_min.y + object_max.y),
        0.5 * (object_min.z + object_max.z));
      const double range = (object_centre - camera.translation()).norm();
      const double spacing = std::max(stride_ * range / fx_, leaf_size_);
      const double min_points_far = short_side_ * (top_height_ - min_height_) / (spacing * spacing);
      bool seen = std::abs(object_top - top_height_) <= size_tolerance_ &&
        object_bottom <= min_height_ + size_tolerance_ &&
        static_cast<double>(object->size()) >= min_points_far;
      double far_yaw = 0.0;
      if (seen) {
        // impronta: bounding box orientato dell'oggetto schiacciato sul pavimento, così il controllo non dipende
        // dallo yaw del muro
        const Box footprint = horizontal_box(*object);
        seen = footprint.length <= long_side_ + size_tolerance_ && footprint.width <= short_side_ + size_tolerance_;
        far_yaw = wall_yaw(footprint.major);
      }
      double red_fraction = 0.0;
      if (seen) {
        for (const auto & point : object->points) {
          red_fraction += point.intensity;
        }
        red_fraction /= static_cast<double>(object->size());
        if (red_fraction < min_red_fraction_) {
          seen = false;
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Object of the size of the wall at [%.2f, %.2f], but only %.0f%% of it is red: not a removable wall",
            object_centre.x(), object_centre.y(), 100.0 * red_fraction);
        }
      }
      if (seen) {
        geometry_msgs::msg::Pose far;
        far.position.x = object_centre.x();
        far.position.y = object_centre.y();
        far.position.z = object_max.z;
        far.orientation = yaw_to_quaternion(far_yaw);
        far_walls.poses.push_back(far);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "Wall seen from afar at [%.2f, %.2f], yaw %.2f rad, %.2f m from the arm base (top at %.3f m, %zu points, "
          "at least %.0f, %.0f%% red)", far.position.x, far.position.y, far_yaw,
          std::hypot(far.position.x, far.position.y), object_top, object->size(), min_points_far,
          100.0 * red_fraction);
      }

      // 7. Sommità dell'oggetto: il piano orizzontale (normale entro plane_angle dalla verticale), con RANSAC
      pcl::SACSegmentation<Point> ransac;
      ransac.setOptimizeCoefficients(true);
      ransac.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
      ransac.setMethodType(pcl::SAC_RANSAC);
      ransac.setAxis(Eigen::Vector3f::UnitZ());
      ransac.setEpsAngle(plane_angle_);
      ransac.setDistanceThreshold(plane_distance_);
      ransac.setInputCloud(object);
      pcl::PointIndices top_indices;
      pcl::ModelCoefficients plane;
      ransac.segment(top_indices, plane);
      if (static_cast<int>(top_indices.indices.size()) < min_points_) {
        continue;
      }
      Cloud::Ptr top(new Cloud);
      pcl::copyPointCloud(*object, top_indices, *top);

      // 8. Bounding box orientato della sommità: centro, lati, direzione del lato lungo
      const Box box = horizontal_box(*top);
      const double length = box.length;
      const double width = box.width;

      // 9. Altezza della sommità: il suo punto più alto, la piastra di presa
      Point min_pt, max_pt;
      pcl::getMinMax3D(*top, min_pt, max_pt);
      const double height = max_pt.z - floor_z;

      // 10. È il muro? Sommità di long_side x short_side all'altezza giusta dal pavimento
      if (std::abs(length - long_side_) > size_tolerance_ || std::abs(width - short_side_) > size_tolerance_ ||
        std::abs(height - top_height_) > size_tolerance_)
      {
        // da lontano la sommità si vede quasi di taglio: è il muro, ma la sommità non si può misurare
        if (!seen) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Object with a top of %.3f x %.3f m at %.3f m: not the wall, or seen only in part",
            length, width, height);
        }
        continue;
      }

      // yaw del muro dal lato lungo della sommità
      const double yaw = wall_yaw(box.major);

      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = msg->header.stamp;
      pose.header.frame_id = reference_frame_;
      pose.pose.position.x = box.centre.x();
      pose.pose.position.y = box.centre.y();
      pose.pose.position.z = max_pt.z;
      pose.pose.orientation = yaw_to_quaternion(yaw);
      pose_publisher_->publish(pose);

      sensor_msgs::msg::PointCloud2 top_msg;
      pcl::toROSMsg(*top, top_msg);
      top_msg.header = pose.header;
      top_publisher_->publish(top_msg);

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Wall at [%.4f, %.4f, %.4f], yaw %.3f rad, top %.3f x %.3f m at %.3f m (%zu objects, %zu top points)",
        box.centre.x(), box.centre.y(), max_pt.z, yaw, length, width, height, objects.size(), top->size());
      break;   // un solo muro sotto la pinza: il primo oggetto che passa il controllo
    }
    if (!far_walls.poses.empty()) {
      far_publisher_->publish(far_walls);
    }
  }

  // yaw dell'asse x del muro, perpendicolare al lato lungo (asse maggiore della sommità o dell'impronta);
  // un rettangolo ruotato di pi è lo stesso, quindi lo yaw si riporta in (-pi/2, pi/2]
  static double wall_yaw(const Eigen::Vector2f & major)
  {
    double yaw = std::atan2(major.y(), major.x()) - M_PI / 2.0;
    yaw = std::atan2(std::sin(yaw), std::cos(yaw));
    if (yaw > M_PI / 2.0) {
      yaw -= M_PI;
    } else if (yaw <= -M_PI / 2.0) {
      yaw += M_PI;
    }
    return yaw;
  }

  static geometry_msgs::msg::Quaternion yaw_to_quaternion(double yaw)
  {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    geometry_msgs::msg::Quaternion msg;
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
    return msg;
  }

  // posa di `child` in `parent` dalla TF; false, con un avviso, se non è disponibile
  bool lookup_pose(const std::string & parent, const std::string & child, Eigen::Isometry3d & pose)
  {
    try {
      pose = tf2::transformToEigen(tf_buffer_->lookupTransform(parent, child, tf2::TimePointZero));
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Pose of %s in %s not available: %s", child.c_str(), parent.c_str(), ex.what());
      return false;
    }
  }

  std::string reference_frame_, floor_frame_;
  int stride_, min_points_;
  double leaf_size_, min_height_, max_height_, cluster_tolerance_;
  double plane_distance_, plane_angle_, long_side_, short_side_, top_height_, size_tolerance_;
  double min_red_fraction_, red_hue_tolerance_, min_saturation_, min_value_, max_color_delay_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> colors_;   // ultime immagini a colori

  std::vector<PixelRay> rays_;       // raggi dei pixel campionati, da camera_info
  double fx_ = 0.0;                  // lunghezza focale in pixel
  bool camera_ready_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_subscription_, depth_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr far_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr top_publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WallDetectorNode>());
  rclcpp::shutdown();
  return 0;
}