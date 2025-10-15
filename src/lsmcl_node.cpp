#include "lsmcl/lsmcl_node.hpp"

// ==============================
// コンストラクタ
// ==============================
LSMCL::LSMCL()
: Node("lsmcl")
{
  // --- パラメータ宣言 ---
  declare_parameter("map_file", "");
  declare_parameter("num_particles", 100);
  declare_parameter("init_x", 0.0);
  declare_parameter("init_y", 0.0);
  declare_parameter("init_yaw", 0.0);
  declare_parameter("sigma_pos", 0.2);
  declare_parameter("sigma_yaw", 0.1);
  declare_parameter("resample_threshold", 0.5);  // 有効粒子比閾値
  declare_parameter("laser_sigma", 0.1);          // センサ誤差σ
  declare_parameter("laser_skip_steps", 10);
  declare_parameter("base_tf_frame", "base_link");

  getParameters();

  // --- トピック登録 ---
  // LiDARスキャン購読
  sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", 1, std::bind(&LSMCL::scanCallback, this, std::placeholders::_1));

  // 初期位置セット（rvizの2D Pose Estimateボタンなど）
  sub_initialpose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", 10, std::bind(&LSMCL::initialposeCallback, this, std::placeholders::_1));

  // 粒子群の可視化用
  pub_particles_ = create_publisher<geometry_msgs::msg::PoseArray>("/particles", 10);

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this); 

  // 線分マップの可視化用（latchedトピック）
  rclcpp::QoS map_qos(rclcpp::KeepLast(5));
  map_qos.transient_local();
  map_qos.reliable();
  pub_map_ = create_publisher<visualization_msgs::msg::Marker>("/map", map_qos);

  // --- マップをロード・可視化 ---
  load_map();
  publish_map_marker();

  // --- パーティクル初期化 ---
  initialize(init_x_, init_y_, init_yaw_);
}

// ==============================
// パラメータ取得
// ==============================
void LSMCL::getParameters()
{
  map_file_ = get_parameter("map_file").as_string();
  num_particles_ = get_parameter("num_particles").as_int();
  init_x_ = get_parameter("init_x").as_double();
  init_y_ = get_parameter("init_y").as_double();
  init_yaw_ = get_parameter("init_yaw").as_double();
  sigma_pos_ = get_parameter("sigma_pos").as_double();
  sigma_yaw_ = get_parameter("sigma_yaw").as_double();
  resample_threshold_ = get_parameter("resample_threshold").as_double();
  laser_sigma_ = get_parameter("laser_sigma").as_double();
  laser_skip_steps_ = get_parameter("laser_skip_steps").as_int();
  base_tf_frame_ = get_parameter("base_tf_frame").as_string();
}

// ==============================
// 初期化関数
// ==============================
void LSMCL::initialize(double x, double y, double yaw)
{
  is_initialize_ = true;

  // 初期分布（ガウス分布）
  std::normal_distribution<double> dist_x(x, sigma_pos_);
  std::normal_distribution<double> dist_y(y, sigma_pos_);
  std::normal_distribution<double> dist_yaw(yaw, sigma_yaw_);

  particles_.resize(num_particles_);
  for (auto &p : particles_) {
    p.x = dist_x(gen_);
    p.y = dist_y(gen_);
    p.yaw = dist_yaw(gen_);
    p.weight = 1.0 / num_particles_;
  }

  RCLCPP_INFO(this->get_logger(), "Particles initialized at (%.2f, %.2f, %.2f)", x, y, yaw);
}

// ==============================
// RVizの /initialpose 受信時
// ==============================
void LSMCL::initialposeCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  double ini_x = msg->pose.pose.position.x;
  double ini_y = msg->pose.pose.position.y;
  double qw = msg->pose.pose.orientation.w;
  double qz = msg->pose.pose.orientation.z;
  double ini_yaw = 2.0 * atan2(qz, qw);

  initialize(ini_x, ini_y, ini_yaw);
}

// ==============================
// LaserScanコールバック
// ==============================
void LSMCL::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  auto start = std::chrono::high_resolution_clock::now();

  if (!is_initialize_) {
    RCLCPP_INFO(this->get_logger(), "Waiting for initialization...");
    return;
  }

  // --- 予測ステップ（動作モデル）---
  // 今回は簡易的に少しノイズを与えるだけ
  std::normal_distribution<double> noise_x(0.0, sigma_pos_);
  std::normal_distribution<double> noise_y(0.0, sigma_pos_);
  std::normal_distribution<double> noise_yaw(0.0, sigma_yaw_);

  for (auto &p : particles_) {
    p.x += noise_x(gen_);
    p.y += noise_y(gen_);
    p.yaw += noise_yaw(gen_);

    // --- センサ更新（尤度計算）---
    p.weight = calc_weight(p, msg);
  }

  // --- 重みの正規化 ---
  double sum_w = 0.0;
  for (auto &p : particles_) sum_w += p.weight;
  for (auto &p : particles_) p.weight /= (sum_w + 1e-9);

  // --- 有効粒子数の算出 ---
  double n_eff = 0.0;
  for (auto &p : particles_) n_eff += p.weight * p.weight;
  n_eff = 1.0 / n_eff;

  // --- 推定姿勢（加重平均）---
  double mean_x = 0.0, mean_y = 0.0;
  double mean_yaw_sin = 0.0, mean_yaw_cos = 0.0;
  for (auto &p : particles_) {
    mean_x += p.x * p.weight;
    mean_y += p.y * p.weight;
    mean_yaw_sin += sin(p.yaw) * p.weight;
    mean_yaw_cos += cos(p.yaw) * p.weight;
  }
  double mean_yaw = atan2(mean_yaw_sin, mean_yaw_cos);

  // --- TFで姿勢を配信 ---
  geometry_msgs::msg::TransformStamped tf_out;
  tf_out.header.stamp = this->get_clock()->now();
  tf_out.header.frame_id = "map";
  tf_out.child_frame_id = msg->header.frame_id;
  tf_out.transform.translation.x = mean_x;
  tf_out.transform.translation.y = mean_y;
  tf_out.transform.translation.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0, 0, mean_yaw);
  tf_out.transform.rotation.x = q.x();
  tf_out.transform.rotation.y = q.y();
  tf_out.transform.rotation.z = q.z();
  tf_out.transform.rotation.w = q.w();

  tf_broadcaster_->sendTransform(tf_out);
  // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

  // --- 粒子群を可視化 ---
  publish_particles();

  // --- リサンプリング判定 ---
  if (n_eff / num_particles_ < resample_threshold_) {
    RCLCPP_INFO(this->get_logger(), "Resampling triggered (n_eff=%.2f)", n_eff);
    resampling();
  }

  // --- 終了時刻 ---
  auto end = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

  RCLCPP_INFO(this->get_logger(), "scan_callback duration: %ld ms", duration.count());
}

// ==============================
// センサモデル（LaserScan尤度計算）
// ==============================
double LSMCL::calc_weight(const Particle &pose, const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  // 一部ビームを間引いて評価
  double total_log_likelihood = 0.0;

  for (size_t i = 0; i < msg->ranges.size(); i += laser_skip_steps_) {
    double range = msg->ranges[i];
    if (range < msg->range_min || range > msg->range_max) continue;

    // 地図座標系に変換
    double angle = msg->angle_min + i * msg->angle_increment + pose.yaw;
    double hit_x = pose.x + range * cos(angle);
    double hit_y = pose.y + range * sin(angle);

    // 地図上の最近傍線分との距離
    double min_dist = 1e6;
    for (auto &seg : map_segments_) {
      double d = point_to_segment_dist(hit_x, hit_y, seg);
      if (d < min_dist) min_dist = d;
    }

    // --- ガウス尤度モデル ---
    double prob = exp(-0.5 * (min_dist * min_dist) / (laser_sigma_ * laser_sigma_));
    total_log_likelihood += log(prob + 1e-9);
  }

  // 対数尤度の合計を指数化
  return exp(total_log_likelihood);
}

// ==============================
// リサンプリング
// ==============================
void LSMCL::resampling()
{
  std::vector<double> weights;
  for (auto &p : particles_) weights.push_back(p.weight);

  // 離散分布サンプリング
  std::discrete_distribution<> dist(weights.begin(), weights.end());
  std::vector<Particle> new_particles;
  new_particles.reserve(num_particles_);

  for (int i = 0; i < num_particles_; ++i) {
    Particle sampled = particles_[dist(gen_)];
    sampled.weight = 1.0 / num_particles_;
    new_particles.push_back(sampled);
  }

  particles_ = new_particles;
}

// ==============================
// 粒子群の可視化
// ==============================
void LSMCL::publish_particles()
{
  geometry_msgs::msg::PoseArray pose_array;
  pose_array.header.frame_id = "map";
  pose_array.header.stamp = this->get_clock()->now();

  for (auto &p : particles_) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x;
    pose.position.y = p.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, p.yaw);
    pose.orientation = tf2::toMsg(q);
    pose_array.poses.push_back(pose);
  }

  pub_particles_->publish(pose_array);
}

// ==============================
// CSVから線分地図を読み込み
// ==============================
void LSMCL::load_map()
{
  std::ifstream ifs(map_file_);
  if (!ifs.is_open()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open map file: %s", map_file_.c_str());
    return;
  }

  std::string line;
  std::getline(ifs, line);  // ヘッダ行スキップ

  while (std::getline(ifs, line)) {
    if (line.empty()) continue;
    std::stringstream ss(line);
    std::vector<double> vals;
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      vals.push_back(std::stod(cell));
    }
    if (vals.size() == 4) {
      map_segments_.push_back({vals[0], vals[1], vals[2], vals[3]});
    }
  }

  RCLCPP_INFO(this->get_logger(), "Loaded %zu line segments from map", map_segments_.size());
}

// ==============================
// RVizで線分マップを表示
// ==============================
void LSMCL::publish_map_marker()
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "map";
  marker.header.stamp = this->get_clock()->now();
  marker.ns = "map";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.02;
  marker.color.a = 1.0;
  marker.color.g = 1.0;

  for (auto &seg : map_segments_) {
    geometry_msgs::msg::Point p1, p2;
    p1.x = seg.x1;
    p1.y = seg.y1;
    p2.x = seg.x2;
    p2.y = seg.y2;
    marker.points.push_back(p1);
    marker.points.push_back(p2);
  }

  pub_map_->publish(marker);
}

// ==============================
// 点と線分の距離を計算
// ==============================
double LSMCL::point_to_segment_dist(double px, double py, const LineSegment &seg)
{
  double x1 = seg.x1, y1 = seg.y1, x2 = seg.x2, y2 = seg.y2;
  double dx = x2 - x1, dy = y2 - y1;

  if (dx == 0 && dy == 0) { // degenerate segment
    dx = px - x1;
    dy = py - y1;
    return std::sqrt(dx * dx + dy * dy);
  }

  double t = ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy);
  t = std::max(0.0, std::min(1.0, t));
  double projx = x1 + t * dx;
  double projy = y1 + t * dy;
  dx = px - projx;
  dy = py - projy;
  return std::sqrt(dx * dx + dy * dy);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LSMCL>());
    rclcpp::shutdown();
    return 0;
}
