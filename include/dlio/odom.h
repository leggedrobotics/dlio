/***********************************************************
 *                                                         *
 * Copyright (c)                                           *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   *
 * Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         *
 *                                                         *
 ***********************************************************/

#include "dlio/dlio.h"

#include <functional>

class dlio::OdomNode {

public:

  OdomNode(ros::NodeHandle node_handle);
  ~OdomNode();

  void start();

  // Offline mode (param ~offline, default false; live behaviour is unchanged when false). The caller
  // (dlio_offline_node) feeds the input bag's IMU and lidar messages in recording order -- the order rosbag play
  // publishes them -- and every scan is processed to completion before the next message: its wait for IMU data is
  // served from the bag, its metrics are computed inline and it registers against the submap built from the scans
  // before it. That is what the live node does when it keeps up, made independent of the machine's load.
  struct OfflineEndOfData {};  // thrown when a scan needs IMU data beyond the end of the bag (live: waits until shutdown)
  void offlineImu(const sensor_msgs::Imu::ConstPtr& imu);
  void offlineCloud(const sensor_msgs::PointCloud2ConstPtr& pc);
  void setImuFeeder(std::function<bool(double)> feeder) { this->imu_feeder_ = std::move(feeder); }
  bool offlineFinished() const { return this->offline_finished_; }
  bool isOffline() const { return this->offline_; }
  double latestImuStamp();
  // Offline: where the time went since the last call (ms per scan or per build), then reset; for the progress line
  std::string offlineTimes();

private:

  bool offline_ = false;
  bool offline_finished_ = false;
  std::exception_ptr offline_build_error_;  // an exception of the offline submap build, rethrown by the scan waiting
  struct OfflineTimes { double scan = 0, wait = 0, hulls = 0, concat = 0, kdtree = 0; long scans = 0, builds = 0; };
  OfflineTimes offline_times_;
  std::mutex offline_times_mutex_;
  int offline_build_threads_ = 8;     // ~offline_build_threads: threads for the submap's concatenation and kd-tree
  // ~offline_submap_lag: the submap built after scan k is used from scan k + lag on (waited for then, not used before),
  // and the next build starts after that scan, as the live node does when its builds take that long. 1: every scan
  // uses the submap of the scan before it. Any lag gives the same result in every run.
  int offline_submap_lag_ = 1;
  long offline_scan_ = 0;                  // scans that reached registration
  long offline_build_scan_ = 0;            // the scan after which the pending build started
  bool offline_submap_due_ = true;         // getNextPose: use the new submap at this scan
  size_t offline_build_keyframes_ = 0;     // keyframes the pending build covers
  float offline_build_alpha_ = 0.f;        // concave-hull alpha of the pending build (setAdaptiveParams at its start)
  bool offline_compact_ = true;       // ~offline_compact_covariances: keep keyframe covariances as 3x3 blocks
  // Offline: keyframe covariances in the map frame as their 3x3 blocks (their 4th row and column are zero), 72 instead
  // of 128 bytes a point; expanded again when the submap is built.
  std::vector<std::shared_ptr<const std::vector<Eigen::Matrix3d>>> keyframe_normals3;
  // Offline: keyframe clouds in the map frame as x, y, z, w only (what the submap's registration and kd-tree read),
  // 16 instead of 48 bytes a point; not kept when map generation needs the full keyframes.
  struct OfflineKeyframePoints {
    std::vector<std::array<float, 4>> xyzw;
    std::uint64_t stamp = 0;
    bool is_dense = true;
  };
  std::vector<std::shared_ptr<const OfflineKeyframePoints>> keyframe_points4;
  std::shared_ptr<const std::vector<std::array<float, 4>>> offline_submap_xyzw_;  // the submap's points for its kd-tree
  std::function<bool(double)> imu_feeder_;

  struct State;
  struct ImuMeas;
  void offlineBuild(State vehicle_state);   // buildKeyframesAndSubmap, its exception kept for the scan

  void getParams();

  void callbackPointCloud(const sensor_msgs::PointCloud2ConstPtr& pc);
  void callbackImu(const sensor_msgs::Imu::ConstPtr& imu);

  void publishPose(const ros::TimerEvent& e);

  void publishToROS(pcl::PointCloud<PointType>::ConstPtr published_cloud, Eigen::Matrix4f T_cloud, Eigen::Matrix4f T_prior_mat);
  void publishCloud(pcl::PointCloud<PointType>::ConstPtr published_cloud, Eigen::Matrix4f T_cloud, Eigen::Matrix4f T_prior_mat);
  void publishKeyframe(std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                       pcl::PointCloud<PointType>::ConstPtr> kf, ros::Time timestamp);

  void getScanFromROS(const sensor_msgs::PointCloud2ConstPtr& pc);
  void preprocessPoints();
  void deskewPointcloud();
  void initializeInputTarget();
  void setInputSource();

  void initializeDLIO();

  void getNextPose();
  bool imuMeasFromTimeRange(double start_time, double end_time,
                            boost::circular_buffer<ImuMeas>::reverse_iterator& begin_imu_it,
                            boost::circular_buffer<ImuMeas>::reverse_iterator& end_imu_it);
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
    integrateImu(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                 const std::vector<double>& sorted_timestamps);
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
    integrateImuInternal(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                         const std::vector<double>& sorted_timestamps,
                         boost::circular_buffer<ImuMeas>::reverse_iterator begin_imu_it,
                         boost::circular_buffer<ImuMeas>::reverse_iterator end_imu_it);
                         
  void propagateState();
  void updateState();

  void setAdaptiveParams();
  void setKeyframeCloud();

  void computeMetrics();
  void computeSpaciousness();
  void computeDensity();

  sensor_msgs::Imu::Ptr transformImu(const sensor_msgs::Imu::ConstPtr& imu);

  void updateKeyframes();
  void computeConvexHull();
  void computeConcaveHull();
  void pushSubmapIndices(std::vector<float> dists, int k, std::vector<int> frames);
  void buildSubmap(State vehicle_state);
  void buildKeyframesAndSubmap(State vehicle_state);
  void pauseSubmapBuildIfNeeded();

  void debug();

  void getBagData();

  // Transformation offsets.
  double abliation_translation_offset = 0.0; // meters
  std::string abliation_translation_axis = std::string();
  double abliation_rotation_offset = 0.0; // degrees
  std::string abliation_rotation_axis = std::string();

  // Time offset for ablation study.
  double abliation_time_offset_ = 0.0;

  double prev_stamp_ = 0.0;
  double gravity_constant_ = 9.81;
  const double kEpsilon = 1e-6;
  bool save_replayed_topics_to_rosbag_ = false;
  rosbag::Bag outputBag;
  std::mutex mRosBagMutex;
  mutable std::mutex rosbagMutex_;
  tf2_ros::TransformBroadcaster br;

  // True by default, set false by replayer if needed.
  bool isMapGenerationEnabled_ = true;

  uint64_t publishedCloudNum_ = 0;
  uint64_t totalReceivedIMU_ = 0;

  rosbag::Bag inputBag;
  std::string inputBagPath_= std::string();
  std::string outputBagName_= std::string();
  std::string outputBagFolderPath_= std::string();

  ros::Time lastPossibleMsgTime_;
  ros::Time lastPossibleIMUMsgTime_;
  ros::Time firstPossibleIMUMsgTime_;
  ros::Time bagStartTime_;
  ros::Time bagEndTime_;
  uint64_t duration_ = 0;
  uint64_t totalNumberOfClouds_ = 0;
  uint64_t totalNumberOfIMUmsgs_ = 0;

  std::string lidarTopic_ = std::string();
  std::string imuTopic_ = std::string();

  ros::NodeHandle nh;
  ros::Timer publish_timer;

  // Subscribers
  ros::Subscriber lidar_sub;
  ros::Subscriber imu_sub;

  // Publishers
  ros::Publisher registration_odom_pub;
  ros::Publisher odom_pub;
  ros::Publisher pose_pub;
  ros::Publisher path_pub;
  ros::Publisher registration_path_pub;
  ros::Publisher kf_pose_pub;
  ros::Publisher kf_cloud_pub;
  ros::Publisher deskewed_pub;
  ros::Publisher deskewed_but_not_transformed_pub;

  // ROS Msgs
  nav_msgs::Odometry odom_ros;
  geometry_msgs::PoseStamped pose_ros;
  nav_msgs::Path path_ros;
  nav_msgs::Path path_registration_ros;

  geometry_msgs::PoseArray kf_pose_ros;

  // Flags
  std::atomic<bool> dlio_initialized;
  std::atomic<bool> first_valid_scan;
  std::atomic<bool> first_imu_received;
  std::atomic<bool> imu_calibrated;
  std::atomic<bool> submap_hasChanged;
  std::atomic<bool> gicp_hasConverged;
  std::atomic<bool> deskew_status;
  std::atomic<int> deskew_size;

  // Threads
  std::thread publish_thread;
  std::thread publish_keyframe_thread;
  std::thread metrics_thread;
  std::thread debug_thread;

  // Trajectory
  std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> trajectory;
  double length_traversed;

  // Keyframes
  std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                        pcl::PointCloud<PointType>::ConstPtr>> keyframes;
  std::vector<ros::Time> keyframe_timestamps;
  std::vector<std::shared_ptr<const nano_gicp::CovarianceList>> keyframe_normals;
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>> keyframe_transformations;
  std::mutex keyframes_mutex;

  // Sensor Type
  dlio::SensorType sensor = dlio::SensorType::UNKNOWN;

  // Frames
  std::string odom_frame;
  std::string map_frame;
  std::string lidar_frame;
  std::string imu_frame;

  bool enableKeyFraming_ = true;
  bool enablePublishing_ = true;

  // Preprocessing
  pcl::CropBox<PointType> crop;
  pcl::VoxelGrid<PointType> voxel;

  // Point Clouds
  pcl::PointCloud<PointType>::ConstPtr original_scan;
  pcl::PointCloud<PointType>::ConstPtr deskewed_scan;
  pcl::PointCloud<PointType>::ConstPtr current_scan;

  // Keyframes
  pcl::PointCloud<PointType>::ConstPtr keyframe_cloud;
  int num_processed_keyframes;

  pcl::ConvexHull<PointType> convex_hull;
  pcl::ConcaveHull<PointType> concave_hull;
  std::vector<int> keyframe_convex;
  std::vector<int> keyframe_concave;

  // Submap
  pcl::PointCloud<PointType>::ConstPtr submap_cloud;
  std::shared_ptr<const nano_gicp::CovarianceList> submap_normals;
  std::shared_ptr<const nanoflann::KdTreeFLANN<PointType>> submap_kdtree;

  std::vector<int> submap_kf_idx_curr;
  std::vector<int> submap_kf_idx_prev;

  bool new_submap_is_ready;
  std::future<void> submap_future;
  std::condition_variable submap_build_cv;
  bool main_loop_running;
  std::mutex main_loop_running_mutex;

  // Timestamps
  ros::Time scan_header_stamp;
  double scan_stamp;
  double prev_scan_stamp;
  double scan_dt;
  std::vector<double> comp_times;
  std::vector<double> imu_rates;
  std::vector<double> lidar_rates;

  double first_scan_stamp;
  double elapsed_time;

  // GICP
  nano_gicp::NanoGICP<PointType, PointType> gicp;
  nano_gicp::NanoGICP<PointType, PointType> gicp_temp;

  // Transformations
  Eigen::Matrix4f T, T_prior, T_corr;
  Eigen::Quaternionf q_final;

  Eigen::Vector3f origin;

  struct Extrinsics {
    struct SE3 {
      Eigen::Vector3f t = Eigen::Vector3f::Zero();
      Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
    };
    SE3 baselink2imu;
    SE3 baselink2lidar;
    Eigen::Matrix4f baselink2imu_T = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f baselink2lidar_T = Eigen::Matrix4f::Identity();
  }; Extrinsics extrinsics;

  // IMU
  ros::Time old_imu_stamp_for_tf = ros::Time(0);
  ros::Time imu_stamp = ros::Time(0);
  double first_imu_stamp;
  double prev_imu_stamp;
  double imu_dp, imu_dq_deg;
  double rough_dt = 0.0;

  struct ImuMeas {
    double stamp;
    double dt; // defined as the difference between the current and the previous measurement
    Eigen::Vector3f ang_vel;
    Eigen::Vector3f lin_accel;
  }; ImuMeas imu_meas;

  boost::circular_buffer<ImuMeas> imu_buffer;
  std::mutex mtx_imu;
  std::condition_variable cv_imu_stamp;

  static bool comparatorImu(ImuMeas m1, ImuMeas m2) {
    return (m1.stamp < m2.stamp);
  };

  // Geometric Observer
  struct Geo {
    bool first_opt_done;
    std::mutex mtx;
    double dp;
    double dq_deg;
    Eigen::Vector3f prev_p;
    Eigen::Quaternionf prev_q;
    Eigen::Vector3f prev_vel;
  }; Geo geo;

  // State Vector
  struct ImuBias {
    Eigen::Vector3f gyro;
    Eigen::Vector3f accel;
  };

  struct Frames {
    Eigen::Vector3f b;
    Eigen::Vector3f w;
  };

  struct Velocity {
    Frames lin;
    Frames ang;
  };

  struct State {
    Eigen::Vector3f p; // position in world frame
    Eigen::Quaternionf q; // orientation in world frame
    Velocity v;
    ImuBias b; // imu biases in body frame
  }; State state;

  struct Pose {
    Eigen::Vector3f p; // position in world frame
    Eigen::Quaternionf q; // orientation in world frame
  };
  Pose lidarPose;
  Pose imuPose;

  // Metrics
  struct Metrics {
    std::vector<float> spaciousness;
    std::vector<float> density;
  }; Metrics metrics;

  std::string cpu_type;
  std::vector<double> cpu_percents;
  clock_t lastCPU, lastSysCPU, lastUserCPU;
  int numProcessors;

  // Parameters
  std::string version_;
  int num_threads_;
  bool verbose;

  bool deskew_;

  double gravity_;

  bool time_offset_;

  bool adaptive_params_;

  double obs_submap_thresh_;
  double obs_keyframe_thresh_;
  double obs_keyframe_lag_;

  double keyframe_thresh_dist_;
  double keyframe_thresh_rot_;

  int submap_knn_;
  int submap_kcv_;
  int submap_kcc_;
  double submap_concave_alpha_;

  bool densemap_filtered_;
  bool wait_until_move_;

  double crop_size_;

  bool vf_use_;
  double vf_res_;

  bool imu_calibrate_;
  bool calibrate_gyro_;
  bool calibrate_accel_;
  int imu_rate_;
  bool gravity_align_;
  double imu_calib_time_;
  int imu_buffer_size_;
  Eigen::Matrix3f imu_accel_sm_;

  int gicp_min_num_points_;
  int gicp_k_correspondences_;
  double gicp_max_corr_dist_;
  int gicp_max_iter_;
  double gicp_transformation_ep_;
  double gicp_rotation_ep_;
  double gicp_init_lambda_factor_;

  double geo_Kp_;
  double geo_Kv_;
  double geo_Kq_;
  double geo_Kab_;
  double geo_Kgb_;
  double geo_abias_max_;
  double geo_gbias_max_;

};
