/*
 * DLIO offline runner: the same OdomNode as dlio_odom_node, fed from the input bag instead of a real-time replay.
 *
 * The IMU and lidar messages are read in recording order (rosbag::View sorts by the bag time, the order rosbag play
 * publishes them in) and handed to the node's callbacks one at a time. Every scan is processed to completion before
 * the next message: when a scan waits for IMU data, the following IMU messages are fed from the bag (as the live
 * subscriber would deliver them during the wait); a scan met during that wait is queued and processed after the
 * current one (as the live subscriber queue does); every scan registers against the submap built from the scans
 * before it. This is the live node on a machine fast enough to keep up, whatever the machine's load: a busy machine
 * makes the run slower, never different. Every IMU message is used (the live IMU queue drops messages when the node
 * falls more than its queue length behind).
 *
 * With OMP_NUM_THREADS fixed, two runs write the same messages bit for bit (nano_gicp_det: deterministic sums).
 *
 * Parameters: the same as dlio_odom_node (dlio_offline.launch), plus
 *   ~offline:=true (required)
 *   ~offline_build_threads    threads for the submap's concatenation and kd-tree (default 8; same result for any)
 *   ~offline_compact_covariances  keyframes kept as x, y, z, w and 3x3 covariances (default true; same result)
 *   ~offline_summary_path     written at a complete end (JSON: scans, IMU messages, ...); absent after a failure
 *   ~offline_max_scans        stop after this many scans (0: all; for tests)
 */

#include "dlio/odom.h"

#include <deque>
#include <fstream>
#include <memory>

namespace {

// Resident memory (VmRSS) or its peak (VmHWM) of this process, GiB
double memory_gib(const std::string& key) {
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.compare(0, key.size() + 1, key + ":") == 0) {
      return std::stod(line.substr(key.size() + 1)) / (1024.0 * 1024.0);  // kB
    }
  }
  return 0.0;
}

}  // namespace

int main(int argc, char** argv) {

  mallopt(M_ARENA_MAX, 1);

  ros::init(argc, argv, "dlio_odom_node", ros::init_options::NoSigintHandler);
  ros::NodeHandle nh("~");

  bool offline = false;
  nh.param("offline", offline, false);
  std::string bag_path, imu_topic, lidar_topic, summary_path;
  nh.param<std::string>("input_rosbag_path", bag_path, "");
  nh.param<std::string>("imu_topic", imu_topic, "");
  nh.param<std::string>("pointcloud_topic", lidar_topic, "");
  nh.param<std::string>("offline_summary_path", summary_path, "");
  int max_scans = 0;
  nh.param("offline_max_scans", max_scans, 0);
  if (!offline || bag_path.empty() || imu_topic.empty() || lidar_topic.empty()) {
    ROS_FATAL("dlio_offline_node needs ~offline:=true, ~input_rosbag_path, ~imu_topic and ~pointcloud_topic");
    return 2;
  }

  try {
    auto node = std::make_unique<dlio::OdomNode>(nh);
    if (!node->isOffline()) {
      ROS_FATAL("OdomNode did not take ~offline");
      return 2;
    }
    node->start();  // reads the bag's calibration data; no subscriptions offline

    rosbag::Bag bag;
    bag.open(bag_path, rosbag::bagmode::Read);
    rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{imu_topic, lidar_topic}));
    const uint64_t total_scans = rosbag::View(bag, rosbag::TopicQuery(lidar_topic)).size();
    rosbag::View::iterator it = view.begin();

    std::deque<sensor_msgs::PointCloud2ConstPtr> pending;  // scans that arrived while another scan was waiting
    uint64_t n_imu = 0, n_cloud = 0, n_queued = 0;
    const ros::WallTime started = ros::WallTime::now();

    // Feed IMU messages in recording order until the newest one reaches end_time; scans met on the way are queued.
    node->setImuFeeder([&](double end_time) -> bool {
      while (it != view.end()) {
        const rosbag::MessageInstance m = *it;
        ++it;
        if (m.getTopic() == imu_topic) {
          sensor_msgs::Imu::ConstPtr imu = m.instantiate<sensor_msgs::Imu>();
          if (!imu) continue;
          node->offlineImu(imu);
          ++n_imu;
          if (node->latestImuStamp() >= end_time) return true;  // checked first: as live, the waiting scan completes
          if (node->offlineFinished()) return false;
        } else {
          sensor_msgs::PointCloud2::ConstPtr pc = m.instantiate<sensor_msgs::PointCloud2>();
          if (pc) { pending.push_back(pc); ++n_queued; }
        }
      }
      return false;
    });

    auto scan = [&](const sensor_msgs::PointCloud2ConstPtr& pc) {
      node->offlineCloud(pc);
      ++n_cloud;
      if (n_cloud % 100 == 0) {
        std::cout << "DLIO offline: " << n_cloud << " of " << total_scans << " scans, "
                  << std::fixed << std::setprecision(0) << (ros::WallTime::now() - started).toSec() << " s, "
                  << std::setprecision(1) << memory_gib("VmRSS") << " GiB; " << node->offlineTimes() << std::endl;
      }
    };

    std::string ended = "end of the bag";
    while (true) {
      if (max_scans > 0 && n_cloud >= static_cast<uint64_t>(max_scans)) { ended = "scan limit"; break; }
      if (!pending.empty()) {
        sensor_msgs::PointCloud2::ConstPtr pc = pending.front();
        pending.pop_front();
        scan(pc);
        continue;
      }
      if (node->offlineFinished()) { ended = "end of the IMU or lidar data"; break; }
      if (it == view.end()) break;
      const rosbag::MessageInstance m = *it;
      ++it;
      if (m.getTopic() == imu_topic) {
        sensor_msgs::Imu::ConstPtr imu = m.instantiate<sensor_msgs::Imu>();
        if (imu) { node->offlineImu(imu); ++n_imu; }
      } else {
        sensor_msgs::PointCloud2::ConstPtr pc = m.instantiate<sensor_msgs::PointCloud2>();
        if (pc) scan(pc);
      }
    }

    const double seconds = (ros::WallTime::now() - started).toSec();
    const double peak_gib = memory_gib("VmHWM");
    node.reset();  // waits for the last submap build, closes the output bag
    bag.close();

    std::cout << "\033[92m" << "DLIO offline done (" << ended << "): " << n_cloud << " of " << total_scans
              << " scans handed over (" << n_queued << " queued behind a waiting scan), " << n_imu << " IMU messages, "
              << std::fixed << std::setprecision(0) << seconds << " s, " << std::setprecision(1) << peak_gib
              << " GiB peak memory." << "\033[0m" << std::endl;
    if (!summary_path.empty()) {
      std::ofstream summary(summary_path);
      summary << "{\"scans\": " << n_cloud << ", \"scans_in_bag\": " << total_scans << ", \"imu_messages\": " << n_imu
              << ", \"queued\": " << n_queued << ", \"ended\": \"" << ended << "\", \"seconds\": " << seconds
              << ", \"peak_gib\": " << peak_gib << "}" << std::endl;
      if (!summary) {
        std::cerr << "[ERROR] DLIO offline: could not write " << summary_path << std::endl;
        return 1;
      }
    }
  } catch (const std::exception& error) {
    std::cerr << "[ERROR] DLIO offline failed: " << error.what() << std::endl;
    return 1;
  }
  ros::shutdown();
  return 0;
}
