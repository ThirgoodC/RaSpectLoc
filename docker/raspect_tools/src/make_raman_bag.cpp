// Rebuilds a RaSpectLoc "materials" bag. The authors' bags are offline (cvssp.org/data/raspectloc: 404), but
// the code that wrote them is still in the repository, commented out: AmclNode::runFromBag in
// src/src/cvssp_amcl/src/amcl_node.cpp (lines 882-1080). This is the same procedure: for each ground-truth
// pose, 361 beams of 1 degree are cast with upstream's map_calc_range (12 m) into the material map served by
// cvssp_tools/map_server, and written as /raman/semantic/scan at the pose's time stamp. The odometry (/tf) is
// copied from the public SeDAR bag; other topics (images) are left out, the node does not read them.
//
// Usage: make_raman_bag <SeDAR.bag> <ground_truth.txt> <output.bag>   (map_server must be running)
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <tf2_msgs/TFMessage.h>

#include <cvssp_tools/GetMap.h>
#include <cvssp_tools/SemanticScan.h>

#include "cvssp_amcl/map/map.h"

// Same conversion as AmclNode::convertMap
static map_t* convertMap(const cvssp_tools::SemanticOccupancyGrid& msg)
{
  map_t* map = map_alloc();
  map->size_x = msg.info.width;
  map->size_y = msg.info.height;
  map->scale = msg.info.resolution;
  map->origin_x = msg.info.origin.position.x + (map->size_x / 2) * map->scale;
  map->origin_y = msg.info.origin.position.y + (map->size_y / 2) * map->scale;
  map->cells = static_cast<map_cell_t*>(calloc(map->size_x * map->size_y, sizeof(map_cell_t)));
  for (int i = 0; i < map->size_x * map->size_y; i++)
  {
    map->cells[i].occ_state = msg.data[i] == 0 ? -1 : (msg.data[i] == 100 ? 1 : 0);
    map->cells[i].label = msg.label[i];
  }
  return map;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "make_raman_bag");
  if (argc != 4)
  {
    std::cerr << "Usage: make_raman_bag <SeDAR.bag> <ground_truth.txt> <output.bag>" << std::endl;
    return 2;
  }
  ros::NodeHandle nh;
  cvssp_tools::GetMap srv;
  if (!ros::service::waitForService("static_map", 30000) || !ros::service::call("static_map", srv))
  {
    std::cerr << "no static_map service" << std::endl;
    return 1;
  }
  map_t* map = convertMap(srv.response.map);

  rosbag::Bag in(argv[1], rosbag::bagmode::Read);
  rosbag::Bag out(argv[3], rosbag::bagmode::Write);
  size_t n_tf = 0;
  rosbag::View view(in, rosbag::TopicQuery(std::string("/tf")));
  for (rosbag::View::iterator it = view.begin(); it != view.end(); ++it, ++n_tf)
    out.write("/tf", it->getTime(), *it);

  std::ifstream gt(argv[2]);
  std::string line;
  uint32_t seq = 0;
  std::vector<size_t> label_count(128, 0);
  while (std::getline(gt, line))
  {
    std::istringstream iss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (!(iss >> t >> x >> y >> z >> qx >> qy >> qz >> qw))
      continue;
    const double yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));

    cvssp_tools::SemanticScan scan;
    scan.header.seq = seq++;
    scan.header.stamp = ros::Time(t);
    scan.header.frame_id = "camera_depth_frame";
    scan.angle_min = -M_PI;
    scan.angle_max = M_PI;
    scan.angle_increment = M_PI / 180;
    for (int i = -180; i <= 180; ++i)
    {
      int label = 0;
      const double range = map_calc_range(map, x, y, yaw + i * (3.1415 / 180), 12.0, &label);
      scan.ranges.push_back(range);
      scan.labels.push_back(label);
      scan.angles.push_back(i * (M_PI / 180));
      if (label >= 0 && label < 128)
        label_count[label]++;
    }
    scan.range_min = *std::min_element(scan.ranges.begin(), scan.ranges.end());
    scan.range_max = *std::max_element(scan.ranges.begin(), scan.ranges.end());
    out.write("/raman/semantic/scan", scan.header.stamp, scan);
  }
  out.close();
  std::cout << "[make_raman_bag] " << n_tf << " tf messages, " << seq << " scans; beams per label:";
  for (size_t l = 0; l < label_count.size(); ++l)
    if (label_count[l])
      std::cout << " " << l << "=" << label_count[l];
  std::cout << std::endl;
  map_free(map);
  return 0;
}
