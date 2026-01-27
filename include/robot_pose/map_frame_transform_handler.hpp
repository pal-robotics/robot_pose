// Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
//
// Unauthorized copying of this file, via any medium is strictly prohibited,
// unless it was supplied under the terms of a license agreement or
// nondisclosure agreement with PAL Robotics SL. In this case it may not be
// copied or disclosed except in accordance with the terms of that agreement.

#include <pal_navigation_msgs/SetTransform.h>
#include <ros/ros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <memory>

class MapFrameTransformHandler
{
public:
  MapFrameTransformHandler(ros::NodeHandle & nh, std::shared_ptr<std::mutex> & map_transform_mutex);
  ~MapFrameTransformHandler();

  void publish_transform();

  bool get_frame_to_transform(
    pal_navigation_msgs::SetTransform::Request & req,
    pal_navigation_msgs::SetTransform::Response & res);

private:
  std::shared_ptr<geometry_msgs::TransformStamped> map_transform_;
  std::shared_ptr<std::mutex> map_transform_mutex_;
  ros::Publisher pub_;
  ros::ServiceServer offset_server_;
};
