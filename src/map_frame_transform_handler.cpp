// Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
//
// Unauthorized copying of this file, via any medium is strictly prohibited,
// unless it was supplied under the terms of a license agreement or
// nondisclosure agreement with PAL Robotics SL. In this case it may not be
// copied or disclosed except in accordance with the terms of that agreement.

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <pal_navigation_msgs/SetTransform.h>
#include <ros/console.h>
#include <ros/ros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <memory>

#include <robot_pose/map_frame_transform_handler.hpp>

MapFrameTransformHandler::MapFrameTransformHandler(
  ros::NodeHandle & nh, std::shared_ptr<std::mutex> & map_transform_mutex)
: map_transform_mutex_(map_transform_mutex)
{
  pub_ = nh.advertise<geometry_msgs::TransformStamped>("/map_offset", 10);
  offset_server_ = nh.advertiseService(
    "/set_frame_to_transform", &MapFrameTransformHandler::get_frame_to_transform, this);
  {
    std::lock_guard<std::mutex> lock(*map_transform_mutex_);
    map_transform_ = std::make_shared<geometry_msgs::TransformStamped>();
    map_transform_->transform.translation.x = 0.0;
    map_transform_->transform.translation.y = 0.0;
    map_transform_->transform.translation.z = 0.0;
    map_transform_->transform.rotation.x = 0.0;
    map_transform_->transform.rotation.y = 0.0;
    map_transform_->transform.rotation.z = 0.0;
    map_transform_->transform.rotation.w = 1.0;
  }
}
MapFrameTransformHandler::~MapFrameTransformHandler()
{
}

void MapFrameTransformHandler::publish_transform()
{
  std::lock_guard<std::mutex> lock(*map_transform_mutex_);
  pub_.publish(*map_transform_);
}

bool MapFrameTransformHandler::get_frame_to_transform(
  pal_navigation_msgs::SetTransform::Request & req,
  pal_navigation_msgs::SetTransform::Response & res)
{
  if (req.is_toggled) {
    auto tf_stamped = req.transform;
    map_transform_ = std::make_shared<geometry_msgs::TransformStamped>(tf_stamped);
  } else {
    std::lock_guard<std::mutex> lock(*map_transform_mutex_);
    map_transform_->transform.translation.x = 0.0;
    map_transform_->transform.translation.y = 0.0;
    map_transform_->transform.translation.z = 0.0;
    map_transform_->transform.rotation.x = 0.0;
    map_transform_->transform.rotation.y = 0.0;
    map_transform_->transform.rotation.z = 0.0;
    map_transform_->transform.rotation.w = 1.0;
  }
  res.success = true;
  return true;
}
