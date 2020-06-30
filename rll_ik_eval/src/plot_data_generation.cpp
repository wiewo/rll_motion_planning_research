/*
 * This file is part of RLL Motion Planning Research
 *
 * Copyright (C) 2020 Wolfgang Wiedmeyer <wolfgang.wiedmeyer@kit.edu>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <rll_move/move_iface_simulation.h>

#include <rll_ik_eval/plot_data_generation.h>

using MoveIfacePlotting = RLLCombinedMoveIface<RLLIKPlotDataGen, RLLSimulationMoveIface>;

void RLLIKPlotDataGen::runTestCase()
{
  rll_msgs::MoveJoints::Request joints_init_req;
  rll_msgs::MoveJoints::Response joints_init_resp;
  rll_msgs::MovePTP::Request ptp_pose_req;
  rll_msgs::MovePTP::Response ptp_pose_resp;
  rll_msgs::MoveLin::Request goal_pose_req;
  rll_msgs::MoveLin::Response goal_pose_resp;
  geometry_msgs::Pose init_pose, start_pose, goal_pose;

  // E 0 test case final pose, enforces GC 6
  joints_init_req.joint_1 = 0.5;
  joints_init_req.joint_2 = 1.01;
  joints_init_req.joint_3 = 0.68;
  joints_init_req.joint_4 = -1.21;
  joints_init_req.joint_5 = 0.78;
  joints_init_req.joint_6 = -1.24;
  joints_init_req.joint_7 = -1.1;

  // heavy elbow rotation around base
  start_pose.position.x = 0.4;
  start_pose.position.y = 0.4;
  start_pose.position.z = 0.8;
  start_pose.orientation.x = 0.0;
  start_pose.orientation.y = 0.7071068;
  start_pose.orientation.z = 0.0;
  start_pose.orientation.w = 0.7071068;
  goal_pose = start_pose;
  goal_pose.position.y = -0.3;

  RLLErrorCode error_code = moveJoints(joints_init_req, &joints_init_resp);
  if (error_code.failed())
  {
    ROS_FATAL("Moving to start joint config failed");
    return;
  }

  ptp_pose_req.pose = start_pose;
  error_code = movePTP(ptp_pose_req, &ptp_pose_resp);
  if (error_code.failed())
  {
    ROS_FATAL("Moving PTP to start pose failed");
    return;
  }

  goal_pose_req.pose = goal_pose;
  error_code = moveLin(goal_pose_req, &goal_pose_resp);
  if (error_code.failed())
  {
    ROS_FATAL("Moving Lin to goal pose failed");
    return;
  }
}

void RLLIKPlotDataGen::startServicesAndRunNode(ros::NodeHandle* nh)
{
  ros::AsyncSpinner spinner(0);
  spinner.start();

  runTestCase();

  RLLMoveIfaceServices* move_iface_ptr = this;
  ros::ServiceServer get_joint_values = nh->advertiseService(
      RLLMoveIfaceServices::GET_JOINT_VALUES_SRV_NAME, &RLLMoveIfaceServices::getCurrentJointValuesSrv, move_iface_ptr);

  ros::shutdown();
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ik_plots_gen");
  ros::NodeHandle nh;

  if (waitForMoveGroupAction())
  {
    MoveIfacePlotting iface(nh);
    iface.startServicesAndRunNode(&nh);
  }

  return 0;
}
