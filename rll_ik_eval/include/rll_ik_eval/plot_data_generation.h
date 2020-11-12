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

#ifndef RLL_IK_EVAL_PLOT_DATA_GENERATION_H
#define RLL_IK_EVAL_PLOT_DATA_GENERATION_H

#include <std_msgs/Empty.h>

#include <rll_move/move_iface_base.h>

class RLLIKPlotDataGen : public RLLMoveIfaceBase
{
public:
  explicit RLLIKPlotDataGen(const ros::NodeHandle& nh) : RLLMoveIfaceBase(nh)
  {
  }

  void startServicesAndRunNode(ros::NodeHandle* nh) override;

private:
  bool s1TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);
  bool s2TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);
  bool s3TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);
  bool e0TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);
  bool e2TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);
  bool e3TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);
  bool e4TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                       geometry_msgs::Pose* goal_pose);

  void runTestCase();
  bool moveToStart(const rll_msgs::MoveJoints::Request& joints_init, const geometry_msgs::Pose& pose_init,
                   bool move_to_pose = true);
  void tuneParams(const std::vector<geometry_msgs::Pose>& waypoints_pose);

  void generateTrajPlotData(const std::vector<geometry_msgs::Pose>& waypoints_pose);
  void generateNSPlotData(const std::vector<geometry_msgs::Pose>& waypoints_pose);
  static double costNSplot(const RLLKinSeedState& seed, const RLLKinSolutions& sol);
  void getTrajIK(const std::vector<geometry_msgs::Pose>& waypoints_pose, const RLLInvKinOptions& ik_options,
                 moveit_msgs::RobotTrajectory* trajectory, double* last_valid_percentage);
  void writeEEFvel(const std::vector<trajectory_msgs::JointTrajectoryPoint>& points, std::ofstream* file);

  void prepareSyncExec();
  void syncExecCallback(const std_msgs::Empty& /*unused*/);

  std::string pkg_path_;
  RLLInvKinOptions ik_default_options_;

  moveit::planning_interface::MoveGroupInterface::Plan sync_exec_plan_;
};

#endif  // RLL_IK_EVAL_PLOT_DATA_GENERATION_H
