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

#include <fstream>

#include <rll_move/move_iface_simulation.h>

#include <rll_ik_eval/plot_data_generation.h>

using MoveIfacePlotting = RLLCombinedMoveIface<RLLIKPlotDataGen, RLLSimulationMoveIface>;

void RLLIKPlotDataGen::generateNSPlotData(geometry_msgs::Pose goal)  // NOLINT readability-function-size
{
  std::ofstream f_ns_dist, f_arm_angles;
  std::string pkg_path = ros::package::getPath("rll_ik_eval") + "/";

  f_ns_dist.open(pkg_path + "plot_ns_dist.txt");
  f_arm_angles.open(pkg_path + "plot_arm_angles.txt");

  std::vector<geometry_msgs::Pose> waypoints_pose;
  interpolatePosesLinear(manip_move_group_.getCurrentPose().pose, goal, &waypoints_pose);
  for (auto& waypoint : waypoints_pose)
  {
    transformPoseForIK(&waypoint);
  }

  RLLInvKinOptions ik_options;
  std::vector<double> start_seed = manip_move_group_.getCurrentJointValues();
  RLLKinSeedState seed_state_exp, seed_state_multi_obj;
  seed_state_exp.emplace_back(start_seed);
  seed_state_exp.emplace_back(start_seed);
  seed_state_multi_obj.emplace_back(start_seed);
  seed_state_multi_obj.emplace_back(start_seed);

  ik_options.joint_velocity_scaling_factor = DEFAULT_VELOCITY_SCALING_FACTOR;
  ik_options.joint_acceleration_scaling_factor = DEFAULT_ACCELERATION_SCALING_FACTOR;
  // TODO(wolfgang): Philipp used d_v = 2, d_a = 4
  ik_options.d_v = 2;
  ik_options.d_a = 4;
  ik_options.d_l = 1;
  ik_options.minimize_acceleration = true;
  ik_options.delta_t_desired = 0.03;
  ik_options.use_numerical_solver = false;
  ik_options.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;

  for (size_t i = 0; i < waypoints_pose.size(); ++i)
  {
    double path_percent = static_cast<double>(i) / static_cast<double>(waypoints_pose.size() - 1) * 100.0;

    RLLKinPoseConfig ik_pose_exp, ik_pose_multi_obj, ik_pose_fixed;
    RLLKinSolutions ik_solutions;
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_exp);
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_multi_obj);
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_fixed);

    ik_options.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;
    RLLKinMsg result = kinematics_plugin_->callRLLIK(seed_state_exp, &ik_pose_exp, &ik_solutions, ik_options);
    if (result.error())
    {
      ROS_ERROR("failed to get an arm angle for exp resolution");
      return;
    }
    seed_state_exp.back() = ik_solutions.front();
    std::reverse(seed_state_exp.begin(), seed_state_exp.end());

    ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
    result = kinematics_plugin_->callRLLIK(seed_state_multi_obj, &ik_pose_multi_obj, &ik_solutions, ik_options);
    if (result.error())
    {
      ROS_ERROR("failed to get an arm angle for multi-obj resolution");
      return;
    }
    seed_state_multi_obj.back() = ik_solutions.front();
    std::reverse(seed_state_multi_obj.begin(), seed_state_multi_obj.end());

    f_arm_angles << path_percent << " " << ik_pose_exp.arm_angle << " " << ik_pose_multi_obj.arm_angle << std::endl;

    size_t steps = 1000;
    double ns_step_size = 2 * M_PI / (static_cast<double>(steps) - 1);
    ik_options.method = RLLInvKinOptions::ARM_ANGLE_FIXED;
    for (size_t j = 0; j < steps; ++j)
    {
      double arm_angle = -M_PI + j * ns_step_size;
      ik_pose_fixed.arm_angle = arm_angle;
      result = kinematics_plugin_->callRLLIK(seed_state_multi_obj, &ik_pose_fixed, &ik_solutions, ik_options);
      double cost = costNSplot(seed_state_multi_obj, ik_solutions);
      if (result.error())
      {
        if (result.val() == RLLKinMsg::SINGULARITY)
        {
          ROS_ERROR_STREAM("singularity at " << path_percent << "%, arm angle " << arm_angle);
        }

        cost *= -1.0;
      }

      f_ns_dist << path_percent << " " << arm_angle << " " << cost << std::endl;
    }
  }

  f_ns_dist.close();
  f_arm_angles.close();
}

double RLLIKPlotDataGen::costNSplot(const RLLKinSeedState& seed, const RLLKinSolutions& sol)
{
  double cost = 0.0;
  for (size_t i = 0; i < RLL_NUM_JOINTS; ++i)
  {
    cost += fabs((sol.front()(i) - seed.front()(i)));
  }
  return cost;
}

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
  goal_pose.position.y = -0.33;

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

  generateNSPlotData(goal_pose);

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

  RLLMoveIfaceServices* move_iface_ptr = this;
  ros::ServiceServer get_joint_values = nh->advertiseService(
      RLLMoveIfaceServices::GET_JOINT_VALUES_SRV_NAME, &RLLMoveIfaceServices::getCurrentJointValuesSrv, move_iface_ptr);

  runTestCase();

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
