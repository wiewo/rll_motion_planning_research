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

#include <eigen_conversions/eigen_msg.h>
#include <fstream>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>

#include <rll_move/move_iface_simulation.h>
#include <rll_move_client/util.h>

#include <rll_ik_eval/plot_data_generation.h>

/* start/goal poses for figure explaining the arm angle
 rosservice call /iiwa/move_ptp_armangle "pose:
  position:
    x: 0.6
    y: 0.0
    z: 0.4
  orientation:
    x: 0.0
    y: 0.7071068
    z: 0.0
    w: 0.7071068
arm_angle: -0.5"
success: True
error_code: 0

rosservice call /iiwa/move_ptp_armangle "pose:
  position:
    x: 0.6
    y: 0.0
    z: 0.4
  orientation:
    x: 0.0
    y: 0.7071068
    z: 0.0
    w: 0.7071068
arm_angle: 2.2"
success: True
error_code: 0
*/

using MoveIfacePlotting = RLLCombinedMoveIface<RLLIKPlotDataGen, RLLSimulationMoveIface>;

void RLLIKPlotDataGen::runTestCase()
{
  rll_msgs::MoveJoints::Request joints_init;
  rll_msgs::MoveLin::Request goal_pose_req;
  rll_msgs::MoveLin::Response goal_pose_resp;
  geometry_msgs::Pose start_pose, goal_pose;

  if (!s2TestCasePoses(&joints_init, &start_pose, &goal_pose))
  {
    return;
  }

  std::vector<geometry_msgs::Pose> waypoints_pose;
  interpolatePosesLinear(manip_move_group_.getCurrentPose().pose, goal_pose, &waypoints_pose);
  for (auto& waypoint : waypoints_pose)
  {
    transformPoseForIK(&waypoint);
  }

  ROS_INFO_STREAM("start joints " << manip_move_group_.getCurrentJointValues());

  ROS_INFO_STREAM("moving from flange position " << waypoints_pose.front().position << " to "
                                                 << waypoints_pose.back().position);

  // tuneParams(waypoints_pose);
  generateNSPlotData(waypoints_pose);
  generateTrajPlotData(waypoints_pose);

  goal_pose_req.pose = goal_pose;
  ROS_INFO("moving to goal pose");
  RLLErrorCode error_code = moveLin(goal_pose_req, &goal_pose_resp);
  if (error_code.failed())
  {
    ROS_FATAL("Moving Lin to goal pose failed");
    return;
  }
}

// narrow null-space, eef moves too close to table for Sunrise safety config
bool RLLIKPlotDataGen::s1TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  joints_init->joint_1 = 0.357309;
  joints_init->joint_2 = 0.868465;
  joints_init->joint_3 = 0.0;
  joints_init->joint_4 = -1.27991;
  joints_init->joint_5 = 1.77188;
  joints_init->joint_6 = 1.27341;
  joints_init->joint_7 = -0.607802;

  goal_pose->position.x = 0.4;
  goal_pose->position.y = -0.55;
  goal_pose->position.z = 0.71;
  goal_pose->orientation.x = 0.0;
  goal_pose->orientation.y = -0.7;
  goal_pose->orientation.z = 0.71;
  goal_pose->orientation.w = 0.003;

  return moveToStart(*joints_init, *pose_init, false);
}

// first test case for paper
bool RLLIKPlotDataGen::s2TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  // heavy elbow rotation around base
  joints_init->joint_1 = -0.241631;
  joints_init->joint_2 = 0.379002;
  joints_init->joint_3 = 1.66381;
  joints_init->joint_4 = -1.42283;
  joints_init->joint_5 = 1.22411;
  joints_init->joint_6 = -1.36346;
  joints_init->joint_7 = -1.74634;

  // values not used, joint values above are used
  pose_init->position.x = 0.152;
  pose_init->position.y = 0.35;
  pose_init->position.z = 0.8;
  pose_init->orientation.x = 0.0;
  pose_init->orientation.y = 0.7071068;
  pose_init->orientation.z = 0.0;
  pose_init->orientation.w = 0.7071068;
  *goal_pose = *pose_init;
  // goal_pose->position.y = -0.3;
  // goal pose that doesn't work with exp resolution (k=0.02, alpha=10)
  goal_pose->position.y = -0.33;

  return moveToStart(*joints_init, *pose_init, false);
}

// S3: horizontal movement from Playground triangle
bool RLLIKPlotDataGen::s3TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  joints_init->joint_1 = 0.0;
  joints_init->joint_2 = M_PI / 100;
  joints_init->joint_3 = 0.0;
  joints_init->joint_4 = -M_PI / 2;
  joints_init->joint_5 = 0.0;
  joints_init->joint_6 = -M_PI / 2;
  joints_init->joint_7 = 0.0;

  pose_init->position.x = 0.5;
  pose_init->position.y = -0.6;
  pose_init->position.z = 0.7;
  orientationFromRPY(0.0, M_PI / 2, 0.0, &pose_init->orientation);
  *goal_pose = *pose_init;
  goal_pose->position.y = -0.2;

  return moveToStart(*joints_init, *pose_init);
}

// E0: horizontal movement, second test case for paper
bool RLLIKPlotDataGen::e0TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  joints_init->joint_1 = -0.861442;
  joints_init->joint_2 = 0.90514;
  joints_init->joint_3 = -0.00668676;
  joints_init->joint_4 = -1.20954;
  joints_init->joint_5 = -1.15202;
  joints_init->joint_6 = -0.985346;
  joints_init->joint_7 = 0.900693;

  // not used, directly joint values above
  pose_init->position.x = 0.352;
  pose_init->position.y = -0.5;
  pose_init->position.z = 0.4;
  pose_init->orientation.x = 0.0;
  pose_init->orientation.y = 0.7071068;
  pose_init->orientation.z = 0.0;
  pose_init->orientation.w = 0.7071068;
  *goal_pose = *pose_init;
  goal_pose->position.y = 0.5;

  return moveToStart(*joints_init, *pose_init, false);
}

// path from repeated movements test
bool RLLIKPlotDataGen::e2TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  joints_init->joint_1 = 0.1962;
  joints_init->joint_2 = 0.874219;
  joints_init->joint_3 = -0.402069;
  joints_init->joint_4 = -0.702632;
  joints_init->joint_5 = -1.26385;
  joints_init->joint_6 = -1.63038;
  joints_init->joint_7 = 0.0335018;

  // TODO(wolfgang): for rotation from home position
  // joints_init->joint_5 = M_PI / 2;
  // TODO(wolfgang): rotation from home position
  // goal_pose->position.x = 0.3;
  // goal_pose->position.y = 0.41;
  // goal_pose->position.z = 0.63;
  // orientationFromRPY(-M_PI / 2, 0.0, 0.0, &goal_pose->orientation);

  // return moveToStart(*joints_init, *pose_init, false);

  // not used, directly joint values above
  pose_init->position.x = 0.50;
  pose_init->position.y = 0.41;
  pose_init->position.z = 0.63;
  orientationFromRPY(-M_PI / 2, 0.0, 0.0, &pose_init->orientation);
  *goal_pose = *pose_init;
  goal_pose->position.x = 0.2;

  return moveToStart(*joints_init, *pose_init, false);
}

// E3: vertical movement from Playground triangle
bool RLLIKPlotDataGen::e3TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  joints_init->joint_1 = -0.761739;
  joints_init->joint_2 = 1.21091;
  joints_init->joint_3 = -0.633419;
  joints_init->joint_4 = -1.08343;
  joints_init->joint_5 = -0.79488;
  joints_init->joint_6 = -1.43254;
  joints_init->joint_7 = 1.03949;

  // not used, directly joint values above
  pose_init->position.x = 0.5;
  pose_init->position.y = -0.6;
  pose_init->position.z = 0.3;
  orientationFromRPY(0.0, M_PI / 2, 0.0, &pose_init->orientation);
  *goal_pose = *pose_init;
  goal_pose->position.z = 0.7;

  return moveToStart(*joints_init, *pose_init, false);
}

// E4: vertical movement for triangle with changing eef orientation
bool RLLIKPlotDataGen::e4TestCasePoses(rll_msgs::MoveJoints::Request* joints_init, geometry_msgs::Pose* pose_init,
                                       geometry_msgs::Pose* goal_pose)
{
  joints_init->joint_1 = -0.6204350673710564;
  joints_init->joint_2 = 1.1361432465020629;
  joints_init->joint_3 = -0.618928329922086;
  joints_init->joint_4 = -1.0526372512229905;
  joints_init->joint_5 = -1.2119042635983597;
  joints_init->joint_6 = -0.5833196584753094;
  joints_init->joint_7 = 1.5223990788177844;

  // not used, directly joint values above
  pose_init->position.x = 0.314286;
  pose_init->position.y = -0.606761;
  pose_init->position.z = 0.29323;
  // orientationFromRPY(0.0, M_PI / 2, 0.0, &pose_init->orientation);
  pose_init->orientation.x = 0.237408;
  pose_init->orientation.y = 0.830265;
  pose_init->orientation.z = -0.138764;
  pose_init->orientation.w = 0.484812;
  *goal_pose = *pose_init;
  goal_pose->position.z = 0.774;
  goal_pose->orientation.x = 0.107042;
  goal_pose->orientation.y = 0.374631;
  goal_pose->orientation.z = -0.253298;
  goal_pose->orientation.w = 0.885457;

  ROS_INFO("moving to start");

  return moveToStart(*joints_init, *pose_init, false);
}

void RLLIKPlotDataGen::getTrajIK(const std::vector<geometry_msgs::Pose>& waypoints_pose,
                                 const RLLInvKinOptions& ik_options, moveit_msgs::RobotTrajectory* trajectory,
                                 double* last_valid_percentage)
{
  std::vector<robot_state::RobotStatePtr> path;
  RLLKinSolutions ik_solutions;
  RLLKinSeedState seed_state;
  robot_state::RobotState tmp_state = getCurrentRobotState();
  std::vector<double> sol(RLL_NUM_JOINTS);
  std::vector<double> ik_seed_state = manip_move_group_.getCurrentJointValues();
  std::vector<double> seed_tmp_1 = ik_seed_state;
  std::vector<double> seed_tmp_2 = ik_seed_state;

  *last_valid_percentage = 0.0;

  tmp_state.setJointGroupPositions(manip_joint_model_group_, ik_seed_state);
  path.push_back(std::make_shared<moveit::core::RobotState>(tmp_state));

  for (size_t i = 1; i < waypoints_pose.size(); i++)
  {
    seed_state.clear();
    seed_state.emplace_back(seed_tmp_1);
    seed_state.emplace_back(seed_tmp_2);

    RLLKinMsg result = kinematics_plugin_->callRLLIK(waypoints_pose[i], seed_state, &ik_solutions, ik_options);
    if (result.error())
    {
      // TODO(wolfgang): also print pose where IK failed
      *last_valid_percentage = static_cast<double>(i) / static_cast<double>(waypoints_pose.size());
      return;
    }

    ik_solutions.front().getJoints(&sol);
    seed_tmp_2 = seed_tmp_1;
    seed_tmp_1 = sol;
    tmp_state.setJointGroupPositions(manip_joint_model_group_, sol);
    path.push_back(std::make_shared<moveit::core::RobotState>(tmp_state));
  }

  moveit::core::JumpThreshold thresh(DEFAULT_LINEAR_JUMP_THRESHOLD);
  *last_valid_percentage = robot_state::RobotState::testJointSpaceJump(manip_joint_model_group_, path, thresh);
  if (*last_valid_percentage < 1.0)
  {
    ROS_ERROR_STREAM("jump thresh violated, valid " << *last_valid_percentage);
    return;
  }

  robot_trajectory::RobotTrajectory rt(manip_model_, manip_move_group_.getName());
  for (const auto& path_pose : path)
  {
    rt.addSuffixWayPoint(path_pose, 0.0);
  }

  // resample at 0.01s
  trajectory_processing::TimeOptimalTrajectoryGeneration time_param(0.1, 0.01);
  bool success = time_param.computeTimeStamps(rt, DEFAULT_VELOCITY_SCALING_FACTOR, DEFAULT_ACCELERATION_SCALING_FACTOR);
  if (!success)
  {
    ROS_ERROR("traj param failed");
    *last_valid_percentage = 0.0;
    return;
  }

  rt.getRobotTrajectoryMsg(*trajectory);
}

void RLLIKPlotDataGen::writeEEFvel(const std::vector<trajectory_msgs::JointTrajectoryPoint>& points,
                                   std::ofstream* file)
{
  geometry_msgs::Pose pose, pose_before;
  Eigen::Vector3d point, point_before;
  double arm_angle;
  int config;

  *file << "0.0 0.0" << std::endl;
  for (size_t i = 1; i < points.size(); ++i)
  {
    kinematics_plugin_->getPositionFK(points[i].positions, &pose, &arm_angle, &config);
    transformPoseFromFK(&pose);
    kinematics_plugin_->getPositionFK(points[i - 1].positions, &pose_before, &arm_angle, &config);
    transformPoseFromFK(&pose_before);

    tf::pointMsgToEigen(pose.position, point);
    tf::pointMsgToEigen(pose_before.position, point_before);

    double vel =
        (point - point_before).norm() / (points[i].time_from_start.toSec() - points[i - 1].time_from_start.toSec());
    *file << points[i].time_from_start.toSec() << " " << vel << std::endl;
  }
}

void RLLIKPlotDataGen::tuneParams(const std::vector<geometry_msgs::Pose>& waypoints_pose)
{
  // optimal values from S2 with start y=0.3: k=0.013 alpha=3, delta_t=0.01
  // optimal values from S2 with start y=0.35: k=0.016 alpha=4.3, delta_t=0.04 (all exponents for weights = 1)
  // TODO(wolfgang): to make it more tricky: use start arm angle ~0.3 and move start pose further to right
  // Philipp's values: k=0.02, alpha=10
  const double K_MIN = 0.001;
  const double K_MAX = 0.02;
  const double K_STEP = 0.001;
  const double ALPHA_MIN = 1.5;
  const double ALPHA_MAX = 10.0;
  const double ALPHA_STEP = 0.1;

  const double DELTA_T_MIN = 0.01;
  const double DELTA_T_MAX = 0.3;
  const double DELTA_T_STEP = 0.01;

  RLLInvKinOptions ik_options = ik_default_options_;
  ik_options.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;

  double k_opt = 0.0;
  double alpha_opt = 0.0;
  double t_min = 1000;
  double kexp = K_MIN;
  size_t k_steps = (K_MAX - K_MIN) / K_STEP;
  size_t alpha_steps = (ALPHA_MAX - ALPHA_MIN) / ALPHA_STEP;
  for (size_t i = 0; i < k_steps; ++i)
  {
    kexp += static_cast<double>(i) * K_STEP;

    double alpha = ALPHA_MIN;
    for (size_t j = 0; j < alpha_steps; ++j)
    {
      alpha += static_cast<double>(j) * ALPHA_STEP;
      ik_options.position_exp_k = kexp;
      ik_options.position_exp_alpha = alpha;
      double achieved_exp;
      moveit_msgs::RobotTrajectory traj_exp;
      getTrajIK(waypoints_pose, ik_options, &traj_exp, &achieved_exp);
      if (achieved_exp >= 1.0 && traj_exp.joint_trajectory.points.back().time_from_start.toSec() < t_min)
      {
        k_opt = kexp;
        alpha_opt = alpha;
        t_min = traj_exp.joint_trajectory.points.back().time_from_start.toSec();
      }
    }
  }

  ROS_INFO_STREAM("optimal K " << k_opt << " optimal alpha " << alpha_opt << " with t_min " << t_min);

  ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
  ik_options.minimize_acceleration = true;

  double delta_t_opt = 0.0;
  t_min = 1000;
  double delta_t = DELTA_T_MIN;
  size_t dt_steps = (DELTA_T_MAX - DELTA_T_MIN) / DELTA_T_STEP;
  for (size_t i = 0; i < dt_steps; ++i)
  {
    delta_t += static_cast<double>(i) * DELTA_T_STEP;
    ik_options.delta_t_desired = delta_t;
    double achieved_multi_obj;
    moveit_msgs::RobotTrajectory traj_multi_obj;
    getTrajIK(waypoints_pose, ik_options, &traj_multi_obj, &achieved_multi_obj);
    if (achieved_multi_obj >= 1.0 && traj_multi_obj.joint_trajectory.points.back().time_from_start.toSec() < t_min)
    {
      delta_t_opt = delta_t;
      t_min = traj_multi_obj.joint_trajectory.points.back().time_from_start.toSec();
    }
  }

  ROS_INFO_STREAM("optimal dt " << delta_t_opt << " with t_min " << t_min);
}

void RLLIKPlotDataGen::generateTrajPlotData(const std::vector<geometry_msgs::Pose>& waypoints_pose)
{
  std::ofstream f_eef_vel_exp, f_eef_vel_multi_obj, f_eef_vel_multi_obj_noa, f_eef_vel_fixed;

  f_eef_vel_exp.open(pkg_path_ + "plot_eef_vel_exp.txt");
  f_eef_vel_multi_obj.open(pkg_path_ + "plot_eef_vel_multi_obj.txt");
  f_eef_vel_multi_obj_noa.open(pkg_path_ + "plot_eef_vel_multi_obj_noa.txt");
  f_eef_vel_fixed.open(pkg_path_ + "plot_eef_vel_fixed.txt");

  RLLInvKinOptions ik_options = ik_default_options_;

  double achieved_exp, achieved_multi_obj, achieved_multi_obj_noa, achieved_fixed;
  moveit_msgs::RobotTrajectory traj_exp, traj_multi_obj, traj_multi_obj_noa, traj_fixed;

  ik_options.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;
  getTrajIK(waypoints_pose, ik_options, &traj_exp, &achieved_exp);
  ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
  ik_options.minimize_acceleration = true;
  // ik_options.use_numerical_solver = true;
  getTrajIK(waypoints_pose, ik_options, &traj_multi_obj, &achieved_multi_obj);
  ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
  ik_options.minimize_acceleration = false;
  // ik_options.use_numerical_solver = true;
  getTrajIK(waypoints_pose, ik_options, &traj_multi_obj_noa, &achieved_multi_obj_noa);
  if (achieved_exp < 1.0 || achieved_multi_obj < 1.0 || achieved_multi_obj_noa < 1.0)
  {
    ROS_ERROR("failed to compute all trajectories");
    return;
  }

  ik_options.method = RLLInvKinOptions::ARM_ANGLE_FIXED;
  getTrajIK(waypoints_pose, ik_options, &traj_fixed, &achieved_fixed);
  double fixed_duration = 1000;
  if (achieved_fixed >= 1.0)
  {
    ROS_INFO("traj executable with fixed arm angle");
    fixed_duration = traj_fixed.joint_trajectory.points.back().time_from_start.toSec();
    ROS_INFO_STREAM("fixed arm angle trajectory duration is " << fixed_duration << " seconds");
    writeEEFvel(traj_fixed.joint_trajectory.points, &f_eef_vel_fixed);
  }

  double exp_duration = traj_exp.joint_trajectory.points.back().time_from_start.toSec();
  ROS_INFO_STREAM("exp trajectory duration is " << exp_duration << " seconds");
  double multi_obj_duration = traj_multi_obj.joint_trajectory.points.back().time_from_start.toSec();
  ROS_INFO_STREAM("multi obj trajectory duration is " << multi_obj_duration << " seconds");
  double multi_obj_noa_duration = traj_multi_obj_noa.joint_trajectory.points.back().time_from_start.toSec();
  ROS_INFO_STREAM("multi obj noa trajectory duration is " << multi_obj_noa_duration << " seconds");

  ROS_INFO_STREAM("multi obj is " << (1 - multi_obj_duration / exp_duration) * 100 << "% faster than exp");
  ROS_INFO_STREAM("multi obj noa is " << (1 - multi_obj_noa_duration / exp_duration) * 100 << "% faster than exp");
  if (achieved_fixed >= 1.0)
  {
    ROS_INFO_STREAM("multi obj noa is " << (1 - multi_obj_noa_duration / fixed_duration) * 100
                                        << "% faster than fixed");
  }

  writeEEFvel(traj_exp.joint_trajectory.points, &f_eef_vel_exp);
  writeEEFvel(traj_multi_obj.joint_trajectory.points, &f_eef_vel_multi_obj);
  writeEEFvel(traj_multi_obj_noa.joint_trajectory.points, &f_eef_vel_multi_obj_noa);

  f_eef_vel_exp.close();
  f_eef_vel_multi_obj.close();
  f_eef_vel_multi_obj_noa.close();
  f_eef_vel_fixed.close();
}

void RLLIKPlotDataGen::generateNSPlotData(  // NOLINT readability-function-size
    const std::vector<geometry_msgs::Pose>& waypoints_pose)
{
  std::ofstream f_ns_dist, f_arm_angles;

  f_ns_dist.open(pkg_path_ + "plot_ns_dist.txt");
  f_arm_angles.open(pkg_path_ + "plot_arm_angles.txt");

  RLLInvKinOptions ik_options = ik_default_options_;
  std::vector<double> start_seed = manip_move_group_.getCurrentJointValues();
  RLLKinSeedState seed_state_exp, seed_state_multi_obj, seed_state_multi_obj_noa;
  seed_state_exp.emplace_back(start_seed);
  seed_state_exp.emplace_back(start_seed);
  seed_state_multi_obj.emplace_back(start_seed);
  seed_state_multi_obj.emplace_back(start_seed);
  seed_state_multi_obj_noa.emplace_back(start_seed);
  seed_state_multi_obj_noa.emplace_back(start_seed);

  for (size_t i = 0; i < waypoints_pose.size(); ++i)
  {
    double path_percent = static_cast<double>(i) / static_cast<double>(waypoints_pose.size() - 1) * 100.0;

    RLLKinPoseConfig ik_pose_exp, ik_pose_multi_obj, ik_pose_multi_obj_noa, ik_pose_fixed;
    RLLKinSolutions ik_solutions;
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_exp);
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_multi_obj);
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_multi_obj_noa);
    kinematics_plugin_->transformPose(waypoints_pose[i], &ik_pose_fixed);

    ik_options.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;
    RLLKinMsg result = kinematics_plugin_->callRLLIK(seed_state_exp, &ik_pose_exp, &ik_solutions, ik_options);
    if (result.error())
    {
      ROS_ERROR_STREAM("failed to get an arm angle for exp resolution at " << path_percent);
      return;
    }
    seed_state_exp.back() = ik_solutions.front();
    std::reverse(seed_state_exp.begin(), seed_state_exp.end());

    ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
    ik_options.minimize_acceleration = true;
    // ik_options.use_numerical_solver = true;
    result = kinematics_plugin_->callRLLIK(seed_state_multi_obj, &ik_pose_multi_obj, &ik_solutions, ik_options);
    if (result.error())
    {
      ROS_ERROR_STREAM("failed to get an arm angle for multi-obj resolution at " << path_percent);
      return;
    }
    seed_state_multi_obj.back() = ik_solutions.front();
    std::reverse(seed_state_multi_obj.begin(), seed_state_multi_obj.end());

    ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
    ik_options.minimize_acceleration = false;
    // ik_options.use_numerical_solver = false;
    result = kinematics_plugin_->callRLLIK(seed_state_multi_obj_noa, &ik_pose_multi_obj_noa, &ik_solutions, ik_options);
    if (result.error())
    {
      ROS_ERROR_STREAM("failed to get an arm angle for multi-obj resolution without accel at " << path_percent);
      return;
    }
    seed_state_multi_obj_noa.back() = ik_solutions.front();
    std::reverse(seed_state_multi_obj_noa.begin(), seed_state_multi_obj_noa.end());

    f_arm_angles << path_percent << " " << ik_pose_exp.arm_angle << " " << ik_pose_multi_obj.arm_angle << " "
                 << ik_pose_multi_obj_noa.arm_angle << std::endl;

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
      else if (result.val() == RLLKinMsg::CLOSE_TO_SINGULARITY)
      {
        ROS_WARN_STREAM_ONCE("close to a singularity at " << path_percent << "%, arm angle " << arm_angle << " joints "
                                                          << ik_solutions.front());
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

bool RLLIKPlotDataGen::moveToStart(const rll_msgs::MoveJoints::Request& joints_init,
                                   const geometry_msgs::Pose& pose_init, bool move_to_pose)
{
  rll_msgs::MoveJoints::Response joints_init_resp;
  rll_msgs::MovePTP::Request ptp_pose_req;
  rll_msgs::MovePTP::Response ptp_pose_resp;
  RLLErrorCode error_code;

  std::vector<double> joints(RLL_NUM_JOINTS);
  joints[0] = joints_init.joint_1;
  joints[1] = joints_init.joint_2;
  joints[2] = joints_init.joint_3;
  joints[3] = joints_init.joint_4;
  joints[4] = joints_init.joint_5;
  joints[5] = joints_init.joint_6;
  joints[6] = joints_init.joint_7;
  if (!jointsGoalTooClose(manip_move_group_.getCurrentJointValues(), joints))
  {
    error_code = moveJoints(joints_init, &joints_init_resp);
    if (error_code.failed())
    {
      ROS_FATAL("Moving to start joint config failed");
      return false;
    }
  }
  else
  {
    ROS_INFO("already at joints init pose");
  }

  if (move_to_pose)
  {
    ptp_pose_req.pose = pose_init;
    error_code = movePTP(ptp_pose_req, &ptp_pose_resp);
    if (error_code.failed())
    {
      ROS_FATAL("Moving PTP to start pose failed");
      return false;
    }
  }

  return true;
}

void RLLIKPlotDataGen::prepareSyncExec()
{
  rll_msgs::MoveJoints::Request joints_init;
  rll_msgs::MoveLin::Request goal_pose_req;
  rll_msgs::MoveLin::Response goal_pose_resp;
  geometry_msgs::Pose start_pose, goal_pose;

  e2TestCasePoses(&joints_init, &start_pose, &goal_pose);
  // e3 would be for constant eef orientation
  if (!e4TestCasePoses(&joints_init, &start_pose, &goal_pose))
  {
    return;
  }

  moveit_msgs::RobotTrajectory trajectory, trajectory_total;
  manip_move_group_.setStartStateToCurrentState();
  RLLErrorCode error_code = computeLinearPath(goal_pose, &trajectory);
  if (error_code.failed())
  {
    return;
  }

  trajectory_total = trajectory;

  // for triangle movement
  // eef orientation constant
  // goal_pose.position.y = -0.25;
  goal_pose.position.y = 0.52;
  goal_pose.orientation.x = -0.397975;
  goal_pose.orientation.y = 0.452195;
  goal_pose.orientation.z = -0.00528801;
  goal_pose.orientation.w = 0.79819;
  error_code = computeLinearPath(trajectory_total.joint_trajectory.points.back().positions, goal_pose, &trajectory);
  if (error_code.failed())
  {
    ROS_ERROR("second segment failed");
    return;
  }

  trajectory_total.joint_trajectory.points.insert(trajectory_total.joint_trajectory.points.end(),
                                                  trajectory.joint_trajectory.points.begin(),
                                                  trajectory.joint_trajectory.points.end());

  // constant eef orientation
  // goal_pose.position.y = -0.6;
  // goal_pose.position.z = 0.3;
  goal_pose.position.y = -0.606761;
  goal_pose.position.z = 0.29323;
  goal_pose.orientation.x = 0.237408;
  goal_pose.orientation.y = 0.830265;
  goal_pose.orientation.z = -0.138764;
  goal_pose.orientation.w = 0.484812;
  error_code = computeLinearPath(trajectory_total.joint_trajectory.points.back().positions, goal_pose, &trajectory);
  if (error_code.failed())
  {
    return;
  }

  trajectory_total.joint_trajectory.points.insert(trajectory_total.joint_trajectory.points.end(),
                                                  trajectory.joint_trajectory.points.begin(),
                                                  trajectory.joint_trajectory.points.end());

  bool success = modifyPtpTrajectory(&trajectory_total);
  if (!success)
  {
    return;
  }

  // multi-obj. traj length 8.03453
  // exp 13.1102
  // 38.72% faster
  ROS_INFO_STREAM("traj length " << trajectory_total.joint_trajectory.points.back().time_from_start.toSec());

  sync_exec_plan_.trajectory_ = trajectory_total;
}

void RLLIKPlotDataGen::syncExecCallback(const std_msgs::Empty& /*unused*/)
{
  moveit::planning_interface::MoveItErrorCode moveit_error_code;

  // ROS_INFO("got exec callback");

  moveit_error_code = manip_move_group_.execute(sync_exec_plan_);
  RLLErrorCode error_code = convertMoveItErrorCode(moveit_error_code);
  if (error_code.failed())
  {
    ROS_WARN("MoveIt plan execution failed: error code %s", stringifyMoveItErrorCodes(moveit_error_code));
    return;
  }

  ros::Duration(5.0).sleep();
  rll_msgs::MoveJoints::Request joints_init;
  geometry_msgs::Pose start_pose, goal_pose;
  e4TestCasePoses(&joints_init, &start_pose, &goal_pose);
}

void RLLIKPlotDataGen::startServicesAndRunNode(ros::NodeHandle* nh)
{
  pkg_path_ = ros::package::getPath("rll_ik_eval") + "/";

  ros::AsyncSpinner spinner(0);
  spinner.start();

  RLLMoveIfaceServices* move_iface_ptr = this;
  ros::ServiceServer get_joint_values = nh->advertiseService(
      RLLMoveIfaceServices::GET_JOINT_VALUES_SRV_NAME, &RLLMoveIfaceServices::getCurrentJointValuesSrv, move_iface_ptr);

  ik_default_options_.joint_velocity_scaling_factor = DEFAULT_VELOCITY_SCALING_FACTOR;
  ik_default_options_.joint_acceleration_scaling_factor = DEFAULT_ACCELERATION_SCALING_FACTOR;
  ik_default_options_.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;

  // for synced execution with real robot
  // prepareSyncExec();
  // ros::Subscriber sync_sub = nh->subscribe("/sync_exec", 1, &RLLIKPlotDataGen::syncExecCallback, this);
  // ros::waitForShutdown();

  // usual test case execution with plot generation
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
