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

#include <chrono>
#include <fcntl.h>
#include <fstream>
#include <random>

#include <rll_kinematics/redundancy_resolution.h>

int main()  // NOLINT readability-function-size
{
  RLLRedundancyResolution solver;
  RLLInvKinOptions ik_options;

  RLLKinLimbs limb_lengths = { 0.34, 0.4, 0.4, 0.126 };
  RLLKinJointLimits joint_position_limits;
  RLLKinJoints joint_velocity_limits, joint_acceleration_limits;
  joint_position_limits.lower = { -2.93215, -2.05949, -2.93215, -2.05949, -2.93215, -2.05949, -3.01942 };
  joint_position_limits.upper = { 2.93215, 2.05949, 2.93215, 2.05949, 2.93215, 2.05949, 3.01942 };
  joint_velocity_limits = { 1.7104, 1.7104, 1.7453, 2.2689, 2.4434, 3.1415, 3.1415 };
  joint_acceleration_limits = { 5.4444, 5.4444, 5.5555, 7.2222, 7.7777, 10.0, 10.0 };
  solver.initialize(limb_lengths, joint_position_limits, joint_velocity_limits, joint_acceleration_limits);

  const int MAX_SAMPLES = 1 * 1000 * 1000 * 1000;
  int counter = 0;

  std::random_device rd;
  std::default_random_engine random_gen(rd());
  std::array<std::uniform_real_distribution<>, RLL_NUM_JOINTS> joint_values;

  // ik_options.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
  ik_options.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;
  // ik_options.method = RLLInvKinOptions::ARM_ANGLE_FIXED;
  // ik_options.global_configuration_mode = RLLInvKinOptions::SELECT_NEAREST_GLOBAL_CONFIG;
  ik_options.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;
  // ik_options.global_configuration_mode = RLLInvKinOptions::RETURN_ALL_GLOBAL_CONFIGS;

  std::cout << "testing method " << ik_options.method << " and GC mode " << ik_options.global_configuration_mode
            << std::endl;

  for (int i = 0; i < RLL_NUM_JOINTS; ++i)
  {
    joint_values[i] = std::uniform_real_distribution<>(joint_position_limits.lower[i], joint_position_limits.upper[i]);
  }

  while (counter < MAX_SAMPLES)
  {
    RLLKinSolutions solution;
    RLLKinPoseConfig eef_pose;
    RLLKinPoseConfig eef_pose_fk, eef_pose_fk_check;
    RLLKinSeedState seed_state_last, seed_state;
    RLLKinJoints seed_state_front, seed_state_second, seed_state_third;

    do
    {
      for (int i = 0; i < RLL_NUM_JOINTS; ++i)
      {
        seed_state_front[i] = joint_values[i](random_gen);
        seed_state_second[i] = joint_values[i](random_gen);
        seed_state_third[i] = joint_values[i](random_gen);
      }
    } while (ik_options.global_configuration_mode == RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG &&
             (RLLKinGlobalConfig(seed_state_front).val() != RLLKinGlobalConfig(seed_state_second).val() ||
              RLLKinGlobalConfig(seed_state_second).val() != RLLKinGlobalConfig(seed_state_third).val()));

    seed_state.push_back(seed_state_front);
    seed_state_last.push_back(seed_state_second);
    seed_state_last.push_back(seed_state_third);

    RLLKinMsg result = solver.fk(seed_state.front(), &eef_pose_fk);
    eef_pose = eef_pose_fk;
    if (result.error())
    {
      std::cout << "fk error " << result.message() << ", position:" << std::endl;
      std::cout << eef_pose_fk.pose.pos() << std::endl;
      std::cout << "arm angle " << eef_pose_fk.arm_angle << std::endl;
      std::cout << "config '" << eef_pose_fk.config.printVal() << "'" << std::endl;
      exit(EXIT_FAILURE);
    }

    result = solver.ik(seed_state_last, &eef_pose, &solution, ik_options);
    if (result.error())
    {
      std::cout.precision(17);
      std::cout << "error in ik solution at counter " << counter << ": " << result.message() << std::endl;
      std::cout << std::scientific << ", values: " << solution.front() << std::endl;
      std::cout << "config from ik solution '" << eef_pose.config.printVal() << "'" << std::endl;
      std::cout << "seed state last " << seed_state_last.front() << std::endl;
      std::cout << "seed state ik " << seed_state.front() << std::endl;
      std::cout << "position:" << std::endl;
      std::cout << eef_pose_fk.pose.pos() << std::endl;
      std::cout << "orientation:" << std::endl;
      std::cout << eef_pose_fk.pose.ori() << std::endl;
      std::cout << "ik arm angle " << eef_pose.arm_angle << std::endl;
      std::cout << "fk arm angle " << eef_pose_fk.arm_angle << std::endl;
      std::cout << "config goal '" << eef_pose_fk.config.printVal() << "'" << std::endl;
      exit(EXIT_FAILURE);
    }

    result = solver.fk(solution.front(), &eef_pose_fk_check);
    if (result.error())
    {
      std::cout << "after ik check fk error at counter " << counter << ": " << result.message() << std::scientific
                << ", position:" << std::endl;
      std::cout << eef_pose_fk.pose.pos() << std::endl;
      std::cout << "ik arm angle " << eef_pose.arm_angle << std::endl;
      std::cout << "fk arm angle " << eef_pose_fk.arm_angle << std::endl;
      std::cout << "ik config '" << eef_pose.config.printVal() << "'" << std::endl;
      std::cout << "fk config '" << eef_pose_fk.config.printVal() << "'" << std::endl;
      std::cout << "solution values: " << solution.front() << std::endl;
      std::cout << "seed state last " << seed_state_last.front() << std::endl;
      std::cout << "seed state ik " << seed_state.front() << std::endl;
      std::cout << "position:" << std::endl;
      std::cout << eef_pose_fk.pose.pos() << std::endl;
      std::cout << "orientation:" << std::endl;
      std::cout << eef_pose_fk.pose.ori() << std::endl;
      exit(EXIT_FAILURE);
    }

    double pose_diff = (eef_pose_fk_check.pose.pos() - eef_pose_fk.pose.pos()).norm();
    if (pose_diff > RLLKinematicsBase::ZERO_ROUNDING_TOL)
    {
      std::cout << "pose diff too big" << std::endl;
      exit(EXIT_FAILURE);
    }

    seed_state_last = seed_state;
    counter++;
  }

  std::cout << "SUCCESS" << std::endl;

  exit(EXIT_SUCCESS);
}
