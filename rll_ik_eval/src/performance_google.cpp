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

#include <benchmark/benchmark.h>
#include <chrono>
#include <fcntl.h>
#include <fstream>
#include <random>
#include <sys/mman.h>      // mlockall()
#include <sys/resource.h>  // needed for getrusage

#include <rll_kinematics/redundancy_resolution.h>

// run with ./devel/lib/rll_ik_eval/rll_ik_performance_eval_google
// --benchmark_report_aggregates_only=true --benchmark_repetitions=10000

// set sudo sysctl kernel.sched_rt_runtime_us=1000000 to ensure that
// non-realtime processes cannot interrupt realtime processes for testing: sudo
// cyclictest -m -a -n -p 99 -i 1000 --latency=-1
// TODO(wolfgang): running as root still better results, need to figure out
// difference latency performance on KaB a lot worse than on test system (at
// least average latency probably still need to disable stuff in BIOS that
// influences clocking and might need to add Grub parameters to force highest C
// state powertop might also help with debugging

bool hasRealtimeKernel()
{
  std::ifstream realtime("/sys/kernel/realtime", std::ios_base::in);
  bool is_realtime;
  realtime >> is_realtime;

  return is_realtime;
}

void setCurrentThreadToRealtime()
{
  if (!hasRealtimeKernel())
  {
    std::cout << "Error: Not running on a realtime kernel" << std::endl;
    return;
  }

  // set to one below maximum priority to still allow watchdogs
  // const int THREAD_PRIORITY = sched_get_priority_max(SCHED_FIFO) - 1;
  const int THREAD_PRIORITY = sched_get_priority_max(SCHED_FIFO);
  if (THREAD_PRIORITY == -1)
  {
    std::cout << "Error: unable to get maximum possible thread priority" << std::endl;
    return;
  }

  sched_param thread_param{};
  thread_param.sched_priority = THREAD_PRIORITY;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &thread_param) != 0)
  {
    std::cout << "Error: unable to set realtime scheduling" << std::endl;
    return;
  }

  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  int cpu_core = 2;

  std::cout << "setting affinity to cpu core " << cpu_core << std::endl;
  CPU_SET(cpu_core, &cpuset);
  if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
  {
    std::cout << "Error: unable to set affinity of realtime thread" << std::endl;
  }

  // didn't help
  // int32_t v = 0;
  // int fd = open("/dev/cpu_dma_latency", O_WRONLY);
  // if (fd < 0) {
  // std::cout << "failed to open /dev/cpu_dma_latency" << std::endl;
  // return;
  // }
  // if (write(fd, &v, sizeof(v)) != sizeof(v)) {
  // std::cout << "failed to write to /dev/cpu_dma_latency" << std::endl;
  // return;
  // }
}

RLLRedundancyResolution SOLVER;
RLLInvKinOptions IK_OPTIONS;

bool INIT = false;
std::array<std::uniform_real_distribution<>, RLL_NUM_JOINTS> JOINT_VALUES;
std::random_device RD;
std::default_random_engine RANDOM_GEN(RD());

static void ikSeeding(benchmark::internal::Benchmark* b)
{
  if (!INIT)
  {
    RLLKinLimbs limb_lengths = { 0.34, 0.4, 0.4, 0.126 };
    RLLKinJointLimits joint_position_limits;
    RLLKinJoints joint_velocity_limits, joint_acceleration_limits;
    joint_position_limits.lower = { -2.93215, -2.05949, -2.93215, -2.05949, -2.93215, -2.05949, -3.01942 };
    joint_position_limits.upper = { 2.93215, 2.05949, 2.93215, 2.05949, 2.93215, 2.05949, 3.01942 };
    joint_velocity_limits = { 1.7104, 1.7104, 1.7453, 2.2689, 2.4434, 3.1415, 3.1415 };
    joint_acceleration_limits = { 5.4444, 5.4444, 5.5555, 7.2222, 7.7777, 10.0, 10.0 };
    SOLVER.initialize(limb_lengths, joint_position_limits, joint_velocity_limits, joint_acceleration_limits);

    setCurrentThreadToRealtime();

    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
    {
      std::cout << "failed to lock memory" << std::endl;
      exit(EXIT_FAILURE);
    }

    for (int i = 0; i < RLL_NUM_JOINTS; ++i)
    {
      JOINT_VALUES[i] =
          std::uniform_real_distribution<>(joint_position_limits.lower[i], joint_position_limits.upper[i]);
    }
  }

  b->Args({ 0 });
  b->Args({ 1 });
  b->Args({ 2 });
  b->Args({ 3 });
}

static void BM_IK(benchmark::State& state)  // NOLINT google-runtime-references
{
  RLLKinSolutions solution;
  RLLKinPoseConfig eef_pose;
  RLLKinPoseConfig eef_pose_fk, eef_pose_fk_check;

  RLLKinSeedState seed_state_last, seed_state;
  RLLKinJoints seed_state_front, seed_state_second, seed_state_third;

  int counter = state.range(0);

  if (counter == 0)
  {
    IK_OPTIONS.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;
    IK_OPTIONS.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;
  }
  else if (counter == 1)
  {
    IK_OPTIONS.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
    IK_OPTIONS.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;
  }
  else if (counter == 2)
  {
    IK_OPTIONS.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
    IK_OPTIONS.global_configuration_mode = RLLInvKinOptions::SELECT_NEAREST_GLOBAL_CONFIG;
  }
  else if (counter == 3)
  {
    IK_OPTIONS.method = RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE;
    IK_OPTIONS.global_configuration_mode = RLLInvKinOptions::RETURN_ALL_GLOBAL_CONFIGS;
  }

  do
  {
    for (int i = 0; i < RLL_NUM_JOINTS; ++i)
    {
      seed_state_front[i] = JOINT_VALUES[i](RANDOM_GEN);
      seed_state_second[i] = JOINT_VALUES[i](RANDOM_GEN);
      seed_state_third[i] = JOINT_VALUES[i](RANDOM_GEN);
    }
  } while (IK_OPTIONS.global_configuration_mode == RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG &&
           (RLLKinGlobalConfig(seed_state_front).val() != RLLKinGlobalConfig(seed_state_second).val() ||
            RLLKinGlobalConfig(seed_state_second).val() != RLLKinGlobalConfig(seed_state_third).val()));

  seed_state.push_back(seed_state_front);
  seed_state_last.push_back(seed_state_second);
  seed_state_last.push_back(seed_state_third);

  // std::cout << "testing with seed " << seed_state.front() << std::endl;
  // std::cout << "and last seed " << seed_state_last.front() << std::endl;

  RLLKinMsg result = SOLVER.fk(seed_state.front(), &eef_pose_fk);
  eef_pose = eef_pose_fk;
  if (result.error())
  {
    std::cout << "fk error " << result.message() << ", position:" << std::endl;
    std::cout << eef_pose_fk.pose.pos() << std::endl;
    std::cout << "arm angle " << eef_pose_fk.arm_angle << std::endl;
    std::cout << "config '" << eef_pose_fk.config.printVal() << "'" << std::endl;
    exit(EXIT_FAILURE);
  }

  if (!INIT)
  {
    // Do one throwaway call at the start as this one will cause page faults.
    // Then enough memory should be locked.
    result = SOLVER.ik(seed_state_last, &eef_pose, &solution, IK_OPTIONS);
    INIT = true;
  }

  for (auto _ : state)
  {
    // This code gets timed
    result = SOLVER.ik(seed_state_last, &eef_pose, &solution, IK_OPTIONS);
  }

  if (result.error())
  {
    std::cout.precision(17);
    std::cout << "error in ik solution: " << result.message() << std::endl;
    std::cout << std::scientific << ", values: " << solution.front() << std::endl;
    std::cout << "ik config '" << eef_pose.config.printVal() << "'" << std::endl;
    std::cout << "seed state last " << seed_state_last.front() << std::endl;
    std::cout << "seed state ik " << seed_state.front() << std::endl;
    std::cout << "position:" << std::endl;
    std::cout << eef_pose_fk.pose.pos() << std::endl;
    std::cout << "orientation:" << std::endl;
    std::cout << eef_pose_fk.pose.ori() << std::endl;
    std::cout << "ik arm angle " << eef_pose.arm_angle << std::endl;
    std::cout << "fk arm angle " << eef_pose_fk.arm_angle << std::endl;
    std::cout << "config '" << eef_pose_fk.config.printVal() << "'" << std::endl;
    exit(EXIT_FAILURE);
  }

  result = SOLVER.fk(solution.front(), &eef_pose_fk_check);
  if (result.error())
  {
    std::cout << "after ik check fk error " << result.message() << std::scientific << ", position:" << std::endl;
    std::cout << eef_pose_fk.pose.pos() << std::endl;
    std::cout << "ik arm angle " << eef_pose.arm_angle << std::endl;
    std::cout << "fk arm angle " << eef_pose_fk.arm_angle << std::endl;
    std::cout << "ik config '" << eef_pose.config.printVal() << "'" << std::endl;
    std::cout << "fk config '" << eef_pose_fk.config.printVal() << "'" << std::endl;
    std::cout << "solution values: " << solution.front() << std::endl;
    exit(EXIT_FAILURE);
  }

  double pose_diff = (eef_pose_fk_check.pose.pos() - eef_pose_fk.pose.pos()).norm();
  if (pose_diff > RLLKinematicsBase::ZERO_ROUNDING_TOL)
  {
    std::cout << "pose diff too big" << std::endl;
    exit(EXIT_FAILURE);
  }
}

BENCHMARK(BM_IK)->Apply(ikSeeding)->ComputeStatistics("max", [](const std::vector<double>& v) -> double {
  return *(std::max_element(std::begin(v), std::end(v)));
});

BENCHMARK_MAIN()
