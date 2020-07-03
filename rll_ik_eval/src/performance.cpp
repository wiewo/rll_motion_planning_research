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
#include <sys/mman.h>      // mlockall()
#include <sys/resource.h>  // needed for getrusage

#include <rll_kinematics/redundancy_resolution.h>

// set sudo sysctl kernel.sched_rt_runtime_us=1000000 to ensure that non-realtime processes cannot interrupt realtime
// processes for testing: sudo cyclictest -m -a -n -p 99 -i 1000 --latency=-1
// TODO(wolfgang): running as root still better results, need to figure out difference
// latency performance on KaB a lot worse than on test system (at least average latency
// probably still need to disable stuff in BIOS that influences clocking and might need to add Grub parameters to force
// highest C state powertop might also help with debugging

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

timespec diff(timespec start, timespec end)
{
  timespec temp;

  if ((end.tv_nsec - start.tv_nsec) < 0)
  {
    temp.tv_sec = end.tv_sec - start.tv_sec - 1;
    temp.tv_nsec = 1000000000 + end.tv_nsec - start.tv_nsec;
  }
  else
  {
    temp.tv_sec = end.tv_sec - start.tv_sec;
    temp.tv_nsec = end.tv_nsec - start.tv_nsec;
  }

  return temp;
}

int main()  // NOLINT readability-function-size
{
  RLLRedundancyResolution solver;
  RLLInvKinOptions ik_options;

  RLLKinLimbs limb_lengths = { 0.34, 0.4, 0.4, 0.126 };
  RLLKinJointLimits joint_position_limits;
  joint_position_limits.lower = { -2.93215, -2.05949, -2.93215, -2.05949, -2.93215, -2.05949, -3.01942 };
  joint_position_limits.upper = { 2.93215, 2.05949, 2.93215, 2.05949, 2.93215, 2.05949, 3.01942 };
  solver.initialize(limb_lengths, joint_position_limits);

  RLLKinSolutions solution;
  RLLKinPoseConfig eef_pose;
  RLLKinPoseConfig eef_pose_fk, eef_pose_fk_check;
  RLLKinSeedState seed_state_last, seed_state, seed_state_last_slowest, seed_state_slowest;
  seed_state_last.push_back(RLLKinJoints());

  const int MAX_SAMPLES = 1 * 1000 * 1000;
  int counter = 0;
  int index_max = -1;
  int64_t time_total = 0;
  int time_max = 0;
  timespec t_start, t_stop;

  std::random_device rd;
  std::default_random_engine random_gen(rd());
  std::array<std::uniform_real_distribution<>, RLL_NUM_JOINTS> joint_values;

  ik_options.method = RLLInvKinOptions::POSITION_RESOLUTION_EXP;
  ik_options.global_configuration_mode = RLLInvKinOptions::SELECT_NEAREST_GLOBAL_CONFIG;

  setCurrentThreadToRealtime();

  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
  {
    std::cout << "failed to lock memory" << std::endl;
    exit(EXIT_FAILURE);
  }

  struct rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  std::cout << "Pagefaults, Major: " << usage.ru_majflt << " Minor: " << usage.ru_minflt << std::endl;

  for (int i = 0; i < RLL_NUM_JOINTS; ++i)
  {
    joint_values[i] = std::uniform_real_distribution<>(joint_position_limits.lower[i], joint_position_limits.upper[i]);
  }

  while (counter < MAX_SAMPLES)
  {
    seed_state.clear();
    RLLKinJoints seed_state_front;

    do
    {
      for (int i = 0; i < RLL_NUM_JOINTS; ++i)
      {
        seed_state_front[i] = joint_values[i](random_gen);
      }
    } while (ik_options.global_configuration_mode == RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG &&
             // TODO(wolfgang): This doesn't work. Then always the same global config is used. Instead, calculate both
             // the seed state and the new pose until they have the same config.
             RLLKinGlobalConfig(seed_state_front).val() != RLLKinGlobalConfig(seed_state_last.front()).val());

    seed_state.push_back(seed_state_front);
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

    if (counter == 0)
    {
      // Do one throwaway call at the start as this one will cause page faults. Then enough memory should be locked.
      result = solver.ik(seed_state_last, &eef_pose, &solution, ik_options);

      getrusage(RUSAGE_SELF, &usage);
      std::cout << "Pagefaults, Major: " << usage.ru_majflt << " Minor: " << usage.ru_minflt << std::endl;
    }

    int time_total_local = 0;
    const int SAMPLES_LOCAL = 1;
    int counter_local = 0;
    int time_local;
    while (counter_local < SAMPLES_LOCAL)
    {
      clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t_start);
      result = solver.ik(seed_state_last, &eef_pose, &solution, ik_options);
      clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t_stop);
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

      result = solver.fk(solution.front(), &eef_pose_fk_check);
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

      timespec time_diff = diff(t_start, t_stop);
      int time_elapsed = time_diff.tv_nsec;
      time_total_local += time_elapsed;
      counter_local++;
    }

    time_local = time_total_local / SAMPLES_LOCAL;
    time_total += time_local;

    if (time_local > time_max)
    {
      time_max = time_local;
      seed_state_last_slowest = seed_state_last;
      seed_state_slowest = seed_state;
      index_max = counter + 1;
    }

    seed_state_last = seed_state;
    counter++;
  }

  std::cout << "SUCCESS" << std::endl;
  std::cout << "average exec time " << time_total / counter << " nanoseconds" << std::endl;
  std::cout << "max exec time " << time_max << " nanoseconds" << std::endl;
  std::cout << "max index " << index_max << std::endl;
  std::cout << "seed state slowest " << seed_state_slowest.front() << std::endl;
  std::cout << "seed state slowest last " << seed_state_last_slowest.front() << std::endl;

  getrusage(RUSAGE_SELF, &usage);

  std::cout << "Pagefaults, Major: " << usage.ru_majflt << " Minor: " << usage.ru_minflt << std::endl;

  exit(EXIT_SUCCESS);
}
