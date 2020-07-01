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

#include <rll_move/move_iface_base.h>

class RLLIKPlotDataGen : public RLLMoveIfaceBase
{
public:
  explicit RLLIKPlotDataGen(const ros::NodeHandle& nh) : RLLMoveIfaceBase(nh)
  {
  }

  void startServicesAndRunNode(ros::NodeHandle* nh) override;

private:
  void runTestCase();
  void generateNSPlotData(geometry_msgs::Pose goal);
  static double costNSplot(const RLLKinSeedState& seed, const RLLKinSolutions& sol);
};

#endif  // RLL_IK_EVAL_PLOT_DATA_GENERATION_H
