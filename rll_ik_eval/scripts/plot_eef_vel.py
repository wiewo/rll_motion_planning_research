#! /usr/bin/env python
#
# This file is part of RLL Motion Planning Research
#
# Copyright (C) 2020 Wolfgang Wiedmeyer <wolfgang.wiedmeyer@kit.edu>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.
#

from os import path

import matplotlib.pyplot as plt
import numpy as np

SMALL_SIZE = 12
MEDIUM_SIZE = 14
BIGGER_SIZE = 20

plt.rc('font', size=SMALL_SIZE)          # controls default text sizes
plt.rc('axes', titlesize=SMALL_SIZE)     # fontsize of the axes title
plt.rc('axes', labelsize=MEDIUM_SIZE)    # fontsize of the x and y labels
plt.rc('xtick', labelsize=SMALL_SIZE)    # fontsize of the tick labels
plt.rc('ytick', labelsize=SMALL_SIZE)    # fontsize of the tick labels
plt.rc('legend', fontsize=MEDIUM_SIZE)    # legend fontsize
plt.rc('figure', titlesize=BIGGER_SIZE)  # fontsize of the figure title

SCRIPT_DIR = path.dirname(path.realpath(__file__))


def plot():
    (xdim_exp, ydim_exp, xdim_multi_obj, ydim_multi_obj, xdim_multi_obj_noa,
     ydim_multi_obj_noa) = [], [], [], [], [], []

    for line in open(path.join(SCRIPT_DIR, '../plot_eef_vel_exp.txt'), 'r'):
        values = [float(s) for s in line.split()]
        xdim_exp.append(values[0])
        ydim_exp.append(values[1])

    for line in open(path.join(SCRIPT_DIR,
                               '../plot_eef_vel_multi_obj.txt'), 'r'):
        values = [float(s) for s in line.split()]
        xdim_multi_obj.append(values[0])
        ydim_multi_obj.append(values[1])

    for line in open(path.join(SCRIPT_DIR,
                               '../plot_eef_vel_multi_obj_noa.txt'), 'r'):
        values = [float(s) for s in line.split()]
        xdim_multi_obj_noa.append(values[0])
        ydim_multi_obj_noa.append(values[1])

    xdim_exp = np.array(xdim_exp)
    ydim_exp = np.array(ydim_exp)
    xdim_multi_obj = np.array(xdim_multi_obj)
    ydim_multi_obj = np.array(ydim_multi_obj)
    xdim_multi_obj_noa = np.array(xdim_multi_obj_noa)
    ydim_multi_obj_noa = np.array(ydim_multi_obj_noa)

    plt.xlabel('time [s]')
    plt.ylabel('TCP velocity [m/s]')

    plt.plot(xdim_exp, ydim_exp, label='position-based', linewidth=2.0)
    plt.plot(xdim_multi_obj, ydim_multi_obj, label='multi-objective p-v-a',
             linewidth=2.0)
    plt.plot(xdim_multi_obj_noa, ydim_multi_obj_noa, 'm',
             label='multi-objective p-v', linewidth=2.0)

    plt.legend(loc='upper left')
    plt.xlim(left=0.0)
    plt.ylim(bottom=0.0)
    plt.show()


if __name__ == "__main__":
    plot()
