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

import matplotlib

matplotlib.use("pgf")
matplotlib.rcParams.update({
    "pgf.texsystem": "pdflatex",
    'font.family': 'serif',
    'text.usetex': True,
    'pgf.rcfonts': False,
})

import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm
from matplotlib.ticker import MaxNLocator
import numpy as np
from numpy.ma import masked_array

# SMALL_SIZE = 12
# MEDIUM_SIZE = 14
# BIGGER_SIZE = 20

SMALL_SIZE = 8
MEDIUM_SIZE = 8
BIGGER_SIZE = 8

plt.rc('font', size=SMALL_SIZE)          # controls default text sizes
plt.rc('axes', titlesize=SMALL_SIZE)     # fontsize of the axes title
plt.rc('axes', labelsize=MEDIUM_SIZE)    # fontsize of the x and y labels
plt.rc('xtick', labelsize=SMALL_SIZE)    # fontsize of the tick labels
plt.rc('ytick', labelsize=SMALL_SIZE)    # fontsize of the tick labels
plt.rc('legend', fontsize=MEDIUM_SIZE)    # legend fontsize
plt.rc('figure', titlesize=BIGGER_SIZE)  # fontsize of the figure title

SCRIPT_DIR = path.dirname(path.realpath(__file__))


def plot():  # pylint: disable=too-many-locals,too-many-statements
    # plot costs over trajectory
    xdim, ydim = [], []
    zdim = []

    tmp = -10
    i = -1
    j = -1
    for line in open(path.join(SCRIPT_DIR, '../plot_ns_dist.txt'), 'r'):
        values = [float(s) for s in line.split()]

        if tmp != values[0]:
            tmp = values[0]
            xdim.append(tmp)
            i = i + 1
            j = 0

        if i == 0:
            ydim.append(values[1])

        zdim.append(values[2])
        j = j + 1

    i = i + 1
    zdim = np.array(zdim)
    zdim = zdim.reshape(i, j)
    zdim = np.transpose(zdim)

    xdim = np.array(xdim)
    ydim = np.array(ydim)

    z_pos = masked_array(zdim, zdim > 0)
    z_pos = z_pos * -1.0
    cmap1 = plt.get_cmap('Reds')
    test = np.amax(z_pos)
    levels1 = MaxNLocator(nbins=200).tick_values(-test * 1.0, test)
    norm1 = BoundaryNorm(levels1, ncolors=cmap1.N, clip=True)
    z_neg = masked_array(zdim, zdim < 0)
    cmap2 = plt.get_cmap('Greens')
    test = np.amax(z_neg)
    levels2 = MaxNLocator(nbins=200).tick_values(-1.0 * test, test)
    norm2 = BoundaryNorm(levels2, ncolors=cmap2.N, clip=True)

    fig, (ax0) = plt.subplots()

    tmp = np.array([0])
    xdim = np.append(tmp, xdim)
    z_pos = z_pos[:-1, :]
    z_neg = z_neg[:-1, :]

    im3 = ax0.pcolormesh(xdim, ydim, z_pos, cmap=cmap1, norm=norm1,
                         edgecolors='face')
    im3.set_rasterized(True)
    im4 = ax0.pcolormesh(xdim, ydim, z_neg, cmap=cmap2, norm=norm2,
                         edgecolors='face')
    im4.set_rasterized(True)

    # set face color background color
    # cbtest = fig.colorbar(im3, ax=ax0, boundaries=np.arange(0, 10.1, 0.1),
    #                       ticks=[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10], pad=0.05)
    # cbtest.ax.set_position(matplotlib.transforms.Bbox([[0.641, 0.53],
    #                                                    [0.9, 0.88]]))
    # cbtest2 = fig.colorbar(im4, ax=ax0, boundaries=np.arange(0, 10.1, 0.1),
    #                        ticks=[], pad=0.05)
    # cbtest2.ax.set_position(matplotlib.transforms.Bbox([[0.63, 0.53],
    #                                                     [0.9, 0.88]]))

    ax0.set_xlabel('path progression [%]')
    ax0.set_ylabel(r'$\psi$ [rad]', labelpad=-1.0)

    angles_0 = []
    angles_1 = []
    angles_2 = []
    for line in open(path.join(SCRIPT_DIR, '../plot_arm_angles.txt'), 'r'):
        values = [float(s) for s in line.split()]

        angles_0.append(values[1])
        angles_1.append(values[2])
        angles_2.append(values[3])

    angles_0 = np.array(angles_0)
    angles_0 = np.append(angles_0, angles_0[angles_0.size - 1])
    angles_1 = np.array(angles_1)
    angles_1 = np.append(angles_1, angles_1[angles_1.size - 1])
    angles_2 = np.array(angles_2)
    angles_2 = np.append(angles_2, angles_2[angles_2.size - 1])

    # ax0.plot(xdim, angles_0, label='Faria et. al.', linewidth=2.0)
    # ax0.plot(xdim, angles_1, label='multi-objective p-v-a', linewidth=2.0)
    # ax0.plot(xdim, angles_2, 'm', label='multi-objective p-v', linewidth=2.0)
    ax0.plot(xdim, np.full((xdim.size, 1), 0.0), 'k',
             label=r'$\psi = \mathrm{const.}$')
    ax0.plot(xdim, angles_0, label='Faria et. al.')
    ax0.plot(xdim, angles_1, label='multi-obj. $s_a = 1$')
    # ax0.plot(xdim, angles_2, 'm', label='multi-obj. $s_a = 0$')

    # ax0.legend(fancybox=True, framealpha=0.7, loc='lower right')
    ax0.legend(fancybox=True, framealpha=0.7, loc='lower center')

    plt.xlim(0, 100)

    # plt.ylim(-1.1, 3)
    plt.ylim(-2.7, 2.7)

    # slides
    # fig.set_size_inches(12, 8)
    fig.set_size_inches(w=3.4, h=2.3)
    plt.tight_layout(pad=0.0)
    plt.savefig('ns2.pgf', dpi=400)

    plt.show()


if __name__ == "__main__":
    plot()
