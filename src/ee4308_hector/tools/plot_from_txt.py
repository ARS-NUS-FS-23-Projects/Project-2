import numpy as np
import matplotlib.pyplot as plt
import csv

x_true = []
x_est = []
y_true = []
y_est = []
z_true = []
z_est = []
a_true = []
a_est = []
 
with open('/home/pbreuer/ROS1/ee4308/Project-2/EKF_data.txt', 'r') as datafile:
    plotting = csv.reader(datafile, delimiter=',')
     
    for ROWS in plotting:
        x_true.append(float(ROWS[0]))
        x_est.append(float(ROWS[1]))
        y_true.append(float(ROWS[2]))
        y_est.append(float(ROWS[3]))
        z_true.append(float(ROWS[4]))
        z_est.append(float(ROWS[5]))
        a_true.append(float(ROWS[6]))
        a_est.append(float(ROWS[7]))

""" rc_fonts = {
    "text.usetex": True,
}
plt.rcParams.update(rc_fonts) """

plt.figure()
plt.plot(x_true[20:-50], y_true[20:-50], c='g', label='ground truth')
plt.plot(x_est[20:-50], y_est[20:-50], c='r', label='estimate')
plt.xlim(min([min(x_true), min(x_est)]), max([max(x_true), max(x_est)]))
plt.ylim(min([min(y_true), min(y_est)]), max([max(y_true), max(y_est)]))
plt.xlabel('x [m]')
plt.ylabel('y [m]')
plt.title('XY Position')
plt.legend()
plt.savefig(fname='/home/pbreuer/ROS1/ee4308/Project-2/xy.pdf', format='pdf')
plt.show()

plt.figure()
plt.plot(z_true[20:-50], c='g', label='ground truth')
plt.plot(z_est[20:-50], c='r', label='estimate')
plt.ylim(min([min(z_true), min(z_est)]), max([max(z_true), max(z_est)]))
plt.xlabel('time step [-]')
plt.ylabel('z [m]')
plt.title('Z Position')
plt.legend()
plt.savefig(fname='/home/pbreuer/ROS1/ee4308/Project-2/z.pdf', format='pdf')
plt.show()

plt.figure()
plt.plot(a_true[20:-50], c='g', label='ground truth')
plt.plot(a_est[20:-50], c='r', label='estimate')
plt.ylim(min([min(a_true[20:-50]), min(a_est[20:-50])]), max([max(a_true[20:-50]), max(a_est[20:-50])]))
plt.xlabel('time step [-]')
plt.ylabel('yaw [rad]')
plt.title('Yaw Angle')
plt.legend()
plt.savefig(fname='/home/pbreuer/ROS1/ee4308/Project-2/yaw.pdf', format='pdf')
plt.show()