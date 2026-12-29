import sys
import csv
import math
import matplotlib.pyplot as plt

x_goal = 1.0
y_goal = 1.0

def normalize_angle(angle):
    while angle > math.pi:
        angle-=2*math.pi
    while angle < -math.pi:
        angle+=2*math.pi
    return angle

def read_run(filename):
    times,xs,ys, yaws, linear_cmds, angular_cmds, distances = [],[],[],[],[],[],[]
    with open(filename, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            dy = y_goal - float(row['y'])
            dx = x_goal - float(row['x'])
            distance = math.hypot(dx,dy)
            distances.append(distance)
            times.append(float(row['time']))
            xs.append(float(row['x']))
            ys.append(float(row['y']))
            yaws.append(float(row['yaw']))
            linear_cmds.append(float(row['linear_cmd']))
            angular_cmds.append(float(row['angular_cmd']))

    return times, xs, ys, yaws, linear_cmds, angular_cmds, distances


def compute_speeds(xs, ys, yaws, times):
    linear_velocities, angular_velocities = [],[]
    for t in range(1, len(times)):
        dx = xs[t] - xs[t-1]
        dy = ys[t] - ys[t-1]
        ds = math.hypot(dx,dy)
        time_diff = times[t] - times[t-1]
        linear_velocity = ds/time_diff
        d_yaw = normalize_angle(yaws[t] - yaws[t-1])
        angular_velocity = d_yaw/time_diff
        linear_velocities.append(linear_velocity)
        angular_velocities.append(angular_velocity)
    return linear_velocities, angular_velocities


def plot_path_and_distance(xs, ys, times, distances):
    fig, (ax1,ax2) = plt.subplots(1,2,figsize=(12,5))

    ax1.plot(xs, ys, label='path')
    ax1.plot(x_goal, y_goal, 'rx', markersize=12, label='goal')
    ax1.set_xlabel('x [m]')
    ax1.set_ylabel('y [m]')
    ax1.set_title('Robot path')
    ax1.axis('equal')
    ax1.grid(True)
    ax1.legend()

    ax2.plot(times, distances, label="distance to the goal")
    ax2.axhline(0.05, linestyle='--', color='gray', label='tolerance')
    ax2.set_xlabel('time [s]')
    ax2.set_ylabel('distance [m]')
    ax2.set_title('Distance to the Goal')
    # ax2.set_yscale('log')
    ax2.grid(True)
    ax2.legend()

    plt.tight_layout()

def plot_speeds(times, linear_velocities, angular_velocities, linear_cmds, angular_cmds):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7), sharex=True)

    ax1.plot(times, linear_velocities, label='linear velocity')
    ax1.plot(times, linear_cmds, label='linear commands', linestyle='--')
    ax1.set_xlabel('time [s]')
    ax1.set_ylabel('linear velocity [m/s]')
    ax1.set_title('Linear Velocity Analysis')
    ax1.grid(True)
    ax1.legend()
    
    ax2.plot(times, angular_velocities, label='angular velocity')
    ax2.plot(times, angular_cmds, label='angular commands', linestyle='--')
    ax2.set_xlabel('time [s]')
    ax2.set_ylabel('angular velocity [rad/s]')
    ax2.set_title('Angular Velocity Analysis')
    ax2.grid(True)
    ax2.legend()

    plt.tight_layout()


if __name__ == "__main__":
    times, xs, ys, yaws, linear_cmds, angular_cmds, distances = read_run(sys.argv[1])
    linear_velocities, angular_velocities = compute_speeds(xs, ys, yaws, times)
    plot_path_and_distance(xs, ys, times, distances)
    plot_speeds(times[1:], linear_velocities, angular_velocities, linear_cmds[1:], angular_cmds[1:])
    plt.show()