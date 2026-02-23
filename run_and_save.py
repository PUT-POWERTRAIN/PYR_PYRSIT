#!/usr/bin/env python3


import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from pure_pursuit_sim import (
    State, Control, BoatModel, PurePursuitController,
    generate_lemniscate_path, find_closest_point,
    save_trajectory_to_txt, save_path_to_txt
)
import os
from datetime import datetime


def run_simulation(
    lookahead_distance: float = 6.0,
    boat_length: float = 2.5,
    mass: float = 100.0,
    inertia: float = 40.0,
    drag_linear: float = 40.0,
    drag_angular: float = 60.0,
    target_speed: float = 2.0,
    dt: float = 0.05,
    max_steps: int = 800,
    path_type: str = "lemniscate"  # "lemniscate", "circle", or "figure8"
):
    """
    Run a complete pure pursuit simulation and return trajectory data.

    Args:
        lookahead_distance: Pure pursuit lookahead distance
        boat_length: Length of the boat
        mass: Boat mass (kg)
        inertia: Moment of inertia
        drag_linear: Linear drag coefficient
        drag_angular: Angular drag coefficient
        target_speed: Target speed (m/s)
        dt: Time step
        max_steps: Maximum simulation steps
        path_type: Type of path to generate

    Returns:
        Dictionary with trajectory and lookahead data
    """
    # Generate path
    if path_type == "lemniscate":
        path = generate_lemniscate_path(n_points=300)
    elif path_type == "circle":
        t = np.linspace(0, 2*np.pi, 300)
        path = np.column_stack([15*np.cos(t), 15*np.sin(t)])
    elif path_type == "figure8":
        t = np.linspace(0, 2*np.pi, 300)
        path = np.column_stack([20*np.sin(t), 20*np.sin(t)*np.cos(t)])
    else:
        path = generate_lemniscate_path()

    # Initialize boat and controller
    boat = BoatModel(mass=mass, inertia=inertia, length=boat_length,
                     drag_linear=drag_linear, drag_angular=drag_angular)
    controller = PurePursuitController(lookahead_distance=lookahead_distance,
                                       boat_length=boat_length)

    # Initial state
    start_idx = min(5, len(path) - 1)
    dx = path[start_idx, 0] - path[0, 0]
    dy = path[start_idx, 1] - path[0, 1]
    initial_yaw = np.arctan2(dy, dx)

    state = State(x=path[0, 0], y=path[0, 1], yaw=initial_yaw,
                  vx=0.0, vy=0.0, r=0.0)
    current_idx = find_closest_point(state, path)

    # Storage
    trajectory_x = [state.x]
    trajectory_y = [state.y]
    lookahead_x = []
    lookahead_y = []
    speeds = []

    # Run simulation
    for step in range(max_steps):
        # Find lookahead point
        lookahead_point, current_idx = controller.find_lookahead_point(
            state, path, current_idx
        )

        # Check if reached end
        dist_to_end = np.sqrt((path[-1, 0] - state.x)**2 +
                             (path[-1, 1] - state.y)**2)
        if dist_to_end < controller.lookahead_distance / 2:
            lookahead_point = None

        # Compute control
        if lookahead_point is not None:
            lookahead_x.append(lookahead_point[0])
            lookahead_y.append(lookahead_point[1])
            control = controller.compute_control(state, lookahead_point, target_speed)
        else:
            control = Control(rudder=0.0, thrust=0.0)

        # Apply dynamics
        state = boat.step(state, control, dt)

        # Store data
        trajectory_x.append(state.x)
        trajectory_y.append(state.y)
        speed = np.sqrt(state.vx**2 + state.vy**2)
        speeds.append(speed)

    return {
        'path': path,
        'trajectory_x': trajectory_x,
        'trajectory_y': trajectory_y,
        'lookahead_x': lookahead_x,
        'lookahead_y': lookahead_y,
        'speeds': speeds,
        'lookahead_distance': lookahead_distance
    }


def plot_results(data, save_plot=True):
    """Create a plot of the simulation results."""
    fig, ax = plt.subplots(figsize=(12, 9))

    # Plot reference path
    ax.plot(data['path'][:, 0], data['path'][:, 1], 'b--',
            linewidth=1.5, alpha=0.6, label='Reference Path')

    # Plot trajectory
    ax.plot(data['trajectory_x'], data['trajectory_y'], 'r-',
            linewidth=2, label='Boat Trajectory')

    # Plot lookahead trace
    ax.plot(data['lookahead_x'], data['lookahead_y'], 'g:',
            linewidth=1, alpha=0.5, label='Lookahead Trace')

    # Plot start and end points
    ax.plot(data['trajectory_x'][0], data['trajectory_y'][0], 'go',
            markersize=12, label='Start', zorder=10)
    ax.plot(data['trajectory_x'][-1], data['trajectory_y'][-1], 'rs',
            markersize=12, label='End', zorder=10)

    # Draw some lookahead circles along the trajectory
    n_circles = 10
    indices = np.linspace(0, len(data['trajectory_x'])-1, n_circles, dtype=int)
    for i in indices:
        if i < len(data['lookahead_x']):
            circle = Circle((data['trajectory_x'][i], data['trajectory_y'][i]),
                           data['lookahead_distance'], fill=False,
                           edgecolor='green', linestyle='--',
                           linewidth=1, alpha=0.3)
            ax.add_patch(circle)

    ax.set_xlabel('X Position (m)')
    ax.set_ylabel('Y Position (m)')
    ax.set_title(f'Pure Pursuit Simulation (Lookahead: {data["lookahead_distance"]:.1f}m)')
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')

    if save_plot:
        os.makedirs('output', exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        plot_file = f'output/plot_{timestamp}.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"Plot saved to {plot_file}")

    plt.show()


def main():
    """Run simulation and save results."""
    print("Running Pure Pursuit simulation...")

    # Run simulation
    data = run_simulation(
        lookahead_distance=6.0,
        boat_length=2.5,
        target_speed=2.0,
        path_type="lemniscate"
    )

    # Create output directory
    os.makedirs('output', exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    # Save trajectory data
    traj_file = f'output/trajectory_{timestamp}.txt'
    save_trajectory_to_txt(traj_file, data['trajectory_x'], data['trajectory_y'],
                          data['speeds'], data['lookahead_x'], data['lookahead_y'])

    # Save path
    path_file = f'output/path_{timestamp}.txt'
    save_path_to_txt(path_file, data['path'])

    # Plot results
    plot_results(data, save_plot=True)

    print(f"\nSimulation complete!")
    print(f"Trajectory points: {len(data['trajectory_x'])}")
    print(f"Lookahead points: {len(data['lookahead_x'])}")
    print(f"Average speed: {np.mean(data['speeds']):.2f} m/s")


if __name__ == "__main__":
    main()
