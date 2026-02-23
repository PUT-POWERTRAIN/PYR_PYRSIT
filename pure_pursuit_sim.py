#!/usr/bin/env python3

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Slider
from matplotlib.patches import Polygon, Circle
from dataclasses import dataclass
from typing import List, Tuple, Optional
import os


@dataclass
class State:
    """Boat state: x, y position, yaw angle, and velocities"""
    x: float
    y: float
    yaw: float      # heading angle
    vx: float       # longitudinal velocity (forward)
    vy: float       # lateral velocity (sideways drift)
    r: float        # yaw rate (turning speed)


@dataclass
class Control:
    """Control inputs: thrust and rudder angle"""
    thrust: float   # Forward force/acceleration
    rudder: float   # Rudder angle (affects turning)


cla

    def __init__(
        self,                       #LOSOWE WARTOSCI
        mass: float = 100.0,        # kg
        inertia: float = 50.0,       # moment of inertia (kg*m^2)
        length: float = 2.0,         # boat length (m)
        drag_linear: float = 20.0,   # linear drag coefficient
        drag_angular: float = 30.0   # angular drag coefficient
    ):
        self.mass = mass
        self.inertia = inertia
        self.length = length
        self.drag_linear = drag_linear
        self.drag_angular = drag_angular

    def step(self, state: State, control: Control, dt: float) -> State:
        """
        Propagate boat dynamics with inertia

        Args:
            state: Current boat state
            control: Control inputs (thrust, rudder)
            dt: Time step

        Returns:
            New state with inertia effects
        """
        # Longitudinal acceleration (forward/backward)
        # F = ma -> a = F/m
        ax = (control.thrust - self.drag_linear * state.vx) / self.mass

        # Lateral acceleration (sideways drift)
        # Boats drift sideways when turning, resisted by water drag
        ay = (-self.drag_linear * state.vy -
              state.vx * state.r) / self.mass

        # Yaw acceleration (turning)
        # Rudder creates torque based on forward speed
        rudder_force = control.rudder * state.vx * 50.0  # rudder effectiveness
        alpha = (rudder_force * self.length / 2 -
                 self.drag_angular * state.r) / self.inertia

        # Update velocities with inertia (Euler integration)
        vx_new = state.vx + ax * dt
        vy_new = state.vy + ay * dt
        r_new = state.r + alpha * dt

        # Update position and heading
        # Transform velocities to global frame
        cos_yaw = np.cos(state.yaw)
        sin_yaw = np.sin(state.yaw)

        x_new = state.x + (vx_new * cos_yaw - vy_new * sin_yaw) * dt
        y_new = state.y + (vx_new * sin_yaw + vy_new * cos_yaw) * dt
        yaw_new = state.yaw + r_new * dt

        return State(x=x_new, y=y_new, yaw=yaw_new, vx=vx_new, vy=vy_new, r=r_new)


class PurePursuitController:
    """Pure Pursuit controller for boat path tracking"""

    def __init__(self, lookahead_distance: float, boat_length: float = 2.0):
        self.lookahead_distance = lookahead_distance
        self.boat_length = boat_length
        self.max_rudder = np.radians(35)  # Maximum rudder angle
        self.max_thrust = 150.0  # Maximum thrust force

    def compute_control(self, state: State, lookahead_point: np.ndarray,
                       target_speed: float = 2.0) -> Control:
        """
        Compute rudder and thrust using pure pursuit

        Args:
            state: Current boat state
            lookahead_point: Target [x, y] point to steer towards
            target_speed: Desired cruising speed

        Returns:
            Control: Rudder angle and thrust
        """
        # Calculate angle to lookahead point
        dx = lookahead_point[0] - state.x
        dy = lookahead_point[1] - state.y

        # Transform to boat coordinate system
        local_x = dx * np.cos(state.yaw) + dy * np.sin(state.yaw)
        local_y = -dx * np.sin(state.yaw) + dy * np.cos(state.yaw)

        # Calculate desired heading angle
        alpha = np.arctan2(local_y, local_x)

        # Pure pursuit: curvature = 2 * sin(alpha) / lookahead_distance
        curvature = 2.0 * np.sin(alpha) / self.lookahead_distance

        # Convert curvature to rudder angle
        # More curvature = larger rudder angle
        desired_rudder = np.clip(
            np.arctan(curvature * self.boat_length),
            -self.max_rudder,
            self.max_rudder
        )

        # Speed control: simple P-controller to maintain target speed
        speed_error = target_speed - state.vx
        thrust = np.clip(
            100.0 + 50.0 * speed_error,  # base thrust + correction
            0.0,
            self.max_thrust
        )

        return Control(rudder=desired_rudder, thrust=thrust)

    def find_lookahead_point(
        self,
        state: State,
        path: np.ndarray,
        current_idx: int
    ) -> Tuple[np.ndarray, int]:
        """Find the lookahead point on the path"""
        # First, find the closest point on the path (search near current_idx)
        search_range = 20  # Look within this many points of current_idx
        start_search = max(0, current_idx - search_range)

        min_dist = float('inf')
        closest_idx = current_idx
        for i in range(start_search, min(len(path), current_idx + search_range + 1)):
            dist = np.sqrt((path[i, 0] - state.x)**2 + (path[i, 1] - state.y)**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i

        # Now search forward from the closest point to find lookahead distance
        lookahead_idx = closest_idx
        for i in range(closest_idx, len(path)):
            dist = np.sqrt((path[i, 0] - state.x)**2 + (path[i, 1] - state.y)**2)
            if dist >= self.lookahead_distance:
                lookahead_idx = i
                break
            lookahead_idx = i

        return path[lookahead_idx], lookahead_idx


def generate_lemniscate_path(n_points: int = 300) -> np.ndarray:
    """Generate a figure-8 lemniscate path"""
    t = np.linspace(0, 2 * np.pi, n_points)
    scale = 15.0
    x = scale * np.cos(t) / (1 + np.sin(t)**2)
    y = scale * np.sin(t) * np.cos(t) / (1 + np.sin(t)**2)
    return np.column_stack([x, y])


def find_closest_point(state: State, path: np.ndarray) -> int:
    """Find the index of the closest point on the path"""
    distances = np.sqrt((path[:, 0] - state.x)**2 + (path[:, 1] - state.y)**2)
    return np.argmin(distances)


def save_trajectory_to_txt(filename: str, trajectory_x: List[float],
                          trajectory_y: List[float], speeds: List[float],
                          lookahead_x: List[float], lookahead_y: List[float]):
    """Save trajectory and lookahead points to txt file"""
    with open(filename, 'w') as f:
        f.write("# Pure Pursuit Trajectory Data\n")
        f.write("# Columns: time, x, y, speed, lookahead_x, lookahead_y\n")
        f.write("#" + "-" * 70 + "\n")

        # Use the length of trajectory as reference
        n = len(trajectory_x)
        for i in range(n):
            t = i * 0.05  # dt
            x = trajectory_x[i]
            y = trajectory_y[i]
            speed = speeds[i] if i < len(speeds) else 0.0

            # Lookahead may be shorter (stops at end)
            if i < len(lookahead_x) and i < len(lookahead_y):
                la_x = lookahead_x[i]
                la_y = lookahead_y[i]
            else:
                la_x = ""
                la_y = ""

            if la_x and la_y:
                f.write(f"{t:.3f}, {x:.4f}, {y:.4f}, {speed:.4f}, {la_x:.4f}, {la_y:.4f}\n")
            else:
                f.write(f"{t:.3f}, {x:.4f}, {y:.4f}, {speed:.4f}, ,\n")

    print(f"Trajectory saved to {filename}")


def save_path_to_txt(filename: str, path: np.ndarray):
    """Save reference path to txt file"""
    with open(filename, 'w') as f:
        f.write("# Reference Path\n")
        f.write("# Columns: x, y\n")
        f.write("#" + "-" * 40 + "\n")
        for i in range(len(path)):
            f.write(f"{path[i, 0]:.4f}, {path[i, 1]:.4f}\n")
    print(f"Path saved to {filename}")


class InteractiveBoatSimulation:
    """Interactive boat simulation with pure pursuit"""

    def __init__(self):
        # Simulation parameters
        self.dt = 0.05
        self.max_steps = 1200
        self.max_laps = 2  # Run for 2 laps on closed paths

        # Generate path
        self.path = generate_lemniscate_path()

        # Initialize boat model and controller
        # Reduced inertia and mass, increased drag for better tracking
        # Increased lookahead for stability on curved path
        self.boat = BoatModel(mass=100.0, inertia=40.0, length=2.5,
                            drag_linear=40.0, drag_angular=60.0)
        self.controller = PurePursuitController(lookahead_distance=5.0, boat_length=2.5)

        # Initial state - set yaw to match path direction at start
        start_idx = 5  # Look ahead a few points to get initial direction
        dx = self.path[start_idx, 0] - self.path[0, 0]
        dy = self.path[start_idx, 1] - self.path[0, 1]
        initial_yaw = np.arctan2(dy, dx)

        self.state = State(x=self.path[0, 0], y=self.path[0, 1], yaw=initial_yaw,
                          vx=0.0, vy=0.0, r=0.0)

        # Find initial closest point
        self.current_idx = find_closest_point(self.state, self.path)

        # Storage for trajectory
        self.trajectory_x = [self.state.x]
        self.trajectory_y = [self.state.y]
        self.lookahead_x = []
        self.lookahead_y = []
        self.speeds = []

        # Lap tracking for closed-loop paths
        self.last_idx = 0
        self.completed_laps = 0

        # User-controlled lookahead point (if manually set)
        self.manual_lookahead: Optional[np.ndarray] = None

        # Drawing mode for creating custom trajectory
        self.draw_mode = False
        self.drawing = False
        self.drawn_path_x = []
        self.drawn_path_y = []
        self.drawn_line = None

        # Setup plot
        self.fig, self.ax = plt.subplots(figsize=(12, 9))
        self.setup_plot()

        # Animation
        self.anim = None
        self.is_paused = False
        self.frame_idx = 0

    def setup_plot(self):
        """Setup the plot elements"""
        # Plot the full path
        self.path_line, = self.ax.plot(self.path[:, 0], self.path[:, 1], 'b--',
                                       linewidth=1.5, alpha=0.6, label='Reference Path')

        # Initialize drawn path line (for user-drawn trajectory)
        self.drawn_line, = self.ax.plot([], [], 'c-', linewidth=2,
                                        label='Drawn Path (Drag to draw)')

        # Initialize trajectory line
        self.traj_line, = self.ax.plot([], [], 'r-', linewidth=2,
                                       label='Boat Trajectory')

        # Initialize boat polygon (triangle that can properly rotate)
        # Triangle vertices in local frame: [tip, rear_right, rear_left]
        boat_length = 1.5
        boat_width = 0.8
        self.boat_vertices_local = np.array([
            [boat_length/2, 0],           # tip (front)
            [-boat_length/2, boat_width/2],  # rear right
            [-boat_length/2, -boat_width/2]  # rear left
        ])
        self.boat_marker = Polygon(self.boat_vertices_local,
                                   closed=True,
                                   facecolor='red',
                                   edgecolor='darkred',
                                   linewidth=2,
                                   label='Boat')
        self.ax.add_patch(self.boat_marker)

        # Initialize lookahead line
        self.la_line, = self.ax.plot([], [], 'g-', linewidth=1.5,
                                    alpha=0.7, label='Lookahead Vector')

        # Initialize lookahead point marker
        self.la_marker, = self.ax.plot([], [], 'go', markersize=10,
                                       label='Lookahead Point', zorder=10)

        # NEW: Circle showing lookahead radius around boat
        self.lookahead_circle = Circle((0, 0), self.controller.lookahead_distance,
                                       fill=False, edgecolor='green',
                                       linestyle='--', linewidth=1.5,
                                       alpha=0.5, label='Lookahead Radius')
        self.ax.add_patch(self.lookahead_circle)

        # NEW: Circle at lookahead point
        self.la_point_circle = Circle((0, 0), 0.5,
                                      fill=True, facecolor='green',
                                      edgecolor='darkgreen',
                                      alpha=0.3, zorder=9)
        self.ax.add_patch(self.la_point_circle)

        # NEW: Trajectory of lookahead points (trace)
        self.la_trace_line, = self.ax.plot([], [], 'g:', linewidth=1,
                                          alpha=0.5, label='Lookahead Trace')

        # Initialize drift indicator (shows actual velocity direction vs heading)
        self.drift_line, = self.ax.plot([], [], 'm-', linewidth=2,
                                       alpha=0.7, label='Velocity Vector')

        # Speed text
        self.speed_text = self.ax.text(0.02, 0.98, '', transform=self.ax.transAxes,
                                       verticalalignment='top',
                                       bbox=dict(boxstyle='round', facecolor='wheat',
                                                alpha=0.8))

        # Instructions
        instructions = ('Controls:\n'
                       'D: Toggle DRAW mode (draw custom path by dragging)\n'
                       'Click in draw mode: Draw path\n'
                       'Click in normal mode: Set lookahead point\n'
                       'S: Save trajectory to txt file\n'
                       'SPACE: Toggle auto/manual mode\n'
                       'R: Reset simulation')

        self.ax.text(0.02, 0.02, instructions, transform=self.ax.transAxes,
                    verticalalignment='bottom',
                    bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))

        # Set up the plot
        self.ax.set_xlim(-20, 20)
        self.ax.set_ylim(-15, 15)
        self.ax.set_xlabel('X Position (m)')
        self.ax.set_ylabel('Y Position (m)')
        self.ax.set_title('Pure Pursuit Boat Simulation with Inertia\n'
                         'Press D to enter DRAW mode, S to save trajectory',
                         fontsize=12)
        self.ax.legend(loc='upper right', fontsize=8)
        self.ax.grid(True, alpha=0.3)
        self.ax.set_aspect('equal')

        # Event handlers
        self.fig.canvas.mpl_connect('button_press_event', self.on_click)
        self.fig.canvas.mpl_connect('button_release_event', self.on_release)
        self.fig.canvas.mpl_connect('motion_notify_event', self.on_motion)
        self.fig.canvas.mpl_connect('key_press_event', self.on_key_press)

    def on_click(self, event):
        """Handle mouse click to set lookahead point or start drawing"""
        if event.inaxes == self.ax:
            if self.draw_mode:
                # Start drawing a new path
                self.drawing = True
                self.drawn_path_x = [event.xdata]
                self.drawn_path_y = [event.ydata]
                self.drawn_line.set_data(self.drawn_path_x, self.drawn_path_y)
                self.fig.canvas.draw_idle()
            else:
                self.manual_lookahead = np.array([event.xdata, event.ydata])
                print(f"Manual lookahead point set to: ({event.xdata:.2f}, {event.ydata:.2f})")

    def on_release(self, event):
        """Handle mouse release to finish drawing and apply path"""
        if self.drawing:
            self.drawing = False
            if len(self.drawn_path_x) > 2:
                # Create path from drawn points
                new_path = np.column_stack([self.drawn_path_x, self.drawn_path_y])
                self.path = new_path
                self.path_line.set_data(self.path[:, 0], self.path[:, 1])
                print(f"New path created with {len(new_path)} points!")
                print("Reset the simulation (R) to start from the new path")
            else:
                print("Path too short! Need at least 3 points.")
                self.drawn_line.set_data([], [])
            self.fig.canvas.draw_idle()

    def on_motion(self, event):
        """Handle mouse motion while drawing"""
        if self.drawing and event.inaxes == self.ax:
            # Add point to drawn path
            self.drawn_path_x.append(event.xdata)
            self.drawn_path_y.append(event.ydata)
            self.drawn_line.set_data(self.drawn_path_x, self.drawn_path_y)
            self.fig.canvas.draw_idle()

    def on_key_press(self, event):
        """Handle key presses"""
        if event.key == 'd':
            self.draw_mode = not self.draw_mode
            mode_str = "DRAW" if self.draw_mode else "NORMAL"
            print(f"Switched to {mode_str} mode")
            # Update title to show current mode
            title = ('Pure Pursuit Boat Simulation - DRAW MODE\n'
                     'Drag mouse to draw a custom path!') if self.draw_mode else (
                     'Pure Pursuit Boat Simulation\n'
                     'Press D to enter DRAW mode, S to save trajectory')
            self.ax.set_title(title, fontsize=12)
            self.fig.canvas.draw_idle()
        elif event.key == ' ':
            self.manual_lookahead = None
            print("Switched to automatic lookahead mode")
        elif event.key == 'r':
            self.reset_simulation()
            print("Simulation reset")
        elif event.key == 's':
            # Save trajectory to txt file
            self.save_data()

    def save_data(self):
        """Save trajectory and path data to txt files"""
        # Create output directory if it doesn't exist
        output_dir = "output"
        os.makedirs(output_dir, exist_ok=True)

        # Save trajectory with lookahead points
        timestamp = __import__('datetime').datetime.now().strftime("%Y%m%d_%H%M%S")
        traj_file = os.path.join(output_dir, f"trajectory_{timestamp}.txt")
        save_trajectory_to_txt(traj_file, self.trajectory_x, self.trajectory_y,
                              self.speeds, self.lookahead_x, self.lookahead_y)

        # Save reference path
        path_file = os.path.join(output_dir, f"path_{timestamp}.txt")
        save_path_to_txt(path_file, self.path)

    def reset_simulation(self):
        """Reset the simulation to initial state"""
        # Calculate initial yaw from path direction
        start_idx = min(5, len(self.path) - 1)
        dx = self.path[start_idx, 0] - self.path[0, 0]
        dy = self.path[start_idx, 1] - self.path[0, 1]
        initial_yaw = np.arctan2(dy, dx)

        self.state = State(x=self.path[0, 0], y=self.path[0, 1], yaw=initial_yaw,
                          vx=0.0, vy=0.0, r=0.0)
        self.current_idx = find_closest_point(self.state, self.path)
        self.trajectory_x = [self.state.x]
        self.trajectory_y = [self.state.y]
        self.lookahead_x = []
        self.lookahead_y = []
        self.speeds = []
        self.manual_lookahead = None
        self.frame_idx = 0
        self.last_idx = 0
        self.completed_laps = 0
        self.traj_line.set_data([], [])
        self.la_trace_line.set_data([], [])

    def update(self, frame):
        """Animation update function"""
        if self.is_paused:
            return

        # Find lookahead point
        if self.manual_lookahead is not None:
            lookahead_point = self.manual_lookahead
        else:
            lookahead_point, self.current_idx = self.controller.find_lookahead_point(
                self.state, self.path, self.current_idx
            )

            # Check for lap completion (wrapped around on closed path)
            if self.current_idx < self.last_idx - 100:
                self.completed_laps += 1
                print(f"Lap {self.completed_laps} completed!")

            self.last_idx = self.current_idx

            # Stop after completing max laps
            if self.completed_laps >= self.max_laps:
                lookahead_point = None

        # Compute control (zero thrust/rudder if at end of path)
        if lookahead_point is not None:
            self.lookahead_x.append(lookahead_point[0])
            self.lookahead_y.append(lookahead_point[1])
            control = self.controller.compute_control(self.state, lookahead_point)
        else:
            # Coast with zero control
            control = Control(rudder=0.0, thrust=0.0)

        # Apply boat dynamics with inertia
        self.state = self.boat.step(self.state, control, self.dt)

        # Store trajectory
        self.trajectory_x.append(self.state.x)
        self.trajectory_y.append(self.state.y)

        # Calculate actual speed
        speed = np.sqrt(self.state.vx**2 + self.state.vy**2)
        self.speeds.append(speed)

        # Update trajectory
        self.traj_line.set_data(self.trajectory_x, self.trajectory_y)

        # Update boat polygon position and rotation
        cos_yaw = np.cos(self.state.yaw)
        sin_yaw = np.sin(self.state.yaw)
        rotation_matrix = np.array([[cos_yaw, -sin_yaw],
                                   [sin_yaw, cos_yaw]])
        # Rotate vertices and translate to position
        rotated_vertices = (rotation_matrix @ self.boat_vertices_local.T).T
        self.boat_marker.set_xy(rotated_vertices + [self.state.x, self.state.y])

        # Update lookahead line (only if we have a lookahead point)
        if lookahead_point is not None:
            self.la_line.set_data([self.state.x, lookahead_point[0]],
                                [self.state.y, lookahead_point[1]])
            self.la_marker.set_data([lookahead_point[0]], [lookahead_point[1]])

            # NEW: Update lookahead circle around boat
            self.lookahead_circle.center = (self.state.x, self.state.y)
            self.lookahead_circle.set_visible(True)

            # NEW: Update circle at lookahead point
            self.la_point_circle.center = (lookahead_point[0], lookahead_point[1])
            self.la_point_circle.set_visible(True)

            # NEW: Update lookahead trace
            self.la_trace_line.set_data(self.lookahead_x, self.lookahead_y)
        else:
            self.la_line.set_data([], [])
            self.la_marker.set_data([], [])
            self.lookahead_circle.set_visible(False)
            self.la_point_circle.set_visible(False)

        # Update drift line (shows actual velocity direction)
        vel_x = self.state.vx * np.cos(self.state.yaw) - self.state.vy * np.sin(self.state.yaw)
        vel_y = self.state.vx * np.sin(self.state.yaw) + self.state.vy * np.cos(self.state.yaw)
        scale = 0.5
        self.drift_line.set_data([self.state.x, self.state.x + vel_x * scale],
                                [self.state.y, self.state.y + vel_y * scale])

        # Update speed display
        mode = "MANUAL" if self.manual_lookahead is not None else "AUTO"
        info = (f'Mode: {mode}\n'
                f'Speed: {speed:.2f} m/s\n'
                f'Drift: {self.state.vy:.2f} m/s\n'
                f'Heading: {np.degrees(self.state.yaw) % 360:.1f}°\n'
                f'Lap: {self.completed_laps}/{self.max_laps}\n'
                f'Lookahead pts: {len(self.lookahead_x)}')
        self.speed_text.set_text(info)

        self.frame_idx += 1

        return (self.traj_line, self.boat_marker, self.la_line,
                self.la_marker, self.drift_line, self.speed_text,
                self.lookahead_circle, self.la_point_circle, self.la_trace_line)

    def run(self):
        """Run the interactive simulation"""
        print("Interactive Boat Simulation")
        print("Controls:")
        print("  - Click anywhere to set a manual lookahead point")
        print("  - Press SPACE to switch back to automatic mode")
        print("  - Press R to reset the simulation")
        print("  - Press S to save trajectory to txt file")
        print("\nClose the window to exit...")

        self.anim = animation.FuncAnimation(
            self.fig, self.update, frames=self.max_steps,
            interval=30, blit=False
        )

        plt.show()


def main():
    """Main function"""
    sim = InteractiveBoatSimulation()
    sim.run()


if __name__ == "__main__":
    main()
