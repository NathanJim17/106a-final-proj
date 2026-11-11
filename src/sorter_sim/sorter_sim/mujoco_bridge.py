# Bridge is a ROS Node that translates between ROS and MuJoCo

# MuJoCo arrays                        ROS messages
# data.qpos (joint angles)  ──read──▶  /joint_states topic   
# data.ctrl (motor targets) ◀─write──  arm/gripper commands 

"""MuJoCo <-> ROS 2 bridge: runs the simulation and publishes the arm's joint states."""
import os
import threading
import time 

import mujoco
import mujoco.viewer 
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# UR Joint Names
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Starting Pose (Radians): Arm up and bent w/ gripper pointing down (1.5708 = pi/2)
HOME = [-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
DEFAULT_SCENE = os.path.expanduser(
    "~/ros2_ws/src/sorter_sim/models/universal_robots_ur5e/sorter_scene.xml")

class MujocoBridge(Node):
    def __init__(self):
        super().__init__("mujoco_bridge")
        scene = self.declare_parameter("scene", DEFAULT_SCENE).value # Create ROS param for the scene
        self.model = mujoco.MjModel.from_xml_path(scene)
        self.data = mujoco.MjData(self.model) # Create MuJoCo data structure, stores changing state of world (joint angles, velocities, etc.)

        # Lock to protect MuJoCo data from concurrent access from physics loop and ROS callbacks
        self.lock = threading.Lock() # One thread steps physics (write to self.data), while ROS callbacks read from it

        # Where each joint's angle lives in data.qpos, and which motor drives it
        # data.qpos: joint angles
        # data.qvel: joint velocities
        # data.ctrl: command currently sent to each motor
        # data.time simulated time, in seconds

        # Where each joint's angle lives and which motor drives it
        self.qpos_idx = [self.model.joint(j).qposadr[0] for j in JOINTS]
        self.act_idx = [self.model.actuator(j.replace("_joint", "")).id for j in JOINTS]

        # Start at the home pose and tell motors to hold it
        self.data.qpos[self.qpos_idx] = HOME
        self.data.ctrl[self.act_idx] = HOME
        mujoco.mj_forward(self.model, self.data) # Forward pass to initialize the simulation state

        # Publish the joint states to ROS
        self.joint_publisher = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(0.01, self.publish_joint_states)
        self.get_logger().info(f"Loaded {scene}")

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS 
        with self.lock:
            msg.position = [float(self.data.qpos[i]) for i in self.qpos_idx]
        self.joint_publisher.publish(msg)
            
    def run(self):
        """Step the physics in real time and run it in the viewer."""
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            while viewer.is_running() and rclpy.ok():
                start = time.time()
                with self.lock:
                    mujoco.mj_step(self.model, self.data) # Advance the simulation by one timestep
                viewer.sync()
                elapsed = time.time() - start
                time.sleep(max(0.0, self.model.opt.timestep - elapsed))

def main():
    rclpy.init()
    node = MujocoBridge()
    # ROS callbacks (the publish timer) run in a background thread;
    # the main thread runs the simulation and viewer.
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start() # Run ROS callbacks in a background thread
    try:
        node.run() 
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()