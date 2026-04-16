#! /usr/bin/env python3
import sys
import os
import time
import threading
import logging
from kortex_api.autogen.client_stubs.BaseClientRpc import BaseClient
from kortex_api.autogen.client_stubs.BaseCyclicClientRpc import BaseCyclicClient
from kortex_api.autogen.messages import Base_pb2, BaseCyclic_pb2, Common_pb2

# ----------------------------------------------------------------
# Logging Setup — writes to both terminal and a log file
# ----------------------------------------------------------------
log_filename = f"robot_log_{time.strftime('%Y%m%d_%H%M%S')}.txt"
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s  %(message)s",
    handlers=[
        logging.FileHandler(log_filename),
        logging.StreamHandler(sys.stdout)
    ]
)
log = logging.getLogger()

# Redirect print to log so all output is captured
def print(*args, **kwargs):
    log.info(" ".join(str(a) for a in args))

# ----------------------------------------------------------------
# Core Controller Class (Do not modify unless advanced)
# ----------------------------------------------------------------
class RobotController:
    def __init__(self, router):
        self.base = BaseClient(router)
        self.base_cyclic = BaseCyclicClient(router)
        self.timeout = 20
        self.last_action_success = True

    def _check_for_end_or_abort(self, e):
        """Internal callback for action notifications"""
        def check(notification, e=e):
            event_name = Base_pb2.ActionEvent.Name(notification.action_event)
            print(f"  [ACTION EVENT] {event_name}")
            if notification.action_event == Base_pb2.ACTION_END:
                print("  Action completed successfully.")
                e.set()
            elif notification.action_event == Base_pb2.ACTION_ABORT:
                print("  Action was aborted!")
                self.last_action_success = False
                e.set()
        return check

    def move_cartesian(self, name, x, y, z, theta_x, theta_y, theta_z):
        """Moves the robot to an absolute Cartesian coordinate"""
        print(f"\nMoving to '{name}': x={x:.3f} y={y:.3f} z={z:.3f} | rx={theta_x} ry={theta_y} rz={theta_z}")

        action = Base_pb2.Action()
        action.name = name
        action.application_data = ""

        cartesian_pose = action.reach_pose.target_pose
        cartesian_pose.x       = x
        cartesian_pose.y       = y
        cartesian_pose.z       = z
        cartesian_pose.theta_x = theta_x
        cartesian_pose.theta_y = theta_y
        cartesian_pose.theta_z = theta_z

        e = threading.Event()
        notif = self.base.OnNotificationActionTopic(
            self._check_for_end_or_abort(e),
            Base_pb2.NotificationOptions()
        )

        self.base.ExecuteAction(action)
        finished = e.wait(self.timeout)
        self.base.Unsubscribe(notif)

        # Read back actual position and report error vs goal
        feedback = self.base_cyclic.RefreshFeedback()
        actual_x = feedback.base.tool_pose_x
        actual_y = feedback.base.tool_pose_y
        actual_z = feedback.base.tool_pose_z
        print(f"  Actual position:  x={actual_x:.4f}  y={actual_y:.4f}  z={actual_z:.4f}")
        print(f"  Error vs goal:    dx={abs(actual_x-x):.4f}  dy={abs(actual_y-y):.4f}  dz={abs(actual_z-z):.4f}")

        if not finished:
            print("  WARNING: Timeout waiting for action to complete.")

        return finished

    def control_gripper(self, position):
        """0.0 = Fully Open, 1.0 = Fully Closed"""
        print(f"\nSetting gripper position to {position:.2f} ({'open' if position == 0.0 else 'closed' if position == 1.0 else 'partial'})...")

        gripper_command = Base_pb2.GripperCommand()
        finger = gripper_command.gripper.finger.add()
        gripper_command.mode = Base_pb2.GRIPPER_POSITION
        finger.finger_identifier = 1
        finger.value = position
        self.base.SendGripperCommand(gripper_command)
        time.sleep(2)  # Allow gripper time to reach position

    def move_to_home(self):
        """Moves to the factory-defined Home position"""
        move_success = self.move_to_predefined_position("Home")

    def move_to_predefined_position(self, position_name):
        """Moves to a predefined position (e.g. Home, Packaging, Retract)"""
        print(f"\nMoving to predefined position: {position_name} ...")
        action_type = Base_pb2.RequestedActionType()
        action_type.action_type = Base_pb2.REACH_JOINT_ANGLES
        action_list = self.base.ReadAllActions(action_type)
        handle = None
        for action in action_list.action_list:
            if action.name == position_name:
                handle = action.handle

        if not handle:
            print(f"Error: Predefined action not found: {position_name}")
            return False

        e = threading.Event()
        notif = self.base.OnNotificationActionTopic(self._check_for_end_or_abort(e), Base_pb2.NotificationOptions())
        self.base.ExecuteActionFromReference(handle)
        finished = e.wait(self.timeout)
        self.base.Unsubscribe(notif)
        return finished

# ----------------------------------------------------------------
# Main Task Logic (Student Section)
# ----------------------------------------------------------------
def main():
    sys.path.append(os.path.join(os.path.dirname(__file__), "../Kinova-kortex2_Gen3_G3L/api_python/examples"))
    import utilities
    args = utilities.parseConnectionArguments()

    # --- DEFINE YOUR COORDINATES ---
    PICK_POS   = [-0.2649,  0.4352, -0.0753]  # measured at pick bin (actual part)
    PLACE_POS  = [ 0.2381,  0.4473, -0.0712]  # measured at place bin (+1cm up)
    PICK_ORIENT  = [3.582,   179.909,   1.637]   # orientation measured at pick location
    PLACE_ORIENT = [-175.715,  -0.305, 177.658]  # orientation measured at place location (+55 deg rotation on Z)
    BOX_CLEARANCE = 0.30                          # ~1 foot lift to clear the box walls

    with utilities.DeviceConnection.createTcpConnection(args) as router:
        robot = RobotController(router)

        # STEP 1: Initialization
        print("Initializing...")
        robot.move_to_home()
        robot.control_gripper(0.0)  # Open gripper

        # STEP 2: PICK SEQUENCE
        print("\n--- PICK SEQUENCE ---")
        # 1. Hover above pick box
        robot.move_cartesian("Pick Above",
            PICK_POS[0], PICK_POS[1], PICK_POS[2] + BOX_CLEARANCE,
            PICK_ORIENT[0], PICK_ORIENT[1], PICK_ORIENT[2])
        # 2. Descend into pick box to part
        robot.move_cartesian("Pick Approach",
            PICK_POS[0], PICK_POS[1], PICK_POS[2],
            PICK_ORIENT[0], PICK_ORIENT[1], PICK_ORIENT[2])
        # 3. Close gripper to grasp part
        robot.control_gripper(0.8)
        # 4. Lift straight up ~1 foot to clear the box walls
        robot.move_cartesian("Pick Lift",
            PICK_POS[0], PICK_POS[1], PICK_POS[2] + BOX_CLEARANCE,
            PICK_ORIENT[0], PICK_ORIENT[1], PICK_ORIENT[2])

        # STEP 3: PLACE SEQUENCE
        print("\n--- PLACE SEQUENCE ---")
        # 1. Move horizontally at clearance height to above place box
        robot.move_cartesian("Place Above",
            PLACE_POS[0], PLACE_POS[1], PLACE_POS[2] + BOX_CLEARANCE,
            PLACE_ORIENT[0], PLACE_ORIENT[1], PLACE_ORIENT[2])
        # 2. Descend into place box
        robot.move_cartesian("Place Approach",
            PLACE_POS[0], PLACE_POS[1], PLACE_POS[2],
            PLACE_ORIENT[0], PLACE_ORIENT[1], PLACE_ORIENT[2])
        # 3. Open gripper to release part
        robot.control_gripper(0.0)
        # 4. Lift straight up to clear the place box before moving away
        robot.move_cartesian("Place Lift",
            PLACE_POS[0], PLACE_POS[1], PLACE_POS[2] + BOX_CLEARANCE,
            PLACE_ORIENT[0], PLACE_ORIENT[1], PLACE_ORIENT[2])
        # 5. Return to safe position
        robot.move_to_predefined_position("Retract")

        print("\nTask execution sequence finished.")

if __name__ == "__main__":
    main()
