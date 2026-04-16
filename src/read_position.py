#! /usr/bin/env python3
import sys
import os

sys.path.append(os.path.join(os.path.dirname(__file__), "../Kinova-kortex2_Gen3_G3L/api_python/examples"))
import utilities

from kortex_api.autogen.client_stubs.BaseClientRpc import BaseClient
from kortex_api.autogen.client_stubs.BaseCyclicClientRpc import BaseCyclicClient
from kortex_api.autogen.messages import Base_pb2

def read_position(base, base_cyclic):
    # Set servoing mode to take control
    base_servo_mode = Base_pb2.ServoingModeInformation()
    base_servo_mode.servoing_mode = Base_pb2.SINGLE_LEVEL_SERVOING
    base.SetServoingMode(base_servo_mode)

    feedback = base_cyclic.RefreshFeedback()

    print("\n--- Current End Effector Position ---")
    print(f"  X:       {feedback.base.tool_pose_x:.4f} m")
    print(f"  Y:       {feedback.base.tool_pose_y:.4f} m")
    print(f"  Z:       {feedback.base.tool_pose_z:.4f} m")
    print(f"  Theta X: {feedback.base.tool_pose_theta_x:.3f} deg")
    print(f"  Theta Y: {feedback.base.tool_pose_theta_y:.3f} deg")
    print(f"  Theta Z: {feedback.base.tool_pose_theta_z:.3f} deg")
    print("-------------------------------------\n")

def main():
    args = utilities.parseConnectionArguments()
    with utilities.DeviceConnection.createTcpConnection(args) as router:
        base = BaseClient(router)
        base_cyclic = BaseCyclicClient(router)
        read_position(base, base_cyclic)

if __name__ == "__main__":
    main()
