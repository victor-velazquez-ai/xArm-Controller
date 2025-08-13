from wrappUp_library import XArmController
from gui2 import ArmGUI

if __name__ == "__main__":
    # Configuration
    ROBOT_IP = "192.168.1.240"  # Replace with your robot's IP
    USE_SIMULATION = True       # Set to False to connect to real robot

    # Initialize the controller
    ctrl = XArmController(ip=ROBOT_IP, simulate=USE_SIMULATION)

    # Launch GUI
    gui = ArmGUI(ctrl)

    gui.run()