from robolink import *    
from robodk import *      

RDK = Robolink()                                                                                           #####AUTHOR-SHATAYU MEHTA#############

robot = RDK.ItemUserPick('Select a robot', ITEM_TYPE_ROBOT)
if not robot.Valid():
    raise Exception('No robot selected or available')
RUN_ON_ROBOT = False

if RDK.RunMode() != RUNMODE_SIMULATE:
    RUN_ON_ROBOT = False
if RUN_ON_ROBOT:
    success = robot.Connect() 
    status, status_msg = robot.ConnectedState()
    if status != ROBOTCOM_READY:
        print(status_msg)
        raise Exception("Failed to connect: " + status_msg)
   
    RDK.setRunMode(RUNMODE_RUN_ROBOT)

joints_ref = robot.Joints()
target_ref = robot.Pose()
pos_ref = target_ref.Pos()

robot.setPoseFrame(robot.PoseFrame())
robot.setPoseTool(robot.PoseTool())

robot.setSpeed(255, speed_joints=255,accel_linear=255,accel_joints=255)
#robot.setAcceleration(255)

#robot.RunCodeCustom('',INSTRUCTION_CALL_PROGRAM)

Home = [0, -90, 0, -90, 0, 0]
SAFE = xyzrpw_2_pose([-207.730, -263.364, 159.725, 180, 0, -178])
SAFE2 = [15.403275, -79.944861, 87.920000, -97.975140, -90.000000, -72.596725]
IntermidiateForToped = [7.679024, -84.854637, 103.839613, -18.984976, 7.679024, 180.000000]
SecondIntermidiate= [7.679000, -84.854600, 103.839600, -18.985000, 7.679000, 0.000000]
BeforeScrewing = [-25.250381, -111.398408, 95.014913, -73.577274, -89.736369, -115.292934]
# Define tray slots (with corrected comma placements)
tray_contents = [
    (-492, -459.800, 2.9, 180, 0, 90),  # Endcap
    (-406.45, -459.78, 7.580, 180, 0, 90),  # Battery    
    (-327.103, -459.405, 35.738, 179.827, 0.209, 90.121),  # Head    
    (-250.838, -457.051, 25.689, 180, 0, 90),  # Pedestal
    (-330.52, -458.58, 62.49,180, 0,90) 
]

# Define Robot Chuck Position (Ensure it has valid values)
robot_chuck = xyzrpw_2_pose([-331.731, 33.001, 50, -179.74, -0.075, 179.988])

# Open Gripper Before Start
robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)
# robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)

# Function Definitions
def goto_and_pickup_tray(tray_slot_index, pickup_height, clear_height):

    (x, y, z, rx, ry, rz) = tray_contents[tray_slot_index]
    
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)

    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz]) 
    pick_pos = xyzrpw_2_pose([x, y, pickup_height, rx, ry, rz])

 
    robot.MoveL(clear_pos)  # Move above the slot
    robot.MoveL(pick_pos)  # Move down to pick up
    robot.RunCodeCustom('rq_close_and_wait()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    robot.MoveL(clear_pos)  # Move back up
    

def goto_and_release_tray(tray_slot_index, release_height, clear_height):

    (x, y, z, rx, ry, rz) = tray_contents[tray_slot_index]
    
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)

    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz]) 
    release_pos = xyzrpw_2_pose([x, y, release_height, rx, ry, rz])



    robot.MoveL(clear_pos)
    robot.MoveL(release_pos)
    robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    robot.MoveL(clear_pos)

def goto_and_pickup_clamp(pickup_height, clear_height):

    (x, y, z, rx, ry, rz) = [-332.38, 35.31, 50, 179.98, -0.01, 179.99]  # Use defined chuck position
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)
    pick_pos = xyzrpw_2_pose([x, y, pickup_height, rx, ry, rz])
    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz])


    robot.MoveJ(clear_pos)
    robot.MoveL(pick_pos)
    robot.RunCodeCustom('rq_close_and_wait()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    robot.MoveL(clear_pos)

def goto_and_pickup_pedestal(pickup_height, clear_height):

    (x, y, z, rx, ry, rz) = [-254.12, -458.1, 59.068, 179.851, 0.233, 90.108]  # Use defined pedestal with diff config position
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)
    pick_pos = xyzrpw_2_pose([x, y, pickup_height, rx, ry, rz])
    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz])


    robot.MoveJ(SAFE2)
    robot.MoveJ(clear_pos)
    robot.MoveL(pick_pos)
    robot.RunCodeCustom('rq_close_and_wait()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    robot.MoveL(clear_pos)

def goto_and_release_pedestal(release_height, clear_height):
 
    (x, y, z, rx, ry, rz) = [-251.34, -462.23, 42.068, 90, 0, 0]  # Use defined pedestal with diff config position
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)
    release_pos = xyzrpw_2_pose([x, y, release_height, rx, ry, rz])
    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz])

   
    robot.MoveJ(IntermidiateForToped)
    robot.MoveJ(SecondIntermidiate)
    robot.MoveL(clear_pos)
    robot.MoveL(release_pos)
    robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    robot.MoveL(clear_pos)
    

def goto_and_release_clamp(release_height, clear_height):
    
    (x, y, z, rx, ry, rz) = [-332.38, 35.31, 50, 179.98, -0.01, 179.99]
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)
    release_pos = xyzrpw_2_pose([x, y, release_height, rx, ry, rz])
    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz])


 
    robot.MoveL(clear_pos)
    robot.MoveL(release_pos)
    robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    robot.MoveL(clear_pos)
def goto_and_stay_clamp(release_height, clear_height):
 
    (x, y, z, rx, ry, rz) = [-332.38, 35.31, 50, 179.98, -0.01, 179.99]
    robot.RunCodeCustom('rq_set_force(150)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)
    release_pos = xyzrpw_2_pose([x, y, release_height, rx, ry, rz])
    clear_pos = xyzrpw_2_pose([x, y, clear_height, rx, ry, rz])


 
    robot.MoveL(clear_pos)
    robot.MoveL(release_pos)
    
def thread_endcap(step_increment, rotations):
 
    # Initial position above the endcap
    position = (x, y, z, rx, ry, rz) = [-332.38, 35.31, 185.834, 179.98, -0.01, 179.99]
    endcap_clamp = [-332.38, 35.31, 185.834, 179.98, -0.01, 179.99]
    robot.RunCodeCustom('rq_set_force(175)', INSTRUCTION_CALL_PROGRAM)
    robot.RunCodeCustom('rq_set_speed(200)', INSTRUCTION_CALL_PROGRAM)
#    # Initial robot setup
#     robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)
#     robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
#     robot.MoveJ(xyzrpw_2_pose(endcap_clamp))
#     robot.RunCodeCustom('rq_close_and_wait()', INSTRUCTION_CALL_PROGRAM)
#     robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    # Extract initial position values
    x, y, z, rx, ry, rz = position  

    # Get current joint positions
    current_joints = robot.Joints()
    joint_list = current_joints.list()
    initial_joints = joint_list.copy()  # Store initial joint values to preserve config
    joint_list = initial_joints.copy()  # Reset to initial config
    joint_list[5] -= 35
    robot.MoveJ(joint_list)
    # Calculate total number of +180° rotations
    rotations_actual = int(rotations * 2)  # e.g., 3.5 * 2 = 7 (integer) for 7 +180° rotations
    print(f"rotations_actual = {rotations_actual}")
    # robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)
    # robot.RunCodeCustom('sleep(2)', INSTRUCTION_INSERT_CODE)
    # Main loop for 7 +180° rotations, each followed by -180°
    for i in range(rotations_actual):
        if i == 0:
            z -= step_increment  # Move down only on the first rotation                                                 ##### AUTHOR - LINCOLN MEISTER ##########

        robot.setSpeedJoints(150)
        robot.setAccelerationJoints(150)
        
        # +180° rotation with z movement
        robot.RunCodeCustom('rq_close()', INSTRUCTION_CALL_PROGRAM)
        robot.RunCodeCustom('sleep(2)',INSTRUCTION_CALL_PROGRAM)
        

        new_position = [x, y, z, rx, ry, rz]
        robot.MoveJ(xyzrpw_2_pose(new_position))
        joint_list = initial_joints.copy()  # Reset to initial config
        joint_list[5] += 270  # Clockwise rotation (toggle up)

        print(f"Step {i}: +180°, z={z}, joint[5]={joint_list[5]}, config={joint_list[:5]}")
        
        robot.MoveJ(joint_list)  # Apply +180° rotation with original config
        robot.RunCodeCustom('rq_open()', INSTRUCTION_CALL_PROGRAM)

        # -180° rotation (no z change), preserve configuration
        joint_list = robot.Joints().list()  # Get current joints after +180° move
        joint_list[5] -= 270  # Counterclockwise rotation (toggle back)

        print(f"Step {i}: -180°, z={z}, joint[5]={joint_list[5]}, config={joint_list[:5]}")
        robot.MoveJ(joint_list)  # Apply -180° rotation, no Cartesian move
        robot.RunCodeCustom('rq_close()', INSTRUCTION_CALL_PROGRAM)

    
    robot.setSpeedJoints(200)
    robot.setAccelerationJoints(200)

def tighten_torque(torqueLimit, startAngle, endAngle, jointAccel, jointSpeed, num_checkTorque, gripperForce, gripperSpeed, gripperOpen):
    pass  # Added to prevent IndentationError

# **Main Execution**
if __name__ == "__main__":
    robot.setSpeed(255, speed_joints=255,accel_linear=255,accel_joints=255)
    robot.MoveJ(SAFE2)

    # # **Placing Endcap in Pedestal**

    goto_and_pickup_tray(0, pickup_height=2.9, clear_height=100)
    goto_and_release_pedestal(release_height=56, clear_height=291.172)
    

    robot.MoveJ(SAFE2)#FLAG
    
    
    # # # Placing Abttery in Head
    # goto_and_pickup_tray(1, pickup_height= 35.78, clear_height= 125) 
    # goto_and_release_tray(2,release_height= 150, clear_height= 180)  #change release height

    # **Placing Head in clamp**
    goto_and_pickup_tray(2, pickup_height=35.78, clear_height=160.080)
    goto_and_release_clamp(release_height=134.848, clear_height=180)   
    
    robot.RunCodeCustom('clamp()', INSTRUCTION_INSERT_CODE) 



    # # # **Moving Battery to Clamp**
    goto_and_pickup_tray(1, pickup_height=7.58, clear_height=107.580)
    goto_and_release_clamp(release_height=194.220, clear_height=250)

    # # **Placing Endcap in clamp**
    goto_and_pickup_pedestal(pickup_height=55.068, clear_height=154.068)
    goto_and_stay_clamp(release_height=192.034, clear_height=250)
    

    
    thread_endcap(step_increment=0.08, rotations = 2.5)
    robot.RunCodeCustom('tighten_torque(2, 0, 1.57, 2, 2, 1, 100, 100, 50)', INSTRUCTION_INSERT_CODE)
    robot.setSpeed(255, speed_joints=255,accel_linear=255,accel_joints=255)

    ## Picking up the flashlight
    robot.RunCodeCustom('unclamp()', INSTRUCTION_INSERT_CODE)
    goto_and_pickup_clamp(pickup_height = 150, clear_height = 200)
    goto_and_release_tray(4, release_height = 55, clear_height = 160)

    
    robot.MoveJ(Home)
