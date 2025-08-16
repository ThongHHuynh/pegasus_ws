#!/usr/bin/env python3
# encoding: utf-8
import numpy as np
import time
import rospy
import sys
from std_msgs.msg import Float64
from std_msgs.msg import Bool
import signal

from pug_input_interfacing.InputInterface import InputInterface
from pug_control.Controller import Controller
from pug_control.State import State, BehaviorState
from pug_control.Kinematics import four_legs_inverse_kinematics
from pug_control.Config import Configuration
from pug_control.msg import TaskSpace, JointSpace

args = rospy.myargv(argv=sys.argv)
if len(args) != 4: #arguments have not been provided, go to defaults (not sim, is physical)
    is_sim = 0
    is_physical = 1
    use_imu = 1
else:
    is_sim = int(args[1])
    is_physical = int(args[2])
    use_imu = int(args[3])


class PugDriver:
    def __init__(self, is_sim, is_physical, use_imu):
        self.message_rate = 50
        self.rate = rospy.Rate(self.message_rate)
        
        self.is_sim = is_sim
        self.is_physical = is_physical
        self.use_imu = use_imu

        self.joint_command_sub = rospy.Subscriber("/joint_space_cmd", JointSpace, self.run_joint_space_command)
        self.task_command_sub = rospy.Subscriber("/task_space_cmd", TaskSpace, self.run_task_space_command)
        self.estop_status_sub = rospy.Subscriber("/emergency_stop_status", Bool, self.update_emergency_stop_status)
        self.external_commands_enabled = 0

        if self.is_sim:
            command_topics = ['/FR_hip/command',
                                       '/FR_thigh/command',
                                       '/FR_calf/command',

                                       '/FL_hip/command',
                                       '/FL_thigh/command',
                                       '/FL_calf/command',
                                       
                                       '/RR_hip/command',
                                       '/RR_thigh/command',
                                       '/RR_calf/command',
                                       
                                       '/RL_hip/command',
                                       '/RL_thigh/command',
                                       '/RL_calf/command']
            self.sim_publisher_array = []
            for i in range(len(command_topics)):
                self.sim_publisher_array.append(rospy.Publisher('/pug' + command_topics[i], Float64, queue_size=10))
        
        #Pull all the config, control, interface
        self.config = Configuration()
        self.controller = Controller(self.config, four_legs_inverse_kinematics)
        self.input_interface = InputInterface(self.config)
        self.state = State()

        rospy.loginfo("Summary of current gait parameters:")
        rospy.loginfo("overlap time: %.2f", self.config.overlap_time)
        rospy.loginfo("swing time: %.2f", self.config.swing_time)
        rospy.loginfo("z clearance: %.2f", self.config.z_clearance)
        rospy.loginfo("back leg x shift: %.2f", self.config.rear_leg_x_shift)
        rospy.loginfo("front leg x shift: %.2f", self.config.front_leg_x_shift)

    def run(self):
        while not rospy.is_shutdown():
            rospy.loginfo('Manual control active')
            #PULL COMMAND, original command is in Command, update in input_interface
            command = self.input_interface.get_command(self.state, self.message_rate)
            #set initial state
            self.state.behavior_state = BehaviorState.REST
            #pass command and state to run method, will update position in state
            self.controller.run(self.state, command)
            self.controller.publish_joint_space_command(self.state.joint_angles)
            self.controller.publish_task_space_command(self.state.rotated_foot_locations)
            if self.is_sim:
                self.publish_joints_to_sim(self.state.joint_angles)
            while self.state.currently_estopped == 0:
                time.start = rospy.Time.now()
                #update command
                command = self.input_interface.get_command(self.state, self.message_rate)
                if command.joystick_control_event == 1:
                    if self.state.currently_estopped == 0:
                        self.external_commands_enabled = 1
                        break
                    else:
                        rospy.logerr('Received request to control, but ESTOP button is pressed')
                #READ EULER ORIENTATION, if not use physical imu, default to 0
                self.state.euler_orientation = (self.imu.read_orientation() if self.use_imu else np.array([0,0,0]))
                [yaw, pitch, roll] = self.state.euler_orientation

                #call the RUN method to update joint angles
                self.controller.run(self.state, command)
                if self.state.behavior_state == BehaviorState.TROT or self.state.behavior_state == BehaviorState.REST:
                    self.controller.publish_joint_space_command(self.state.joint_angles)
                    self.controller.publish_task_space_command(self.state.rotated_foot_locations)
                    if self.is_sim:
                        self.publish_joints_to_sim(self.state.joint_angles)
                    time.end = rospy.Time.now()
                else:
                    if self.is_sim:
                        self.publish_joints_to_sim(self.state.joint_angles)
                self.rate.sleep()

            if self.state.currently_estopped == 0:
                rospy.loginfo("Manual Control deactivated. Now accepting external commands")
                command = self.input_interface.get_command(self.state,self.message_rate)
                self.state.behavior_state = BehaviorState.REST
                self.controller.run(self.state, command)
                self.controller.publish_joint_space_command(self.state.joint_angles)
                self.controller.publish_task_space_command(self.state.rotated_foot_locations)
                if self.is_sim:
                        self.publish_joints_to_sim(self.state.joint_angles)
                while self.state.currently_estopped == 0:
                    command = self.input_interface.get_command(self.state, self.message_rate)
                    if command.joystick_control_event == 1:
                        self.external_commands_enabled = 0
                        break
                    self.rate.sleep()
    def update_emergency_stop_status(self, msg):
        if msg.data == 1:
            self.state.currently_estopped = 1
        if msg.data == 0:
            self.state.currently_estopped = 0
        return

    def run_task_space_command(self, msg):
        if self.external_commands_enabled == 1 and self.currently_estopped == 0:
            foot_locations = np.zeros((3,4))
            j = 0
            for i in 3:
                foot_locations[i] = [msg.FR_foot[j], msg.FL_foot[j], msg.RR_foot[j], msg.RL_foot[j]]
                j = j+1
            print(foot_locations)
            joint_angles = self.controller.inverse_kinematics(foot_locations, self.config)
            if self.is_sim:
                self.publish_joints_to_sim(self, joint_angles)
        elif self.external_commands_enabled == 0:
            rospy.logerr("ERROR: Robot not accepting commands. Please deactivate manual control before sending control commands")
        elif self.currently_estopped == 1:
            rospy.logerr("ERROR: Robot currently estopped. Please release before trying to send commands")

    def run_joint_space_command(self, msg):
        if self.external_commands_enabled == 1 and self.currently_estopped == 0:
            joint_angles = np.zeros((3,4))
            j = 0
            for i in 3:
                joint_angles[i] = [msg.FR_foot[j], msg.FL_foot[j], msg.RR_foot[j], msg.RL_foot[j]]
                j = j+1
            print(joint_angles)

            if self.is_sim:
                self.publish_joints_to_sim(self, joint_angles)
            
        elif self.external_commands_enabled == 0:
            rospy.logerr("ERROR: Robot not accepting commands. Please deactivate manual control before sending control commands")
        elif self.currently_estopped == 1:
            rospy.logerr("ERROR: Robot currently estopped. Please release before trying to send commands")

    def publish_joints_to_sim(self, joint_angles):
        rows, cols = joint_angles.shape
        i=0
        for col in range(cols):
            for row in range(rows):
                self.sim_publisher_array[i].publish(joint_angles[row,col])
                i = i + 1

def signal_handler(sig, frame):
    sys.exit(0)

def main():
    """Main program
    """
    rospy.init_node("pug_driver") 
    signal.signal(signal.SIGINT, signal_handler)
    pug = PugDriver(is_sim, is_physical, use_imu)
    pug.run()
    
main()

