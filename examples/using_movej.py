from ur_commander import JointPositions, TaskPose, URRobot

robot = URRobot("192.168.1.102")
jp = JointPositions(
    [
        2.1064114570617676,
        -1.066190556888916,
        2.060827080403463,
        -2.562310358087057,
        -1.5688188711749476,
        -1.3406809012042444,
    ]
)
robot.movej(jp, blocking=True)


tp = TaskPose(
    [
        -0.37654037401189205,
        -0.3783674466173708,
        0.10577050940737574,
        -2.53070436441243,
        1.8561872415722227,
        0.0025435066906569844,
    ]
)
robot.movej(tp, blocking=True)
