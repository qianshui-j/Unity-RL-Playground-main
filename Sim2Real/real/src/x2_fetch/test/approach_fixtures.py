"""Synthetic values for isolated tests only; never robot calibration."""
import math


def profile_data():
    return dict(version=1,verified=True,evidence='SYNTHETIC TEST ONLY',
        odom_noise=.002,vision_noise=.004,position_tolerance=.012,
        max_measured_speed=.12,yaw_tolerance=.08,cross_track_tolerance=.04,
        feedback_max_age=.3,vision_max_age=.4,grid_max_age=.3,command_lease=.12,input_timeout_ms=60,
        startup_timeout=.5,stop_hold=.1,priority=40,
        footprint=dict(front=.25,rear=.2,half_width=.2),
        grid=dict(type='occupancy',frame='map',topic='/test/approach_grid',
                  coverage_verified=True,free_min=0.,free_max=0.),
        odom_topic='/aima/mc/leg_odometry',odom_frame='leg_odom',
        directions=[dict(angle_min=-math.pi/2,angle_max=math.pi/2,speed=.1,
                         min_distance=.05,stop_distance=.01,stop_duration=.05)])
