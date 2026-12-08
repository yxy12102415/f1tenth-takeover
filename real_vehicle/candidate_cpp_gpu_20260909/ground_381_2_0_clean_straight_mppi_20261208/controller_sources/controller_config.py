"""Identity reported by the two-car MPCC trial supervisor."""
import os

TRACKER = os.environ.get('FRENET_TRACKER', 'mppi')
if TRACKER not in ('mpcc', 'mppi'):
    raise ValueError('Select mpcc or mppi')

CONTROLLER_NAME = 'closed_loop_frenet_cpp_' + TRACKER
CONTROLLER_LABEL = 'two-car ' + TRACKER.upper()
COMMAND_CAP_MPS = 2.0
CONFIG = dict(
    type=TRACKER,
    selected_tracker=TRACKER,
    implementation='cpp',
    model='joint_dynamic_bicycle_with_low_speed_blend_and_actuator_lag',
    iteration_backend='acados_0.4.0_sqp_rti_hpipm',
    horizon=24,
    prediction_dt_s=.05,
    states=['x', 'y', 'yaw', 'vx', 'vy', 'yaw_rate', 'previous_acceleration',
            'previous_steering', 'command_speed', 'servo_estimate', 'virtual_progress_m'],
    controls=['command_acceleration', 'steering_angle', 'virtual_progress_speed_mps'],
    acceleration_min_mps2=-.8,
    acceleration_max_mps2=1.,
    longitudinal_control='joint_dynamic_mpcc',
    speed_command_max_mps=COMMAND_CAP_MPS,
    effective_command_cap_mps=COMMAND_CAP_MPS,
    minimum_drivable_speed_mps=.5,
    terminal_cut_is_latched=True,
    terminal_completion_requires_standstill=True,
)

if TRACKER == 'mppi':
    CONFIG.update(iteration_backend='cpu_path_integral_sampling',
                  states=['x', 'y', 'yaw', 'vx', 'vy', 'yaw_rate', 'command_speed',
                          'servo_estimate', 'previous_acceleration', 'previous_steering'],
                  controls=['command_acceleration', 'steering_angle'],
                  longitudinal_control='joint_dynamic_mppi', samples=96, iterations=2)
