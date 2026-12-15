from dataclasses import dataclass
STEER_EFF_1116 = ((0.0, 0.0), (7.0, 6.4), (11.0, 9.1), (15.0, 10.7), (18.5, 12.6), (21.7, 13.0))
STEER_EFF_1117 = ((0.0, 0.0), (7.0, 7.4), (11.0, 10.8), (15.0, 13.07), (18.5, 14.44), (21.7, 18.05))

@dataclass
class CarParams:
    wheelbase: float = 0.35
    length: float = 0.48
    width: float = 0.35
    rear_overhang: float = 0.065
    steer_curve: tuple = ((21, -21.7), (36, -18.6), (51, -13.4), (66, -5.8), (76, -1.2), (80, 0.0), (86, 1.9), (96, 5.6), (111, 11.9), (126, 17.9), (141, 20.5))
    max_steer: float = 0.379
    steer_eff: tuple = ()
    understeer_k: float = 0.0
    steer_eff_left: float = 1.0
    a_lat_max_left: float = 0.0
    steer_rate: float = 4.0
    pwm_mid: int = 1540
    coast_decel: float = 0.73
    brake_release_speed: float = 0.5
    brake_pwm: int = 1470
    guard_base_speed: float = 0.7
    guard_latency: float = 0.2
    guard_brake_decel: float = 1.3
    policy_mode_caps: tuple = (0.7, 2.4, 4.0)
    v_fwd_full: float = 3.0
    v_rev_full: float = 1.5
    speed_tau: float = 0.35
    accel_max: float = 3.0
    a_lat_max: float = 2.6
    turn_mid: int = 80
    turn_span: int = 60
    lidar_x: float = 0.145
    lidar_z: float = 0.28
    lidar_hz: float = 12.0
    lidar_points: int = 1667
    lidar_min: float = 0.15
    lidar_max: float = 50.0
    lidar_sigma: float = 0.01
    self_box: tuple = (-0.8, 0.0, 0.45)
    camera_x: float = 0.335
    camera_z: float = 0.235
    camera_hfov: float = 1.227
    camera_vfov: float = 0.9739
    camera_pitch: float = -0.0349
    camera_yaw: float = 0.0218
    camera_roll: float = 0.0087
    camera_size: tuple = (640, 480)
    camera_K: tuple = (453.1, 451.0, 318.3, 232.8)
    camera_dist: tuple = (-0.3769, 0.1574, 0.0016, 0.0006, -0.0331)
    camera_hz: float = 30.0
    yolo_range: float = 5.0
    imu_hz: float = 100.0
    gyro_sigma: float = 0.002
    accel_sigma: float = 0.05
    encoder_hz: float = 50.0
    encoder_sigma: float = 0.01

@dataclass
class TrackParams:
    width: float = 1.5
    cone_spacing: float = 1.15
    cone_base_radius: float = 0.14
    cone_top_radius: float = 0.025
    cone_height: float = 0.7
    mean_radius: float = 6.0
    shape_noise: float = 0.25
    min_curvature_radius: float = 1.6

@dataclass
class RuleTrackParams(TrackParams):
    turn_radius: float = 2.0
    turn_angles: tuple = (45.0, 90.0, 135.0)
    main_straight_min: float = 6.0
    main_straight_max: float = 12.5
    bend_radius_min: float = 1.0
    bend_radius_max: float = 1.8
    cross_min: float = 1.5
    height_min: float = 3.5
    height_max: float = 6.0
    s_bends_min: int = 2
    s_bends_max: int = 2
    square_end_chance: float = 0.7
    end_radius: tuple | None = None
    right_angle_ratio: float = 0.7
    jog_min: float = 1.2
    jog_max: float = 3.0
    straight_min: float = 0.4
    straight_max: float = 1.2
    max_extent: float = 16.8
    max_short_side: float = 8.0
    narrow_width: float = 1.25
    narrow_start: float = 0.35
    narrow_fraction: float = 0.0
    n_boards: int = 5
    board_length: float = 0.8
    board_height: float = 0.5

@dataclass
class LegacyCarParams(CarParams):
    policy_mode_caps: tuple = (0.7, 1.2, 2.5)
    a_lat_max: float = 7.85
    self_box: tuple = None

@dataclass
class GripF3CarParams(CarParams):
    pass

def competition_car_params(profile):
    if profile == 'legacy':
        return LegacyCarParams()
    if profile == 'gripF3':
        return GripF3CarParams()
    raise ValueError('unknown_competition_vehicle_profile')

@dataclass(frozen=True)
class ExecutionLimits:
    pwm_hard_max: int = 1620
    pwm_fast_max: int = 1680
    request_lease_s: float = 0.3
    sensor_ttl_s: float = 0.3
    stopped_speed_mps: float = 0.02
    stopped_duration_s: float = 0.5
    max_step_s: float = 0.2

@dataclass(frozen=True)
class AebParams:
    side_margin_m: float = 0.04
    front_half_angle_rad: float = 1.05
    stale_s: float = 1.0
    straight_steer_rad: float = 0.02
    max_lookahead_m: float = 4.0
    sweep_step_m: float = 0.02
    escape_window_rad: float = 0.15
    escape_step_rad: float = 0.01
    guard_stop_m: float = 0.25
    steer_rate_radps: float = 1.2
    steers: int = 15
    link_m: float = 0.9
    link_cell_m: float = 0.1
    lateral_accel_mps2: float = 2.5
    latency_s: float = 0.4
    stop_min_m: float = 0.15
    resume_speed_mps: float = 0.7
    margin_m: float = 0.3
    aeb_sweep_step_m: float = 0.05
    speed_error_mps: float = 0.4
    hold_speed_error_mps: float = 0.6
    path_speed_floor_mps: float = 0.3
PWM_HARD_MAX = ExecutionLimits().pwm_hard_max
PWM_FAST_MAX = ExecutionLimits().pwm_fast_max

@dataclass
class SpeedLoopConfig:
    pwm_mid: int = CarParams().pwm_mid
    pwm_floor: int = 1590
    pwm_breakaway: int = 1594
    pwm_max: int = PWM_HARD_MAX
    kp: float = 8.0
    ki: float = 75.0
    down_rate: float = 200.0
    up_rate: float = 20.0
    up_rate_moving: float = 0.0
    floor_bump_up: int = 6
    collapse_frac: float = 0.5
    hold_frac: float = 0.8
    overspeed_margin: float = 0.2
    floor_below_break: int = 4
    move_frames: int = 2
    floor_relax: float = 2.0
    start_margin: int = 20
    launch_from: int = CarParams().pwm_mid
    retry_hold: float = 0.8
    retry_gap: float = 0.3
    retry_step: int = 4
    launch_max: int = 1610
    down_ff: bool = False
    up_ff: bool = False
    down_band: float = 0.1
    ff_tau: float = 0.5
    kp_down: float = 80.0
    ff_pwm: tuple = (1560, 1580, 1590, 1600, 1610, 1620, 1630, 1640, 1650, 1660, 1670, 1680)
    ff_speed: tuple = (0.0, 0.54, 0.54, 0.55, 0.63, 1.11, 1.47, 1.93, 2.3, 2.79, 3.07, 3.83)
    stall_speed: float = 0.05
    target_rate: float = 0.0
    i_limit: float = 80.0

    def __post_init__(self):
        if not self.pwm_mid < self.pwm_floor <= self.pwm_breakaway <= self.pwm_max:
            raise ValueError(f'要满足 pwm_mid < pwm_floor <= pwm_breakaway <= pwm_max,给的是 {self.pwm_mid}/{self.pwm_floor}/{self.pwm_breakaway}/{self.pwm_max}')
        if self.pwm_max > PWM_FAST_MAX:
            raise ValueError(f'pwm_max 不能超过硬上限 {PWM_FAST_MAX}')
        if not 10.0 <= self.up_rate <= 70.0:
            raise ValueError(f'up_rate {self.up_rate} 超出可用区间 [10, 70] PWM/s:太慢电调不起转,太快等于跳变')
        if self.up_rate_moving and self.up_rate_moving < self.up_rate:
            raise ValueError(f'up_rate_moving {self.up_rate_moving} 要么 0(同 up_rate),要么不低于 up_rate {self.up_rate}')
        if not 0.0 < self.collapse_frac < 1.0:
            raise ValueError('要满足 0 < collapse_frac < 1')
        if self.target_rate < 0:
            raise ValueError('target_rate 不能是负的')
        if not self.launch_from < self.launch_max <= self.pwm_max:
            raise ValueError(f'要满足 launch_from < launch_max <= pwm_max,给的是 {self.launch_from}/{self.launch_max}')
        if not self.pwm_mid <= self.launch_from < self.pwm_breakaway:
            raise ValueError(f'launch_from 要在 [pwm_mid, pwm_breakaway) 里,给的是 {self.launch_from}:跳过破静点就是突加油门')
