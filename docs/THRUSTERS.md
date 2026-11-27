# Six-thruster integration: ROS 2 → serial → STM32 → PWM → ESC → thruster

**v4.0 — XYZ Octagon: eight thrusters**, 4 vectored horizontal (45°, surge / sway / yaw)
and 4 vertical (heave / roll / pitch), positions from the CAD (`config/thrusters.yaml`),
6-DOF allocation with two saturation groups, roll and pitch hold, 8 hub outputs (TIM1 CH1–4
PA8–PA11, TIM3 CH1–4 PA6 PA7 PB0 PB1). The thrust curve is still a T200 placeholder:
measure the Octagon's thrusters. The procedures below apply unchanged.


```
autonomy_planner ──/cmd_vel, /cmd_depth──▶ autonomy_controller ──/cmd_vel_ramped──▶ thruster_manager
   (mission + collision-checked motion)      (ramps, depth loop, e-stop)            (velocity control, allocation,
                                                                                     saturation, slew, timeout)
thruster_manager ──/thrusters/pulses (6 × µs)──▶ stm32_bridge ══USB-CDC frames══▶ STM32 hub ──6 × PWM──▶ ESC ──▶ thruster
                                                (arming service, link, e-stop)   (arming, failsafe, slew,
                                                                                  kill switch, leak)
```

In simulation the Gazebo vehicle is moved by its velocity plugin from
`/cmd_vel_ramped`; `mode:=thrusters` (auv_bringup) runs the manager + bridge + a
firmware model on the same commands so the chain is exercised end to end.

## Layout and allocation (`auv_hardware/thruster_allocation.py`, `config/thrusters.yaml`)

Default (edit to your vehicle): four horizontal thrusters at the corners, 45°
vectored, plus two vertical thrusters on the centre line, front and rear.

| Thruster | position [m] (x fwd, y left, z up) | positive thrust direction |
|---|---|---|
| h_front_left | (0.20, 0.14, 0) | (0.707, −0.707, 0) |
| h_front_right | (0.20, −0.14, 0) | (0.707, 0.707, 0) |
| h_rear_left | (−0.20, 0.14, 0) | (0.707, 0.707, 0) |
| h_rear_right | (−0.20, −0.14, 0) | (0.707, −0.707, 0) |
| v_front | (0.18, 0, 0.02) | (0, 0, 1) |
| v_rear | (−0.18, 0, 0.02) | (0, 0, 1) |

Each thruster contributes the unit wrench [dᵢ, rᵢ × dᵢ]. The controlled degrees of
freedom are **surge, sway, heave, pitch, yaw** (rank 5, checked at start-up; roll
is passive — keep the centre of buoyancy ≥ 2 cm above the centre of gravity). The
thrusts are the minimum-norm solution t = B_c⁺ w. Saturation: thrusters that act
on disjoint DOF sets form groups (horizontal / vertical); a group that exceeds its
limits is scaled down uniformly, which keeps the wrench **direction** (no sway
appears when surge saturates) and never steals heave authority for surge. Other
layouts (e.g. 2 surge + 2 sway + 2 vertical) only need a new YAML entry; if the
layout cannot produce a requested DOF the node refuses to start.

## Velocity control (`velocity_control.py`)

Per axis: drag feed-forward D_lin·v + D_quad·v|v| plus PI on the measured body
velocity (odometry twist; yaw rate from the gyro), anti-windup clamp, reset on
disarm/e-stop. Pitch is held level by a PD on the IMU attitude. The depth loop is
in `autonomy_controller` (it outputs a heave velocity), so depth works the same in
simulation and on the vehicle.

## Thrust → pulse

Thrust curve table (default: Blue Robotics T200 at 16 V, approximate), ESC dead
band 1475–1525 µs, exact neutral for |thrust| < 0.05 N, clamp 1100–1900 µs, and a
per-thruster `reversed` flag for reversed propellers/wiring.

## Safety chain

| Layer | Behaviour |
|---|---|
| thruster_manager | neutral when `/cmd_vel_ramped` is older than 0.3 s, when the hub is not ARMED (no integrator wind-up) or on `/mission/estop`; slew limit 80 N/s per thruster |
| stm32_bridge | sends a frame every 20 ms (stale pulses → neutral); ARM only through `/hardware/arm` and only with neutral pulses; `/mission/estop` true → ESTOP frame; publishes `/mission/estop` true when the hub reports the kill switch open or a leak |
| STM32 hub firmware | DISARMED → neutral; ARM needs the key, neutral pulses, kill switch closed, no leak; link timeout 250 ms → FAILSAFE (neutral at once, re-arms only after a neutral frame); ESTOP latched until DISARM; clamp + 2 µs/ms slew; IWDG reset on a hung loop |
| Hardware | kill switch opens the thruster power bus (rulebook); fuse; BMS |

Tested: `tests_autonomy/test_hardware.py` (allocation, saturation, curve, slew,
protocol, firmware model: arming, failsafe, e-stop, leak), `make -C firmware test`
(the C firmware logic with the same byte vectors), and
`scripts/check_thruster_chain.py` against `robot.launch.py mode:=thrusters
hub_port:=loopback` (ROS → bridge → firmware model: 14/14 checks, validation/).
Not tested: real ESCs, thrusters, the BlackPill board file.

## Bench and pool procedures

1. **Thrust stand** (per thruster type): measure thrust vs. pulse at your battery
   voltage (kitchen scale + lever, or a load cell) → `thrust_curve_us/_n`.
2. **Direction check** (props off or in a bucket): `mode:=thrusters`, arm, publish
   `/cmd_vel_ramped` surge 0.1 → all four horizontal thrusters push the vehicle
   forward; fix `direction`/`reversed` until surge, sway, yaw and heave move the
   vehicle the right way.
3. **Drag identification** (pool): constant pulses → steady speed from the VO
   (`/localization/odom`) → fit D_lin, D_quad per axis (2–3 speeds per axis).
4. **Feedback gains**: start with `velocity_feedback: false` (feed-forward only),
   then raise kp until speed steps settle in ~1 s without oscillation.
5. **Failsafe tests** (in water, props clear of people): pull the USB cable while
   thrusting → all thrusters stop < 0.3 s; open the kill switch → stop + ESTOP in
   `/hardware/status`; wet a leak probe → ESTOP.
