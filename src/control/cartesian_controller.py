from dataclasses import dataclass, field
import logging
import math
import threading
from typing import Mapping

from src.configuration.models import KINEMATIC_JOINTS
from src.domain.robot_model import RobotModel
from src.domain.robot_state import ControlMode, RobotState
from src.hardware.hardware_interface import CommandStatus, HardwareInterface, HardwareResponse
from src.kinematics.forward_kinematics import ForwardKinematics
from src.kinematics.inverse_kinematics import IKSolution, InverseKinematics
from src.kinematics.workspace import WorkspaceAnalyzer
from src.motion.interpolation import MotionInterpolator
from src.motion.motion_validator import MotionValidator
from src.motion.trajectory import Trajectory
from src.utils.exceptions import (
    EmergencyStopActiveError,
    HardwareError,
    JointLimitError,
    KinematicsError,
    MotionError,
    SafetyViolationError,
    UnreachableTargetError,
    ValidationError,
)


@dataclass(frozen=True)
class CartesianPreviewResult:
    target_xyz_mm: tuple[float, float, float]
    ik_solution: IKSolution | None
    trajectory: Trajectory | None
    estimated_final_xyz_mm: tuple[float, float, float] | None
    position_error_mm: float | None
    valid: bool
    reason: str


@dataclass(frozen=True)
class CartesianMoveResult:
    preview: CartesianPreviewResult
    sent_to_hardware: bool
    hardware_responses: list[HardwareResponse] = field(default_factory=list)


def _normalize_target_xyz(
    target_xyz_mm: tuple[float, float, float] | list[float],
) -> tuple[float, float, float]:
    if not isinstance(target_xyz_mm, (tuple, list)) or len(target_xyz_mm) != 3:
        raise ValidationError("target_xyz_mm must be a 3-element (x, y, z) coordinate")
    coords: list[float] = []
    for axis, val in zip(("x", "y", "z"), target_xyz_mm):
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            raise ValidationError(f"Expected finite coordinate for '{axis}', got {val!r}")
        coords.append(float(val))
    return (coords[0], coords[1], coords[2])


def _euclidean_distance(
    a: tuple[float, float, float],
    b: tuple[float, float, float],
) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


class CartesianController:
    def __init__(
        self,
        robot_model: RobotModel,
        robot_state: RobotState,
        fk: ForwardKinematics,
        ik: InverseKinematics,
        workspace: WorkspaceAnalyzer,
        interpolator: MotionInterpolator,
        validator: MotionValidator,
        hardware: HardwareInterface,
        logger: logging.Logger | None = None,
    ) -> None:
        self._robot_model = robot_model
        self._robot_state = robot_state
        self._fk = fk
        self._ik = ik
        self._workspace = workspace
        self._interpolator = interpolator
        self._validator = validator
        self._hardware = hardware
        self._logger = logger or logging.getLogger(__name__)
        self._cancel_event = threading.Event()
        self._active_trajectory: Trajectory | None = None

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    @property
    def active_trajectory(self) -> Trajectory | None:
        return self._active_trajectory

    def set_hardware(self, hardware: HardwareInterface) -> None:
        self._hardware = hardware

    def update_components(
        self,
        robot_model: RobotModel,
        fk: ForwardKinematics,
        ik: InverseKinematics,
        workspace: WorkspaceAnalyzer,
        interpolator: MotionInterpolator,
        validator: MotionValidator,
    ) -> None:
        self._robot_model = robot_model
        self._fk = fk
        self._ik = ik
        self._workspace = workspace
        self._interpolator = interpolator
        self._validator = validator

    def cancel_active_motion(self) -> None:
        self._cancel_event.set()
        self._active_trajectory = None
        self._robot_state.is_moving = False

    def get_current_kinematic_angles(self) -> dict[str, float]:
        home = self._robot_model.home_angles
        return {
            joint_name: float(
                self._robot_state.estimated_joints.get(joint_name, home[joint_name])
            )
            for joint_name in KINEMATIC_JOINTS
        }

    def get_current_tcp_xyz(self) -> tuple[float, float, float]:
        if self._robot_state.estimated_cartesian is not None:
            return self._robot_state.estimated_cartesian
        current_angles = self.get_current_kinematic_angles()
        return self._fk.compute_tcp(current_angles, validate=False)

    def _plan_validated(
        self,
        target_xyz_mm: tuple[float, float, float] | list[float],
        speed_scale: float,
        tolerance_mm: float,
    ) -> tuple[tuple[float, float, float], IKSolution, Trajectory, tuple[float, float, float], float]:
        target = _normalize_target_xyz(target_xyz_mm)
        current_kinematics = self.get_current_kinematic_angles()
        if not self._workspace.is_roughly_reachable(target):
            if math.hypot(target[0], target[1]) < 1e-3:
                self._ik.solve(
                    target,
                    current_angles_deg=current_kinematics,
                    tolerance_mm=tolerance_mm,
                )
            raise UnreachableTargetError(
                f"Target {target} mm is outside workspace reachability bounds"
            )

        ik_sol = self._ik.solve(
            target,
            current_angles_deg=current_kinematics,
            tolerance_mm=tolerance_mm,
        )
        trajectory = self._interpolator.interpolate(
            start_angles_deg=current_kinematics,
            target_angles_deg=ik_sol.joint_angles_deg,
            speed_scale=speed_scale,
            source="CARTESIAN",
        )
        validated_trajectory = self._validator.validate(trajectory)
        final_fk = self._fk.compute(validated_trajectory.end_angles, validate=True)
        final_xyz = final_fk.tcp_position_mm
        err_mm = _euclidean_distance(final_xyz, target)
        return target, ik_sol, validated_trajectory, final_xyz, err_mm

    def preview_move(
        self,
        target_xyz_mm: tuple[float, float, float] | list[float],
        speed_scale: float = 1.0,
        tolerance_mm: float = 0.5,
    ) -> CartesianPreviewResult:
        try:
            target, ik_sol, trajectory, final_xyz, err_mm = self._plan_validated(
                target_xyz_mm=target_xyz_mm,
                speed_scale=speed_scale,
                tolerance_mm=tolerance_mm,
            )
            return CartesianPreviewResult(
                target_xyz_mm=target,
                ik_solution=ik_sol,
                trajectory=trajectory,
                estimated_final_xyz_mm=final_xyz,
                position_error_mm=float(err_mm),
                valid=True,
                reason=ik_sol.selected_reason,
            )
        except (KinematicsError, JointLimitError, MotionError, ValidationError) as exc:
            try:
                safe_target = _normalize_target_xyz(target_xyz_mm)
            except ValidationError:
                safe_target = (0.0, 0.0, 0.0)
            return CartesianPreviewResult(
                target_xyz_mm=safe_target,
                ik_solution=None,
                trajectory=None,
                estimated_final_xyz_mm=None,
                position_error_mm=None,
                valid=False,
                reason=str(exc),
            )

    def _resolve_effective_speed(self, speed_scale: float) -> float:
        max_kin_speed = min(
            self._robot_model.get_joint_config(j).max_speed_deg_s for j in KINEMATIC_JOINTS
        )
        return float(max_kin_speed * speed_scale)

    def _ensure_not_estopped(self) -> None:
        hw_status = self._hardware.get_status()
        if self._robot_state.is_estopped or hw_status.is_estopped:
            self._robot_state.is_estopped = True
            self._robot_state.is_armed = False
            raise EmergencyStopActiveError(
                "Cannot execute Cartesian motion while emergency stop is active"
            )

    def _validate_hardware_execution_guards(self) -> None:
        self._ensure_not_estopped()
        if not self._hardware.is_connected():
            raise SafetyViolationError(
                "Cannot send Cartesian motion while hardware is disconnected"
            )
        hw_status = self._hardware.get_status()
        if not hw_status.is_mock and not self._robot_model.cartesian_hardware_allowed:
            raise SafetyViolationError(
                "Cartesian control on real hardware is blocked while profile "
                f"calibration_status is '{self._robot_model.calibration_status}' (must be 'calibrated')"
            )
        if not self._hardware.is_armed():
            raise SafetyViolationError(
                "Cannot send Cartesian motion while hardware is disarmed"
            )

    def move_to(
        self,
        target_xyz_mm: tuple[float, float, float] | list[float],
        speed_scale: float = 1.0,
        send_to_hardware: bool = False,
        tolerance_mm: float = 0.5,
    ) -> CartesianMoveResult:
        self._ensure_not_estopped()

        target, ik_sol, trajectory, final_xyz, err_mm = self._plan_validated(
            target_xyz_mm=target_xyz_mm,
            speed_scale=speed_scale,
            tolerance_mm=tolerance_mm,
        )
        preview = CartesianPreviewResult(
            target_xyz_mm=target,
            ik_solution=ik_sol,
            trajectory=trajectory,
            estimated_final_xyz_mm=final_xyz,
            position_error_mm=float(err_mm),
            valid=True,
            reason=ik_sol.selected_reason,
        )

        if send_to_hardware:
            self._validate_hardware_execution_guards()

        full_target_joints = dict(self._robot_model.home_angles)
        full_target_joints.update(self._robot_state.estimated_joints)
        full_target_joints.update(ik_sol.joint_angles_deg)

        servo_targets: dict[str, float] = {}
        for joint_name in KINEMATIC_JOINTS:
            servo_targets[joint_name] = self._robot_model.servo_mapper.joint_angle_to_servo_angle(
                joint_name,
                ik_sol.joint_angles_deg[joint_name],
                clamp=False,
            )

        self._robot_state.record_command(
            target_joints=full_target_joints,
            requested_cartesian=target,
            calculated_target_joints=ik_sol.joint_angles_deg,
            mode=ControlMode.CARTESIAN,
        )

        self._cancel_event.clear()
        self._active_trajectory = trajectory
        responses: list[HardwareResponse] = []

        try:
            if send_to_hardware:
                self._robot_state.is_moving = True
                effective_speed = self._resolve_effective_speed(speed_scale)
                if self._cancel_event.is_set():
                    self._robot_state.is_moving = False
                    return CartesianMoveResult(
                        preview=preview,
                        sent_to_hardware=False,
                        hardware_responses=[],
                    )

                resp = self._hardware.send_joint_targets(
                    servo_targets,
                    speed=effective_speed,
                    source="CARTESIAN",
                )
                responses.append(resp)

                hw_status = self._hardware.get_status()
                self._robot_state.is_armed = hw_status.is_armed and self._hardware.is_connected()
                self._robot_state.is_estopped = hw_status.is_estopped

                if resp.status == CommandStatus.STOPPED or self._cancel_event.is_set():
                    self._robot_state.is_moving = False
                    return CartesianMoveResult(
                        preview=preview,
                        sent_to_hardware=True,
                        hardware_responses=responses,
                    )
                if resp.status in (CommandStatus.REJECTED, CommandStatus.ERROR):
                    self._robot_state.is_moving = False
                    raise HardwareError(
                        f"Hardware rejected Cartesian move: {resp.message}"
                    )

            if self._cancel_event.is_set():
                self._robot_state.is_moving = False
                return CartesianMoveResult(
                    preview=preview,
                    sent_to_hardware=send_to_hardware,
                    hardware_responses=responses,
                )

            self._robot_state.update_estimated_state(
                estimated_joints=full_target_joints,
                estimated_cartesian=final_xyz,
                is_moving=False,
            )
            self._logger.info(
                "Cartesian move -> %s (err=%.3f mm, hardware=%s)",
                target,
                err_mm,
                send_to_hardware,
            )
            return CartesianMoveResult(
                preview=preview,
                sent_to_hardware=send_to_hardware,
                hardware_responses=responses,
            )
        except Exception:
            hw_status = self._hardware.get_status()
            self._robot_state.is_moving = False
            self._robot_state.is_armed = hw_status.is_armed and self._hardware.is_connected()
            self._robot_state.is_estopped = hw_status.is_estopped
            raise
        finally:
            self._active_trajectory = None
            self._robot_state.is_moving = False

    def preview_jog(
        self,
        axis: str,
        delta_mm: float,
        speed_scale: float = 1.0,
        tolerance_mm: float = 0.5,
    ) -> CartesianPreviewResult:
        target = self._compute_jog_target(axis, delta_mm)
        return self.preview_move(
            target_xyz_mm=target,
            speed_scale=speed_scale,
            tolerance_mm=tolerance_mm,
        )

    def jog(
        self,
        axis: str,
        delta_mm: float,
        speed_scale: float = 1.0,
        send_to_hardware: bool = False,
        tolerance_mm: float = 0.5,
    ) -> CartesianMoveResult:
        target = self._compute_jog_target(axis, delta_mm)
        return self.move_to(
            target_xyz_mm=target,
            speed_scale=speed_scale,
            send_to_hardware=send_to_hardware,
            tolerance_mm=tolerance_mm,
        )

    def _compute_jog_target(
        self,
        axis: str,
        delta_mm: float,
    ) -> tuple[float, float, float]:
        if not isinstance(axis, str):
            raise ValidationError("Jog axis must be 'x', 'y', or 'z'")
        axis_norm = axis.strip().lower()
        if axis_norm not in ("x", "y", "z"):
            raise ValidationError(f"Unsupported Cartesian axis '{axis}'; expected 'x', 'y', or 'z'")
        if isinstance(delta_mm, bool) or not isinstance(delta_mm, (int, float)) or not math.isfinite(float(delta_mm)):
            raise ValidationError(f"Expected finite jog delta_mm, got {delta_mm!r}")

        cx, cy, cz = self.get_current_tcp_xyz()
        d = float(delta_mm)
        if axis_norm == "x":
            return (cx + d, cy, cz)
        if axis_norm == "y":
            return (cx, cy + d, cz)
        return (cx, cy, cz + d)
