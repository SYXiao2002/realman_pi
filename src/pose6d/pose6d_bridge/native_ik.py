"""Read-only RM65 IK checks through RealMan's native SDK algorithm API."""

import ctypes
import threading

import numpy as np

from pose6d.geometry import matrix_to_xyzrpy, rigid, tcp_targets


def unknown(reason):
    return {"checked": False, "reachable": None, "valid_solution_count": None, "reason": reason}


def _load_sdk_api():
    from Robotic_Arm import rm_ctypes_wrap

    return rm_ctypes_wrap


class NativeIkSdkPort:
    """Use the SDK's offline full-solution API; this port never connects or moves the arm."""

    def __init__(self, sdk_api=None, logger=None):
        self._lock = threading.Lock()
        self._sdk_api = sdk_api
        try:
            if self._sdk_api is None:
                self._sdk_api = _load_sdk_api()
            self._initialize_sdk()
        except Exception as exc:
            self._sdk_api = None
            if logger is not None:
                logger.warning(f"native RM65 IK unavailable: {exc}")

    def _initialize_sdk(self):
        api = self._sdk_api
        api.rm_algo_init_sys_data(
            api.rm_robot_arm_model_e.RM_MODEL_RM_65_E,
            api.rm_force_type_e.RM_MODEL_RM_B_E,
        )
        api.rm_algo_set_angle(0.0, 0.0, 0.0)

        # The request pose is the flange pose in robot BASE. Set both SDK frames
        # explicitly to identity so no controller-side work/tool state is needed.
        self._workframe = api.rm_frame_t(
            frame_name="pose6d", pose=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            payload=0.0, x=0.0, y=0.0, z=0.0,
        )
        self._toolframe = api.rm_frame_t(
            frame_name="pose6d", pose=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            payload=0.0, x=0.0, y=0.0, z=0.0,
        )
        api.rm_algo_set_workframe(ctypes.byref(self._workframe))
        api.rm_algo_set_toolframe(ctypes.byref(self._toolframe))

    def check(self, T_base_camera, T_camera_tcp, T_flange_tcp, q_ref_degrees=None):
        if T_base_camera is None:
            return unknown("MISSING_BASE_CAMERA")
        if T_camera_tcp is None:
            return unknown("MISSING_TCP_TARGET")
        try:
            target_base_tcp = rigid(T_base_camera) @ rigid(T_camera_tcp)
            target_base_flange = target_base_tcp @ np.linalg.inv(rigid(T_flange_tcp))
            pose = matrix_to_xyzrpy(target_base_flange)
        except (TypeError, ValueError, np.linalg.LinAlgError):
            return unknown("INVALID_POSE")

        if q_ref_degrees is None:
            q_ref = [0.0] * 6
        else:
            try:
                q_ref = np.asarray(q_ref_degrees, dtype=np.float64)
            except (TypeError, ValueError):
                return unknown("INVALID_REFERENCE_JOINTS")
            if q_ref.shape != (6,) or not np.isfinite(q_ref).all():
                return unknown("INVALID_REFERENCE_JOINTS")
            q_ref = q_ref.tolist()

        if self._sdk_api is None:
            return unknown("SDK_UNAVAILABLE")
        try:
            params = self._sdk_api.rm_inverse_kinematics_params_t(
                [*q_ref, 0.0], pose, 1
            )
            with self._lock:
                result = self._sdk_api.rm_algo_inverse_kinematics_all(None, params)
        except Exception:
            return unknown("SDK_ERROR")

        try:
            status = int(result.result)
        except (AttributeError, TypeError, ValueError):
            return unknown("SDK_INVALID_RESULT")
        if status == 0:
            try:
                count = int(result.num)
            except (AttributeError, TypeError, ValueError):
                return unknown("SDK_INVALID_RESULT")
            if not 0 <= count <= 8:
                return unknown("SDK_INVALID_RESULT")
            if count == 0:
                return {
                    "checked": True,
                    "reachable": False,
                    "valid_solution_count": 0,
                    "reason": "SDK_NO_SOLUTION",
                }

            try:
                check_limits = self._sdk_api.rm_algo_ikine_check_joint_position_limit
                valid_count = 0
                for index in range(count):
                    solution = np.asarray(result.q_solve[index], dtype=np.float64)
                    if solution.shape != (8,) or not np.isfinite(solution).all():
                        return unknown("SDK_INVALID_SOLUTION")
                    solution_buffer = (ctypes.c_float * 8)(*solution.tolist())
                    limit_status = int(check_limits(ctypes.cast(
                        solution_buffer, ctypes.POINTER(ctypes.c_float))))
                    if limit_status == 0:
                        valid_count += 1
                    elif not 1 <= limit_status <= 6:
                        return unknown("SDK_JOINT_LIMIT_CHECK_FAILED")
            except (AttributeError, TypeError, ValueError, OverflowError, ctypes.ArgumentError):
                return unknown("SDK_JOINT_LIMIT_CHECK_FAILED")

            return {
                "checked": True,
                "reachable": valid_count > 0,
                "valid_solution_count": valid_count,
                "reason": None if valid_count else "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS",
            }
        if status == 1:
            return {"checked": True, "reachable": False,
                    "valid_solution_count": 0, "reason": "SDK_NO_SOLUTION"}
        return unknown({-1: "SDK_INVALID_REFERENCE_JOINTS",
                        -2: "SDK_INVALID_ORIENTATION"}.get(status, f"SDK_ERROR_{status}"))

    def solve_preferred(self, T_base_camera, T_camera_tcp, T_flange_tcp, q_ref_degrees,
                        minimum_joint_degrees, maximum_joint_degrees, joint_weights):
        """Solve using live controller limits and return the SDK weighted best branch."""
        try:
            minimum = np.asarray(minimum_joint_degrees, dtype=np.float64)
            maximum = np.asarray(maximum_joint_degrees, dtype=np.float64)
            weights = np.asarray(joint_weights, dtype=np.float64)
            q_ref = np.asarray(q_ref_degrees, dtype=np.float64)
            if (minimum.shape != (6,) or maximum.shape != (6,) or weights.shape != (6,)
                    or q_ref.shape != (6,) or not all(np.isfinite(values).all()
                        for values in (minimum, maximum, weights, q_ref))
                    or np.any(minimum >= maximum) or np.any(weights <= 0)):
                return {**unknown("INVALID_IK_SELECTION_CONFIG"), "joint_solution_degrees": None}
            target_base_tcp = rigid(T_base_camera) @ rigid(T_camera_tcp)
            target_base_flange = target_base_tcp @ np.linalg.inv(rigid(T_flange_tcp))
            pose = matrix_to_xyzrpy(target_base_flange)
        except (TypeError, ValueError, np.linalg.LinAlgError):
            return {**unknown("INVALID_POSE_OR_IK_SELECTION_CONFIG"), "joint_solution_degrees": None}
        if self._sdk_api is None:
            return {**unknown("SDK_UNAVAILABLE"), "joint_solution_degrees": None}

        try:
            api = self._sdk_api
            required = ("rm_algo_set_joint_min_limit", "rm_algo_set_joint_max_limit",
                        "rm_algo_ikine_check_joint_position_limit", "rm_algo_ikine_select_ik_solve",
                        "rm_inverse_kinematics_all_solve_t")
            if any(getattr(api, name, None) is None for name in required):
                return {**unknown("SDK_LIMIT_OR_SELECTION_API_UNAVAILABLE"), "joint_solution_degrees": None}
            params = api.rm_inverse_kinematics_params_t([*q_ref.tolist(), 0.0], pose, 1)
            minimum_buffer = (ctypes.c_float * 6)(*minimum.tolist())
            maximum_buffer = (ctypes.c_float * 6)(*maximum.tolist())
            with self._lock:
                # The SDK algorithm limits are process-global. Set them from the
                # controller readback immediately before solving under this lock.
                api.rm_algo_set_joint_min_limit(minimum_buffer)
                api.rm_algo_set_joint_max_limit(maximum_buffer)
                result = api.rm_algo_inverse_kinematics_all(None, params)
                status = int(result.result)
                count = int(result.num)
                if status not in (0, 1) or not 0 <= count <= 8:
                    return {**unknown("SDK_INVALID_RESULT"), "joint_solution_degrees": None}
                if status == 1 or count == 0:
                    return {"checked": True, "reachable": False, "valid_solution_count": 0,
                            "reason": "SDK_NO_SOLUTION", "joint_solution_degrees": None}

                solutions = []
                for index in range(count):
                    solution = np.asarray(result.q_solve[index], dtype=np.float64)
                    if solution.shape != (8,) or not np.isfinite(solution).all():
                        return {**unknown("SDK_INVALID_SOLUTION"), "joint_solution_degrees": None}
                    if np.any(solution[:6] < minimum) or np.any(solution[:6] > maximum):
                        continue
                    solution_buffer = (ctypes.c_float * 8)(*solution.tolist())
                    limit_status = int(api.rm_algo_ikine_check_joint_position_limit(ctypes.cast(
                        solution_buffer, ctypes.POINTER(ctypes.c_float))))
                    if limit_status == 0:
                        solutions.append(solution)
                    elif not 1 <= limit_status <= 6:
                        return {**unknown("SDK_JOINT_LIMIT_CHECK_FAILED"), "joint_solution_degrees": None}
                if not solutions:
                    return {"checked": True, "reachable": False, "valid_solution_count": 0,
                            "reason": "ALL_SOLUTIONS_OUT_OF_CONTROLLER_LIMITS",
                            "joint_solution_degrees": None}

                preferred = api.rm_inverse_kinematics_all_solve_t()
                preferred.result = 0
                preferred.num = len(solutions)
                for joint in range(8):
                    preferred.q_ref[joint] = float(result.q_ref[joint])
                for index, solution in enumerate(solutions):
                    for joint in range(8):
                        preferred.q_solve[index][joint] = float(solution[joint])
                weight_buffer = (ctypes.c_float * 6)(*weights.tolist())
                selected_index = int(api.rm_algo_ikine_select_ik_solve(weight_buffer, preferred))
                if not 0 <= selected_index < len(solutions):
                    return {**unknown("SDK_IK_SELECTION_FAILED"), "joint_solution_degrees": None}
                selected = solutions[selected_index][:6]
                return {"checked": True, "reachable": True, "valid_solution_count": len(solutions),
                        "reason": None, "joint_solution_degrees": selected.tolist()}
        except Exception:
            return {**unknown("SDK_ERROR"), "joint_solution_degrees": None}
