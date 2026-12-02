"""Target filtering helpers for the continuous suction runner."""

import numpy as np

from .geometry import rigid


def no_candidate_action(results, cooled_count):
    """Classify an empty candidate set without turning unavailable checks into agitation."""
    if not results:
        return "retry"
    if any(item.get("selection_status") == "unavailable" for item in results):
        return "unavailable"
    if any(item.get("status") != "ok" for item in results):
        return "retry"
    if cooled_count:
        return "cooldown"
    scene_rejections = {"DOWN_ANGLE_EXCEEDED", "SUCTION_PATH_COLLISION",
                        "NO_ROLL_WITH_CONTACT_AND_PREPARE_IK"}
    for item in results:
        if (item.get("selection_status") == "deprecated"
                and item.get("selection_reason") == "WITHIN_GROUP_BELOW_THRESHOLD"):
            continue
        discarded = item.get("suction_screening_rejections", [])
        if item.get("selection_status") != "no_candidate" or not discarded:
            return "retry"
        for rejection in discarded:
            reason = rejection.get("reason")
            if reason == "ANNOTATION_DEPRECATED":
                continue
            if reason == "PREPARE_WORKSPACE_INVALID":
                if rejection.get("workspace_valid") is False:
                    continue
                return "unavailable"
            if reason not in scene_rejections:
                return "unavailable"
        if all(row.get("reason") == "ANNOTATION_DEPRECATED" for row in discarded):
            return "unavailable"
    return "agitate"


def batch_rejection_summary(results):
    """Explain why each WAPR instance or annotated suction pose was rejected."""
    def number(value, digits=1):
        return f"{value:.{digits}f}" if type(value) in (int, float) else "未知"

    summaries = []
    for item in results:
        instance_id = str(item.get("instance_id") or "?")
        label = f"实例 #{instance_id.rsplit(':', 1)[-1]}："
        if item.get("pose_reliable") is False:
            score = item.get("within_group")
            threshold = item.get("reliability_threshold")
            if type(score) in (int, float) and type(threshold) in (int, float):
                reason = f"位姿可靠性筛选未通过（within_group {score:.3f} < {threshold:.3f}）"
            else:
                reason = "位姿可靠性筛选未通过"
            summaries.append(f"{label}{reason}")
            continue

        if item.get("selection_status") == "unavailable" and not item.get("suction_screening_rejections"):
            reason_code = item.get("selection_reason")
            if reason_code == "CONTROLLER_SOFT_LIMITS_UNAVAILABLE":
                reason = f"控制器软限位检查不可用（{item.get('suction_block_reason') or '未能读取软限位'}）"
            elif reason_code == "SUCTION_ANNOTATION_UNAVAILABLE":
                reason = "吸盘标注不可用"
            elif reason_code == "SUCTION_DISABLED_FOR_MODEL":
                reason = "模型配置已禁用吸取"
            elif reason_code == "SUCTION_MOTION_DISABLED":
                reason = "吸取运动配置未启用"
            else:
                reason = f"吸取检查不可用（{item.get('suction_block_reason') or reason_code or '原因未知'}）"
            summaries.append(f"{label}{reason}")
            continue

        for rejection in item.get("suction_screening_rejections", []):
            grasp_id = rejection.get("grasp_id")
            grasp = f"吸取位 {grasp_id} " if grasp_id and grasp_id != "*" else ""
            reason_code = rejection.get("reason")
            if reason_code == "DOWN_ANGLE_EXCEEDED":
                reason = (f"下压角 {number(rejection.get('down_angle_deg'))}° 超过上限 "
                          f"{number(rejection.get('maximum_down_angle_deg'))}°")
            elif reason_code == "PREPARE_WORKSPACE_INVALID":
                reason = f"准备位工作区未通过（{rejection.get('workspace_reason') or 'TCP 或吸盘本体越界'}）"
            elif reason_code == "SUCTION_PATH_COLLISION":
                collision = rejection.get("suction_collision") or {}
                reason = f"吸取通道碰撞（{collision.get('reason') or '检测到障碍物'}）"
            elif reason_code == "SUCTION_CHECK_UNAVAILABLE":
                failures = rejection.get("check_failures") or []
                details = []
                for failure in failures:
                    stage = "接触位 IK" if failure.get("stage") == "contact_ik" else "准备位 IK"
                    details.append(f"{stage} roll {failure.get('roll_degrees', '?')}°：{failure.get('reason', '检查不可用')}")
                reason = "IK 可达性检查未完成（" + ("；".join(details) or
                        "、".join(rejection.get("check_errors") or ["检查服务不可用"])) + "）"
            elif reason_code == "NO_SUCTION_ANNOTATIONS":
                reason = "没有配置任何吸盘接触位"
            elif reason_code == "NO_ROLL_WITH_CONTACT_AND_PREPARE_IK":
                rolls = rejection.get("roll_rejections") or {}
                failures = []
                for key, stage in (("prepare_workspace_invalid_rolls", "准备位工作区"),
                                   ("contact_ik_unreachable_rolls", "接触位 IK 无解"),
                                   ("prepare_ik_unreachable_rolls", "准备位 IK 无解"),
                                   ("invalid_ik_joint_solution_rolls", "IK 关节解无效")):
                    angles = rolls.get(key) or []
                    if angles:
                        angle_list = "、".join(f"{angle}°" for angle in angles)
                        failures.append(f"{stage}：{angle_list}")
                reason = "八种 roll 均未通过（" + ("；".join(failures) or "接触位/准备位 IK 不可达") + "）"
            elif reason_code == "ANNOTATION_DEPRECATED":
                reason = "吸盘标注已弃用"
            elif reason_code == "INVALID_CONTACT_OR_PREPARE_POSE":
                reason = "接触位/准备位几何无效"
            else:
                reason = f"筛选未通过（{reason_code or '原因未知'}）"
            summaries.append(f"{label}{grasp}{reason}")

        if item.get("selection_status") == "no_candidate" and not item.get("suction_screening_rejections"):
            summaries.append(f"{label}吸取筛选未通过（后端未提供具体原因）")

    return "；".join(summaries) or "WAPR 未返回具体淘汰原因"


def select_highest_suction_candidate(candidates):
    """Prefer the highest BASE-frame contact point, then lower joint travel."""
    return min(candidates, key=lambda item: (
        -float(item["suction_contact_z_base_m"]),
        float(item.get("suction_joint_travel_score_deg", item.get("joint_travel_score_deg"))),
        str(item.get("instance_id") or item.get("grasp_id", "")),
    ), default=None)


class MissedTargetCooldown:
    """Temporarily exclude recently missed targets by their BASE-frame pose."""

    def __init__(self, *, cycles=3, distance_m=0.04):
        if type(cycles) is not int or cycles < 1:
            raise ValueError("cooldown cycles must be a positive integer")
        if type(distance_m) not in (int, float) or not np.isfinite(distance_m) or distance_m <= 0:
            raise ValueError("cooldown distance must be positive and finite")
        self.cycles = cycles
        self.distance_m = float(distance_m)
        self._entries = []

    def add(self, position_base, cycle):
        position = np.asarray(position_base, dtype=np.float64)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError("missed target position must contain three finite BASE coordinates")
        if type(cycle) is not int or cycle < 1:
            raise ValueError("cycle must be a positive integer")
        self._entries.append((cycle + self.cycles, position.copy()))

    def contains(self, position_base, cycle):
        position = np.asarray(position_base, dtype=np.float64)
        if position.shape != (3,) or not np.isfinite(position).all():
            return False
        self.prune(cycle)
        return any(np.linalg.norm(position - missed) <= self.distance_m
                   for until, missed in self._entries if cycle <= until)

    def prune(self, cycle):
        self._entries = [(until, position) for until, position in self._entries if cycle <= until]

    def filter_batch(self, results, T_base_camera, cycle):
        """Return safe, non-cooled batch rows and the number cooled this cycle."""
        base_camera = rigid(T_base_camera)
        self.prune(cycle)
        eligible, cooled = [], 0
        for item in results:
            if (item.get("status") != "ok" or item.get("pose_reliable") is not True
                    or item.get("selection_status") != "eligible"
                    or item.get("suction_ready") is not True
                    or not isinstance(item.get("suction_grasp_id"), str)
                    or not item["suction_grasp_id"]):
                continue
            try:
                T_base_object = base_camera @ rigid(item.get("T_camera_object"))
            except (TypeError, ValueError):
                continue
            item_with_base_pose = {**item, "T_base_object": T_base_object.tolist()}
            if self.contains(T_base_object[:3, 3], cycle):
                cooled += 1
                continue
            eligible.append(item_with_base_pose)
        return eligible, cooled

