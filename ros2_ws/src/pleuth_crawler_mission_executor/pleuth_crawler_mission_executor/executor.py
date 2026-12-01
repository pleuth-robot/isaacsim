import hashlib
import json
from pathlib import Path
import re
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from pleuth_mission_interfaces.action import ExecuteEvidenceMission
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from std_msgs.msg import Bool


ALLOWED_ACTIONS = {
    "capture_panel_image",
    "capture_thermal_image",
    "inspect_indicator",
    "place_modulo_sensor",
    "retrieve_modulo_sensor",
}


class MissionExecutor(Node):
    def __init__(self) -> None:
        super().__init__("pleuth_crawler_mission_executor")
        self.declare_parameter("evidence_directory", "/workspace/output/evidence")
        self._e_stop_clear = False
        self._protective_stop_clear = False
        self.create_subscription(Bool, "/safety/e_stop_clear", self._on_estop, 10)
        self.create_subscription(Bool, "/safety/protective_stop_clear", self._on_pstop, 10)
        self._nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._server = ActionServer(
            self, ExecuteEvidenceMission, "execute_evidence_mission",
            execute_callback=self.execute,
            goal_callback=self.goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def _on_estop(self, msg: Bool) -> None:
        self._e_stop_clear = msg.data

    def _on_pstop(self, msg: Bool) -> None:
        self._protective_stop_clear = msg.data

    def goal(self, request: ExecuteEvidenceMission.Goal) -> GoalResponse:
        try:
            parameters = json.loads(request.parameters_json or "{}")
        except (ValueError, TypeError):
            return GoalResponse.REJECT
        safe = self._e_stop_clear and self._protective_stop_clear
        valid_hash = re.fullmatch(r"[0-9a-f]{64}", request.approved_payload_sha256) is not None
        high_level = request.action in ALLOWED_ACTIONS and isinstance(parameters, dict)
        return GoalResponse.ACCEPT if safe and valid_hash and high_level else GoalResponse.REJECT

    async def _navigate(self, parameters: dict[str, Any]) -> tuple[bool, str]:
        pose = parameters.get("target_pose")
        if not isinstance(pose, dict):
            return False, "target_pose missing"
        if not self._nav.wait_for_server(timeout_sec=10.0):
            return False, "Nav2 navigate_to_pose unavailable"
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = str(pose.get("frame_id", "map"))
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(pose["x"])
        goal.pose.pose.position.y = float(pose["y"])
        goal.pose.pose.orientation.z = float(pose.get("qz", 0.0))
        goal.pose.pose.orientation.w = float(pose.get("qw", 1.0))
        handle = await self._nav.send_goal_async(goal)
        if not handle.accepted:
            return False, "Nav2 rejected goal"
        result = await handle.get_result_async()
        return result.status == 4, f"Nav2 status={result.status}"

    async def execute(self, goal_handle):
        request = goal_handle.request
        feedback = ExecuteEvidenceMission.Feedback()
        result = ExecuteEvidenceMission.Result()
        feedback.state, feedback.progress = "accepted", 0.05
        feedback.e_stop_clear = self._e_stop_clear
        feedback.protective_stop_clear = self._protective_stop_clear
        goal_handle.publish_feedback(feedback)
        if not (self._e_stop_clear and self._protective_stop_clear):
            goal_handle.abort()
            result.success, result.reason = False, "safety state changed after acceptance"
            return result

        parameters = json.loads(request.parameters_json or "{}")
        if "target_pose" in parameters:
            success, reason = await self._navigate(parameters)
        else:
            success, reason = True, "no navigation phase requested"

        # Inspection capture and MoveIt execution are invoked as separate typed actions/services
        # by the bringup graph. Do not report success if a requested phase has no receipt.
        receipts = parameters.get("receipts", {})
        if success and request.action in {"capture_panel_image", "capture_thermal_image", "inspect_indicator"} and not receipts.get("perception"):
            success, reason = False, "perception receipt missing"
        if success and request.action in {"place_modulo_sensor", "retrieve_modulo_sensor"} and not receipts.get("moveit"):
            success, reason = False, "MoveIt receipt missing"

        evidence_dir = Path(self.get_parameter("evidence_directory").value)
        evidence_dir.mkdir(parents=True, exist_ok=True)
        report = {
            "request_id": request.request_id, "action": request.action,
            "approved_payload_sha256": request.approved_payload_sha256,
            "success": success, "reason": reason,
            "e_stop_clear": self._e_stop_clear,
            "protective_stop_clear": self._protective_stop_clear,
        }
        report_path = evidence_dir / f"{request.request_id}.json"
        report_path.write_text(json.dumps(report, indent=2, sort_keys=True))
        digest = hashlib.sha256(report_path.read_bytes()).hexdigest()
        result.success, result.reason = success, reason
        result.evidence_uris = [report_path.as_uri()]
        result.evidence_sha256 = [digest]
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main() -> None:
    rclpy.init()
    node = MissionExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

