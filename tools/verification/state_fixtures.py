"""Adapt only extracted production function snippets to existing instrumented Host fixtures.

Production compiles the actual private owner structs. These particular tests
intentionally supply small mock state types/locks instead of the full device
or SDK graph. Map exact owner.member accesses back to the original fixture
variable names; no algorithm, lock call, result or literal is rewritten.
Full-module Host tests and target builds use the original grouped sources.
"""
from pathlib import Path
import re

_FIELDS = {
    "app_control.c": {
        "control_runtime_.io": "io_",
        "control_runtime_.tof_filter": "tof_filter_",
        "control_runtime_.follow_resume_after_ms": "follow_resume_after_ms_",
        "control_runtime_.last_follow_desk_sample_ms": "last_follow_desk_sample_ms_",
        "control_runtime_.last_follow_service_ms": "last_follow_service_ms_",
        "control_runtime_.last_follow_heartbeat_ms": "last_follow_heartbeat_ms_",
        "control_runtime_.motion_ready_logged": "motion_ready_logged_",
        "control_runtime_.pressure_protection_suppressed": "pressure_protection_suppressed_",
        "control_runtime_.maintenance_active": "maintenance_active_",
        "control_runtime_.tof_obstacle_triggered": "tof_obstacle_triggered_",
        "control_operations_.desk_operation": "desk_operation_",
        "control_operations_.keyboard_operation": "keyboard_operation_",
        "control_operations_.gear_operation": "gear_operation_",
        "control_operations_.follow_operation": "follow_operation_",
        "control_operations_.follow_completion_sequence": "follow_completion_sequence_",
        "control_history_.command_history": "command_history_",
        "control_history_.last_command_outcome": "last_command_outcome_",
        "control_history_.last_command_os_error": "last_command_os_error_",
        "control_observation_.hand_gear_save_sequence": "hand_gear_save_sequence_",
        "control_observation_.state_change_sequence": "state_change_sequence_",
        "control_observation_.last_hand_saved_gear": "last_hand_saved_gear_",
        "control_observation_.hand_child_lock": "hand_child_lock_"
    },
    "gear.c": {
        "gear_runner_.gear_io": "gear_io_",
        "gear_runner_.gear_motion": "gear_motion_",
        "gear_runner_.gear_phase": "gear_phase_",
        "gear_runner_.gear_phase_started_ms": "gear_phase_started_ms_",
        "gear_runner_.gear_stall_since_ms": "gear_stall_since_ms_",
        "gear_runner_.gear_target": "gear_target_",
        "gear_runner_.gear_follow_owns_keyboard": "gear_follow_owns_keyboard_",
        "gear_presets_.gear_keyboard_mm": "gear_keyboard_mm_",
        "gear_presets_.gear_height_mm": "gear_height_mm_"
    },
    "app_control_task.c": {
        "control_task_context_.task": "task_",
        "control_task_context_.started": "started_",
        "control_task_context_.closing": "closing_",
        "control_task_context_.persistence_online": "persistence_online_",
        "control_cycle_view_.cycle_lock": "cycle_lock_",
        "control_cycle_view_.cycle_stats": "cycle_stats_"
    },
    "drv_m0603_link.c": {
        "link_shared_.wake": "wake_",
        "link_shared_.lock": "lock_",
        "link_shared_.mailbox": "mailbox_",
        "link_shared_.snapshot": "snapshot_",
        "link_shared_.config_snapshot": "config_snapshot_",
        "link_shared_.started": "started_",
        "link_shared_.status_query_pending": "status_query_pending_",
        "link_motion_.monitor": "monitor_",
        "link_motion_.last_command_target_mm": "last_command_target_mm_",
        "link_motion_.outer_limit_report_log_ms": "outer_limit_report_log_ms_",
        "link_store_.config_save_retry_ms": "config_save_retry_ms_",
        "link_store_.config_save_pending": "config_save_pending_",
        "link_store_.config_save_auto": "config_save_auto_",
        "link_store_.config_store_gate": "config_store_gate_"
    },
    "hand_controller.c": {
        "hand_input_.keypad": "keypad_",
        "hand_input_.raw_changed_ms": "raw_changed_ms_",
        "hand_input_.direction_refresh_ms": "direction_refresh_ms_",
        "hand_input_.stable_mask": "stable_mask_",
        "hand_input_.last_raw_mask": "last_raw_mask_",
        "hand_input_.last_reported_mask": "last_reported_mask_",
        "hand_input_.started": "started_",
        "hand_input_.gesture.combo_started_ms": "combo_started_ms_",
        "hand_input_.gesture.child_locked": "child_locked_",
        "hand_input_.gesture.combo_handled": "combo_handled_",
        "hand_input_.gesture.wait_all_released": "wait_all_released_",
        "hand_input_.gesture.follow_toggle_armed": "follow_toggle_armed_",
        "hand_gear_.gear_press_started_ms": "gear_press_started_ms_",
        "hand_gear_.gear_save_sequence": "gear_save_sequence_",
        "hand_gear_.gear_save_flash_started_ms": "gear_save_flash_started_ms_",
        "hand_gear_.gear_press_key": "gear_press_key_",
        "hand_gear_.gear_save_display_gear": "gear_save_display_gear_",
        "hand_gear_.gear_long_handled": "gear_long_handled_",
        "hand_reset_.down_at_bottom_since_ms": "down_at_bottom_since_ms_",
        "hand_reset_.reset_display_sample_ms": "reset_display_sample_ms_",
        "hand_reset_.reset_display_active": "reset_display_active_",
        "hand_reset_.reset_reported_for_press": "reset_reported_for_press_",
        "hand_display_.follow_display_until_ms": "follow_display_until_ms_",
        "hand_display_.child_lock_display_until_ms": "child_lock_display_until_ms_",
        "hand_display_.resource_logged_ms": "resource_logged_ms_",
        "hand_display_.last_display_text": "last_display_text_",
        "hand_display_.last_decimal_point_mask": "last_decimal_point_mask_",
        "hand_display_.last_fault_display_code": "last_fault_display_code_",
        "hand_display_.follow_display_valid": "follow_display_valid_",
        "hand_display_.child_lock_display_active": "child_lock_display_active_"
    },
    "ble_direct_protocol.c": {
        "direct_ingress_.rx_queue_control": "rx_queue_control_",
        "direct_ingress_.rx_queue_storage": "rx_queue_storage_",
        "direct_ingress_.rx_queue": "rx_queue_",
        "direct_ingress_.task_frame": "task_frame_",
        "direct_ingress_.submit_frame": "submit_frame_",
        "direct_ingress_.submit_active": "submit_active_",
        "direct_ingress_.started": "started_",
        "direct_receive_.reassembly": "reassembly_",
        "direct_receive_.reassembly_buffer": "reassembly_buffer_",
        "direct_receive_.legacy_buffer": "legacy_buffer_",
        "direct_receive_.reassembly_session": "reassembly_session_",
        "direct_receive_.rx_leased": "rx_leased_",
        "direct_metadata_.message_id": "message_id_",
        "direct_metadata_.meta_lock": "meta_lock_",
        "direct_metadata_.device_id": "device_id_",
        "direct_metadata_.boot_id": "boot_id_",
        "direct_metadata_.state_send_pending": "state_send_pending_",
        "direct_state_.state_sequence": "state_sequence_",
        "direct_state_.last_full_state_seq": "last_full_state_seq_",
        "direct_state_.last_state_json": "last_state_json_",
        "direct_state_.after_tx": "after_tx_",
        "direct_state_.last_full_state_ms": "last_full_state_ms_",
        "direct_state_.last_delta_eval_ms": "last_delta_eval_ms_",
        "direct_state_.followup_state": "followup_state_",
        "direct_state_.followup_full": "followup_full_",
        "direct_state_.restart": "restart_",
        "direct_state_.resource_logged_ms": "resource_logged_ms_",
        "direct_state_.phase": "phase_",
        "direct_receipts_.pending": "pending_",
        "direct_receipts_.after_receipt": "after_receipt_",
        "direct_receipts_.next_request_token": "next_request_token_",
        "direct_receipts_.receipt_retry_ms": "receipt_retry_ms_",
        "direct_receipts_.receipt_retry_pending": "receipt_retry_pending_"
    },
    "net_ble_host.c": {
        "host_lifecycle_.hooks": "hooks_",
        "host_lifecycle_.sync_storage": "sync_storage_",
        "host_lifecycle_.sync_signal": "sync_signal_",
        "host_lifecycle_.device_name": "device_name_",
        "host_lifecycle_.started": "started_",
        "host_lifecycle_.stop_pending": "stop_pending_",
        "host_mtu_.mtu_retry_due_ms": "mtu_retry_due_ms_",
        "host_mtu_.mtu": "mtu_",
        "host_mtu_.mtu_exchange_requested": "mtu_exchange_requested_",
        "host_mtu_.mtu_retry_pending": "mtu_retry_pending_",
        "host_maintenance_.unpair_event": "unpair_event_",
        "host_maintenance_.unpair_lock": "unpair_lock_",
        "host_maintenance_.unpair": "unpair_"
    }
}

# Ignore literals and comments; the fixture adaptation cannot change wire strings.
_NONCODE = re.compile(r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\x27(?:\\.|[^\x27\\])*\x27')


def read_fixture_source(path):
    source = Path(path).read_text(encoding="utf-8")
    fields = _FIELDS[Path(path).name]
    pattern = re.compile(r"\b(?:" + "|".join(re.escape(k) for k in sorted(fields, key=len, reverse=True)) + r")\b")
    parts, cursor = [], 0
    for match in _NONCODE.finditer(source):
        parts.append(pattern.sub(lambda m: fields[m[0]], source[cursor:match.start()]))
        parts.append(match[0])
        cursor = match.end()
    parts.append(pattern.sub(lambda m: fields[m[0]], source[cursor:]))
    return "".join(parts)
