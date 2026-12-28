"""Name-only adapter for frozen Git history oracles.

No compatibility aliases exist in production. Historical fixture lifetimes,
wire values, NVS keys and numeric values remain untouched.
"""
import re

# Most application contracts/entry points use app_; devices, domains, and
# operating-system/network ports have independent, responsibility-based names.
FAMILIES = {
    "od2_ble_mesh_address": "net_ble_mesh_address",
    "od2_ble_advertising": "net_ble_advertising",
    "od2_ble_adv": "net_ble_adv",
    "od2_ble_gatt": "net_ble_gatt",
    "od2_ble_host": "net_ble_host",
    "od2_ble_security": "net_ble_security",
    "od2_ble_session": "net_ble_session",
    "od2_ble_unpair": "net_ble_unpair",
    "od2_ble_negotiated": "net_ble_negotiated",
    "od2_ble_can": "net_ble_can",
    "od2_ble_log": "net_ble_log",
    "od2_ble_mtu": "net_ble_mtu",
    "od2_ble_device_name": "net_ble_device_name",
    "od2_ble_notify": "net_ble_notify",
    "od2_ble_protocol": "ble_direct_protocol",
    "od2_ble_legacy": "ble_direct_legacy",
    "od2_ble_state": "ble_direct_state",
    "od2_ble_tx": "ble_direct_tx",
    "od2_ble_jobs": "ble_ota_jobs",
    "od2_ble_ota": "ble_ota",
    "od2_ble_mesh": "ble_mesh",
    "od2_ble_internal": "ble_access_internal",
    "od2_ble": "ble_access",
    "od2_contracts": "app_contracts_legacy",
    "od2_command_history": "command_history",
    "od2_command_traits": "command_traits",
    "od2_gear_active": "gear_is_active",
    "od2_gear": "gear",
    "od2_operation": "operation",
    "od2_desk_error_code": "desk_fault_code",
    "od2_desk": "desk",
    "od2_follow_status": "follow_service_status",
    "od2_follow": "follow",
    "od2_pressure": "pressure",
    "od2_keyboard_device_contract": "keyboard_device_contract",
    "od2_keyboard": "keyboard_service",
    "od2_tray_device": "tray_device",
    "od2_tray_homing": "tray_homing",
    "od2_tray_rx": "tray_rx",
    "od2_tof_task": "app_tof_task",
    "od2_tof": "tof",
    "od2_hand_controller": "hand_controller",
    "od2_keypad": "keypad",
    "od2_device": "device",
    "od2_motor_console": "motor_console",
    "od2_m0603_driver_adapter": "m0603_device_adapter",
    "od2_m0603": "drv_m0603",
    "od2_gn1650": "drv_gn1650",
    "od2_platform": "bsp_platform",
    "od2_serial_port": "bsp_serial_port",
    "od2_serial_protocol": "d2_serial_protocol",
    "od2_app_stored": "app_stored",
    "od2_config_store": "config_store",
    "od2_npl": "net_npl",
    "od2_i2c": "bsp_i2c",
    "od2_mesh_mtu": "net_mesh_mtu",
    "od2_component_paths": "app_component_paths",
    "od2_bt": "net_bt",
    "OD2_M0603": "DRV_M0603",
    "OD2_BRIDGE": "BSP_BRIDGE",
    "OD2_UNPAIR": "NET_BLE_UNPAIR",
    "OD2_BLE": "NET_BLE",
}
FAMILIES = dict(sorted(FAMILIES.items(), key=lambda item: -len(item[0])))
PRESERVED = {"od2_new", "od2_prefs", "od2_press", "od2_ota"}
# These exact C string values are external compatibility values, not C symbols.
WIRE_STRINGS = {
    "od2_ble", "od2_m0603", "od2_prefs", "od2_press", "od2_ota", "od2_console > ",
    "OD2_KEYBOARD", "OD2_OPERATION_FAULTED", "OD2_OPERATION_COMPLETED",
    "OD2_OPERATION_CANCELED_BY_STOP", "OD2_OPERATION_SUPERSEDED",
    "OD2_OPERATION_REJECTED", "OD2_COMPONENT_INIT_FAILED", "OD2_ERR_INVALID_STATE",
}
TOKEN = re.compile(r"(?<![A-Za-z0-9_])(?:od2_[A-Za-z0-9_]+|OD2_[A-Za-z0-9_]+|osal_od2)(?![A-Za-z0-9_])|(?<=\\b)(?:od2_|OD2_)[A-Za-z0-9_]+")


def renamed(name):
    if name in PRESERVED:
        return name
    if name == "osal_od2":
        return "osal_rtos_port"
    for old, new in FAMILIES.items():
        if name == old or name.startswith(old + "_"):
            return new + name[len(old):]
    if name.startswith("od2_"):
        return "app_" + name[4:]
    if name.startswith("OD2_"):
        return "APP_" + name[4:]
    return name


def rename_legacy_source(source):
    """Translate names only; keep all exact external literal values."""
    # Protected string literals are restored verbatim. Header paths and other
    # identifiers in the test fixtures follow the same name mapping.
    placeholders = []
    def keep(match):
        placeholders.append(match.group())
        return f"\x01{len(placeholders)-1}\x02"
    for value in sorted(WIRE_STRINGS):
        source = re.sub(r'(?<!\\)"' + re.escape(value) + r'"', keep, source)
    source = TOKEN.sub(lambda m: renamed(m[0]), source)
    return re.sub(r"\x01(\d+)\x02", lambda m: placeholders[int(m[1])], source)
