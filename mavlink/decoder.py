"""
MAVLink message decoder and processor.
Handles low-level MAVLink message parsing, decoding, and filtering.
"""
import struct
import time
import logging
from typing import Dict, Optional, Tuple, List
from dataclasses import dataclass

logger = logging.getLogger(__name__)

# MAVLink constants
MAVLINK_STX = 0xFD  # MAVLink v2 start byte

# MAVLink message IDs for common messages
MAVLINK_MSG_ID_HEARTBEAT = 0
MAVLINK_MSG_ID_GPS_RAW_INT = 24
MAVLINK_MSG_ID_GLOBAL_POSITION_INT = 33
MAVLINK_MSG_ID_ATTITUDE = 30
MAVLINK_MSG_ID_ATTITUDE_QUATERNION = 31

@dataclass
class MAVLinkMessage:
    """Decoded MAVLink message with timing information"""
    timestamp: float
    system_time: float
    msg_id: int
    msg_name: str
    seq: int
    system_id: int
    component_id: int
    payload: bytes
    decoded_data: Dict
    raw_bytes: bytes


class MAVLinkDecoder:
    """
    MAVLink message decoder and processor.

    Handles the low-level MAVLink protocol parsing, message decoding,
    GPS fix filtering, and message type identification.
    """

    def __init__(self):
        # GPS fix status tracking
        self.gps_fix_type = 0  # 0=no fix, 1=GPS, 2=DGPS, 3=3D fix, etc.

        # Motion messages that contain position/attitude data
        self.motion_messages = {
            MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
            MAVLINK_MSG_ID_ATTITUDE,
            MAVLINK_MSG_ID_ATTITUDE_QUATERNION,
            32,  # LOCAL_POSITION_NED
            49,  # HIGHRES_IMU
            65,  # RC_CHANNELS
            69,  # DISTANCE_SENSOR
            74,  # VIBRATION
            76,  # COMMAND_ACK
            77,  # COMMAND_LONG
            87,  # POSITION_TARGET_GLOBAL_INT
            105,  # HIGH_LATENCY
            109,  # RAW_IMU
            110,  # SCALED_IMU
            111,  # SCALED_IMU2
            112,  # SCALED_IMU3
            116,  # SCALED_PRESSURE
            124,  # GPS2_RAW
            125,  # POWER_STATUS
            129,  # SCALED_IMU3 (duplicate)
            132,  # TERRAIN_REPORT
            136,  # BATTERY_STATUS
            137,  # AUTOPILOT_VERSION
            138,  # LANDING_TARGET
            147,  # BATTERY_INFO
            152,  # RANGEFINDER
            163,  # GLOBAL_VISION_POSITION_ESTIMATE
            171,  # VIBRATION (duplicate)
            192,  # LOGGING_DATA
            193,  # LOGGING_DATA_ACKED
            194,  # LOGGING_ACK
            241,  # MAVLINK_MSG_ID_CAMERA_FEEDBACK
            250,  # MAVLINK_MSG_ID_ATT_POS_MOCAP
            64,   # SERVO_OUTPUT_RAW
            35,   # RC_CHANNELS_RAW
            36,   # SERVO_OUTPUT_RAW
            65,   # RC_CHANNELS
            66,   # RC_CHANNELS_SCALED
            67,   # SERVO_OUTPUT_RAW
            251,  # MAVLINK_MSG_ID_SET_ACTUATOR_CONTROL_TARGET
            252,  # MAVLINK_MSG_ID_ACTUATOR_CONTROL_TARGET
            253,  # MAVLINK_MSG_ID_ALTITUDE
            254,  # MAVLINK_MSG_ID_RESOURCE_REQUEST
            256,  # MAVLINK_MSG_ID_SCALED_PRESSURE2
            257,  # MAVLINK_MSG_ID_ATT_POS_MOCAP
            258,  # MAVLINK_MSG_ID_SET_ACTUATOR_CONTROL_TARGET
            259,  # MAVLINK_MSG_ID_ACTUATOR_CONTROL_TARGET
            260,  # MAVLINK_MSG_ID_ALTITUDE
            261,  # MAVLINK_MSG_ID_RESOURCE_REQUEST
            262,  # MAVLINK_MSG_ID_SCALED_PRESSURE3
            263,  # MAVLINK_MSG_ID_FOLLOW_TARGET
            264,  # MAVLINK_MSG_ID_CONTROL_SYSTEM_STATE
            265,  # MAVLINK_MSG_ID_BATTERY_STATUS
            266,  # MAVLINK_MSG_ID_AUTOPILOT_VERSION
            267,  # MAVLINK_MSG_ID_LANDING_TARGET
            268,  # MAVLINK_MSG_ID_FENCE_STATUS
            269,  # MAVLINK_MSG_ID_ESTIMATOR_STATUS
            270,  # MAVLINK_MSG_ID_WIND_COV
            271,  # MAVLINK_MSG_ID_GPS_INPUT
            272,  # MAVLINK_MSG_ID_GPS_RTCM_DATA
            273,  # MAVLINK_MSG_ID_HIGH_LATENCY
            274,  # MAVLINK_MSG_ID_HIGH_LATENCY2
            275,  # MAVLINK_MSG_ID_VIBRATION
            276,  # MAVLINK_MSG_ID_HOME_POSITION
            277,  # MAVLINK_MSG_ID_SET_HOME_POSITION
            278,  # MAVLINK_MSG_ID_MESSAGE_INTERVAL
            279,  # MAVLINK_MSG_ID_EXTENDED_SYS_STATE
            280,  # MAVLINK_MSG_ID_ADSB_VEHICLE
            281,  # MAVLINK_MSG_ID_COLLISION
            282,  # MAVLINK_MSG_ID_V2_EXTENSION
            283,  # MAVLINK_MSG_ID_MEMORY_VECT
            284,  # MAVLINK_MSG_ID_DEBUG_VECT
            285,  # MAVLINK_MSG_ID_NAMED_VALUE_FLOAT
            286,  # MAVLINK_MSG_ID_NAMED_VALUE_INT
            287,  # MAVLINK_MSG_ID_STATUSTEXT
            288,  # MAVLINK_MSG_ID_DEBUG
            289,  # MAVLINK_MSG_ID_SETUP_SIGNING
            290,  # MAVLINK_MSG_ID_BUTTON_CHANGE
            291,  # MAVLINK_MSG_ID_PLAY_TUNE
            292,  # MAVLINK_MSG_ID_CAMERA_INFORMATION
            293,  # MAVLINK_MSG_ID_CAMERA_SETTINGS
            294,  # MAVLINK_MSG_ID_STORAGE_INFORMATION
            295,  # MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS
            296,  # MAVLINK_MSG_ID_CAMERA_IMAGE_CAPTURED
            297,  # MAVLINK_MSG_ID_FLIGHT_INFORMATION
            298,  # MAVLINK_MSG_ID_MOUNT_ORIENTATION
            299,  # MAVLINK_MSG_ID_LOGGING_DATA
            300,  # MAVLINK_MSG_ID_LOGGING_DATA_ACKED
            301,  # MAVLINK_MSG_ID_LOGGING_ACK
            302,  # MAVLINK_MSG_ID_VIDEO_STREAM_INFORMATION
            303,  # MAVLINK_MSG_ID_VIDEO_STREAM_STATUS
            304,  # MAVLINK_MSG_ID_CAMERA_FOV_STATUS
            305,  # MAVLINK_MSG_ID_CAMERA_TRACKING_IMAGE_STATUS
            306,  # MAVLINK_MSG_ID_CAMERA_TRACKING_GEO_STATUS
            307,  # MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION
            308,  # MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS
            309,  # MAVLINK_MSG_ID_GIMBAL_MANAGER_SET_ATTITUDE
            310,  # MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION
            311,  # MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE
            312,  # MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS
            313,  # MAVLINK_MSG_ID_AUTOPILOT_STATE_FOR_GIMBAL_DEVICE
            314,  # MAVLINK_MSG_ID_GIMBAL_MANAGER_SET_PITCHYAW
            315,  # MAVLINK_MSG_ID_GIMBAL_MANAGER_SET_MANUAL_CONTROL
            316,  # MAVLINK_MSG_ID_ESC_INFO
            317,  # MAVLINK_MSG_ID_ESC_STATUS
            318,  # MAVLINK_MSG_ID_WIFI_CONFIG_AP
            319,  # MAVLINK_MSG_ID_AIS_VESSEL
            320,  # MAVLINK_MSG_ID_UAVCAN_NODE_STATUS
            321,  # MAVLINK_MSG_ID_UAVCAN_NODE_INFO
            322,  # MAVLINK_MSG_ID_PARAM_EXT_REQUEST_READ
            323,  # MAVLINK_MSG_ID_PARAM_EXT_REQUEST_LIST
            324,  # MAVLINK_MSG_ID_PARAM_EXT_VALUE
            325,  # MAVLINK_MSG_ID_PARAM_EXT_SET
            326,  # MAVLINK_MSG_ID_PARAM_EXT_ACK
            327,  # MAVLINK_MSG_ID_FENCE_FETCH_POINT
            328,  # MAVLINK_MSG_ID_FENCE_STATUS
            329,  # MAVLINK_MSG_ID_AIS_VESSEL
            330,  # MAVLINK_MSG_ID_UAVCAN_NODE_STATUS
        }

        # Message type mapping
        self.message_types = {
            0: 'HEARTBEAT',
            1: 'SYS_STATUS',
            2: 'SYSTEM_TIME',
            4: 'PING',
            5: 'CHANGE_OPERATOR_CONTROL',
            6: 'CHANGE_OPERATOR_CONTROL_ACK',
            7: 'AUTH_KEY',
            11: 'SET_MODE',
            20: 'PARAM_REQUEST_READ',
            21: 'PARAM_REQUEST_LIST',
            22: 'PARAM_VALUE',
            23: 'PARAM_SET',
            24: 'GPS_RAW_INT',
            25: 'GPS_STATUS',
            26: 'SCALED_IMU',
            27: 'RAW_IMU',
            28: 'RAW_PRESSURE',
            29: 'SCALED_PRESSURE',
            30: 'ATTITUDE',
            31: 'ATTITUDE_QUATERNION',
            32: 'LOCAL_POSITION_NED',
            33: 'GLOBAL_POSITION_INT',
            34: 'RC_CHANNELS_SCALED',
            35: 'RC_CHANNELS_RAW',
            36: 'SERVO_OUTPUT_RAW',
            37: 'MISSION_REQUEST_PARTIAL_LIST',
            38: 'MISSION_WRITE_PARTIAL_LIST',
            39: 'MISSION_ITEM',
            40: 'MISSION_REQUEST',
            41: 'MISSION_SET_CURRENT',
            42: 'MISSION_CURRENT',
            43: 'MISSION_REQUEST_LIST',
            44: 'MISSION_COUNT',
            45: 'MISSION_CLEAR_ALL',
            46: 'MISSION_ITEM_REACHED',
            47: 'MISSION_ACK',
            48: 'SET_GPS_GLOBAL_ORIGIN',
            49: 'GPS_GLOBAL_ORIGIN',
            50: 'PARAM_MAP_RC',
            51: 'MISSION_REQUEST_INT',
            54: 'SAFETY_SET_ALLOWED_AREA',
            55: 'SAFETY_ALLOWED_AREA',
            61: 'ATT_POS_MOCAP',
            62: 'SET_ACTUATOR_CONTROL_TARGET',
            63: 'ACTUATOR_CONTROL_TARGET',
            64: 'ALTITUDE',
            65: 'RESOURCE_REQUEST',
            66: 'SCALED_PRESSURE2',
            67: 'ATT_POS_MOCAP',
            68: 'SET_ACTUATOR_CONTROL_TARGET',
            69: 'ACTUATOR_CONTROL_TARGET',
            70: 'ALTITUDE',
            71: 'RESOURCE_REQUEST',
            72: 'SCALED_PRESSURE3',
            73: 'FOLLOW_TARGET',
            74: 'CONTROL_SYSTEM_STATE',
            75: 'BATTERY_STATUS',
            76: 'AUTOPILOT_VERSION',
            77: 'LANDING_TARGET',
            78: 'FENCE_STATUS',
            79: 'ESTIMATOR_STATUS',
            80: 'WIND_COV',
            81: 'GPS_INPUT',
            82: 'GPS_RTCM_DATA',
            83: 'HIGH_LATENCY',
            84: 'HIGH_LATENCY2',
            85: 'VIBRATION',
            86: 'HOME_POSITION',
            87: 'SET_HOME_POSITION',
            88: 'MESSAGE_INTERVAL',
            89: 'EXTENDED_SYS_STATE',
            90: 'ADSB_VEHICLE',
            91: 'COLLISION',
            92: 'V2_EXTENSION',
            93: 'MEMORY_VECT',
            94: 'DEBUG_VECT',
            95: 'NAMED_VALUE_FLOAT',
            96: 'NAMED_VALUE_INT',
            97: 'STATUSTEXT',
            98: 'DEBUG',
            99: 'SETUP_SIGNING',
            100: 'BUTTON_CHANGE',
            101: 'PLAY_TUNE',
            102: 'CAMERA_INFORMATION',
            103: 'CAMERA_SETTINGS',
            104: 'STORAGE_INFORMATION',
            105: 'CAMERA_CAPTURE_STATUS',
            106: 'CAMERA_IMAGE_CAPTURED',
            107: 'FLIGHT_INFORMATION',
            108: 'MOUNT_ORIENTATION',
            109: 'LOGGING_DATA',
            110: 'LOGGING_DATA_ACKED',
            111: 'LOGGING_ACK',
            112: 'VIDEO_STREAM_INFORMATION',
            113: 'VIDEO_STREAM_STATUS',
            114: 'CAMERA_FOV_STATUS',
            115: 'CAMERA_TRACKING_IMAGE_STATUS',
            116: 'CAMERA_TRACKING_GEO_STATUS',
            117: 'GIMBAL_MANAGER_INFORMATION',
            118: 'GIMBAL_MANAGER_STATUS',
            119: 'GIMBAL_MANAGER_SET_ATTITUDE',
            120: 'GIMBAL_DEVICE_INFORMATION',
            121: 'GIMBAL_DEVICE_SET_ATTITUDE',
            122: 'GIMBAL_DEVICE_ATTITUDE_STATUS',
            123: 'AUTOPILOT_STATE_FOR_GIMBAL_DEVICE',
            124: 'GIMBAL_MANAGER_SET_PITCHYAW',
            125: 'GIMBAL_MANAGER_SET_MANUAL_CONTROL',
            126: 'ESC_INFO',
            127: 'ESC_STATUS',
            128: 'WIFI_CONFIG_AP',
            129: 'PROTOCOL_VERSION',
            130: 'AIS_VESSEL',
            131: 'UAVCAN_NODE_STATUS',
            132: 'UAVCAN_NODE_INFO',
            133: 'PARAM_EXT_REQUEST_READ',
            134: 'PARAM_EXT_REQUEST_LIST',
            135: 'PARAM_EXT_VALUE',
            136: 'PARAM_EXT_SET',
            137: 'PARAM_EXT_ACK',
            138: 'FENCE_FETCH_POINT',
            139: 'FENCE_STATUS',
            140: 'FENCE_POINT',
            141: 'FENCE_FETCH_POINT',
            142: 'FENCE_STATUS',
        }

    def process_buffer(self, buffer: bytes, stats: Dict) -> Tuple[bytes, List[MAVLinkMessage]]:
        """
        Process MAVLink messages in buffer, return remaining bytes and decoded messages.

        Args:
            buffer: Raw bytes from MAVLink stream
            stats: Statistics dictionary to update

        Returns:
            Tuple of (remaining_buffer, list_of_decoded_messages)
        """
        messages = []

        while len(buffer) >= 12:  # Minimum MAVLink v2 header size
            # Look for MAVLink start byte
            stx_index = buffer.find(MAVLINK_STX)
            if stx_index == -1:
                buffer = b''  # No start byte found, clear buffer
                break

            if stx_index > 0:
                buffer = buffer[stx_index:]  # Skip to start byte

            if len(buffer) < 12:
                break  # Not enough for header

            # Parse MAVLink v2 header
            try:
                header = struct.unpack('<BBBBBBBBB', buffer[:9])
                stx, payload_len, incompat_flags, compat_flags, seq, system_id, component_id, msg_id_low, msg_id_high = header

                msg_id = (msg_id_high << 16) | (buffer[9] << 8) | msg_id_low

                # Sanity check for message ID - filter out obviously corrupted IDs
                if msg_id > 10000 or msg_id < 0:
                    # Skip corrupted message, try next byte
                    buffer = buffer[1:]
                    continue

                total_msg_len = 12 + payload_len + 2  # Header + payload + checksum

                if len(buffer) < total_msg_len:
                    break  # Wait for complete message

                # Extract complete message
                raw_message = buffer[:total_msg_len]
                payload = buffer[10:10+payload_len] if payload_len > 0 else b''

                # Decode message
                message = self._decode_message(raw_message, msg_id, seq, system_id, component_id, payload, stats)
                if message:
                    messages.append(message)

                # Remove processed message from buffer
                buffer = buffer[total_msg_len:]

            except (struct.error, IndexError):
                # Invalid header, skip this byte
                buffer = buffer[1:]
                continue

        return buffer, messages

    def _decode_message(self, raw_bytes: bytes, msg_id: int, seq: int,
                       system_id: int, component_id: int, payload: bytes, stats: Dict) -> Optional[MAVLinkMessage]:
        """
        Decode a single MAVLink message.

        Args:
            raw_bytes: Complete raw MAVLink message bytes
            msg_id: Message ID
            seq: Sequence number
            system_id: System ID
            component_id: Component ID
            payload: Message payload bytes
            stats: Statistics dictionary to update

        Returns:
            Decoded MAVLinkMessage or None if message should be filtered
        """
        current_time = time.time()
        system_time = time.perf_counter()  # High precision timing

        msg_name = self.message_types.get(msg_id, f'UNKNOWN_{msg_id}')
        decoded_data = {}

        # Track GPS fix status from GPS_RAW_INT messages
        if msg_id == MAVLINK_MSG_ID_GPS_RAW_INT:
            decoded_data = self._decode_gps_raw_int(payload)
            # Update GPS fix status for navigation data filtering
            if decoded_data and 'fix_type' in decoded_data:
                old_fix_type = self.gps_fix_type
                self.gps_fix_type = decoded_data['fix_type']
                if old_fix_type != self.gps_fix_type:
                    fix_status = "SOLID" if self._is_gps_fix_solid() else "WEAK"
                    logger.debug(f"📡 GPS fix changed: {old_fix_type} → {self.gps_fix_type} ({fix_status})")

        # Decode motion messages with GPS fix filtering for navigation data
        elif msg_id in self.motion_messages:
            decoded_data = self._decode_motion_message(msg_id, payload)
            # Filter navigation data based on GPS fix status
            if self._is_navigation_message(msg_id) and not self._is_gps_fix_solid():
                # Clear navigation data when GPS fix is not solid
                logger.debug(f"⚠️  Filtering {msg_name} data - GPS fix type {self.gps_fix_type} (requires 3+ for 3D fix)")
                decoded_data = {}
        elif msg_id == MAVLINK_MSG_ID_HEARTBEAT:
            decoded_data = self._decode_heartbeat(payload)

        # Create message record
        message = MAVLinkMessage(
            timestamp=current_time,
            system_time=system_time,
            msg_id=msg_id,
            msg_name=msg_name,
            seq=seq,
            system_id=system_id,
            component_id=component_id,
            payload=payload,
            decoded_data=decoded_data,
            raw_bytes=raw_bytes
        )

        # Update statistics
        stats['total_messages'] += 1
        if msg_name not in stats['message_counts']:
            stats['message_counts'][msg_name] = 0
        stats['message_counts'][msg_name] += 1

        return message

    def _is_navigation_message(self, msg_id: int) -> bool:
        """Check if message contains navigation data that should be filtered by GPS fix."""
        return msg_id in {
            MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
            32,  # LOCAL_POSITION_NED
            33,  # GLOBAL_POSITION_INT
            87,  # POSITION_TARGET_GLOBAL_INT
        }

    def _is_gps_fix_solid(self) -> bool:
        """Check if GPS fix is solid enough for navigation data."""
        return self.gps_fix_type >= 3  # 3D fix or better

    def _decode_gps_raw_int(self, payload: bytes) -> Dict:
        """Decode GPS_RAW_INT message."""
        if len(payload) < 52:
            return {}

        try:
            # Unpack GPS_RAW_INT fields
            fields = struct.unpack('<QiiiHHHHBBI', payload[:52])
            time_usec, lat, lon, alt, eph, epv, vel, cog, fix_type, satellites_visible, alt_ellipsoid = fields

            return {
                'time_usec': time_usec,
                'lat_deg': lat / 1e7,
                'lon_deg': lon / 1e7,
                'alt_m': alt / 1000,
                'eph': eph,
                'epv': epv,
                'vel_m_s': vel / 100,
                'cog_deg': cog / 100,
                'fix_type': fix_type,
                'satellites_visible': satellites_visible,
                'alt_ellipsoid': alt_ellipsoid / 1000
            }
        except struct.error:
            return {}

    def _decode_motion_message(self, msg_id: int, payload: bytes) -> Dict:
        """Decode motion-related messages (position, attitude, etc.)."""
        try:
            if msg_id == MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
                return self._decode_global_position_int(payload)
            elif msg_id == MAVLINK_MSG_ID_ATTITUDE:
                return self._decode_attitude(payload)
            elif msg_id == MAVLINK_MSG_ID_ATTITUDE_QUATERNION:
                return self._decode_attitude_quaternion(payload)
            # Add more decoders as needed
        except (struct.error, IndexError):
            pass
        return {}

    def _decode_global_position_int(self, payload: bytes) -> Dict:
        """Decode GLOBAL_POSITION_INT message."""
        if len(payload) < 28:
            return {}

        fields = struct.unpack('<iiiHHHHii', payload[:28])
        time_boot_ms, lat, lon, alt, relative_alt, vx, vy, vz, hdg = fields

        return {
            'time_boot_ms': time_boot_ms,
            'lat_deg': lat / 1e7,
            'lon_deg': lon / 1e7,
            'alt_m': alt / 1000,
            'relative_alt_m': relative_alt / 1000,
            'vx_m_s': vx / 100,
            'vy_m_s': vy / 100,
            'vz_m_s': vz / 100,
            'hdg_deg': hdg / 100
        }

    def _decode_attitude(self, payload: bytes) -> Dict:
        """Decode ATTITUDE message."""
        if len(payload) < 28:
            return {}

        fields = struct.unpack('<Iffffff', payload[:28])
        time_boot_ms, roll, pitch, yaw, rollspeed, pitchspeed, yawspeed = fields

        return {
            'time_boot_ms': time_boot_ms,
            'roll_rad': roll,
            'pitch_rad': pitch,
            'yaw_rad': yaw,
            'rollspeed_rad_s': rollspeed,
            'pitchspeed_rad_s': pitchspeed,
            'yawspeed_rad_s': yawspeed
        }

    def _decode_attitude_quaternion(self, payload: bytes) -> Dict:
        """Decode ATTITUDE_QUATERNION message."""
        if len(payload) < 32:
            return {}

        fields = struct.unpack('<Iffffffffff', payload[:32])
        time_boot_ms, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed, repr_offset_q = fields[:9]

        return {
            'time_boot_ms': time_boot_ms,
            'q1': q1,
            'q2': q2,
            'q3': q3,
            'q4': q4,
            'rollspeed_rad_s': rollspeed,
            'pitchspeed_rad_s': pitchspeed,
            'yawspeed_rad_s': yawspeed,
            'repr_offset_q': repr_offset_q
        }

    def _decode_heartbeat(self, payload: bytes) -> Dict:
        """Decode HEARTBEAT message."""
        if len(payload) < 9:
            return {}

        fields = struct.unpack('<IBBHHHH', payload[:9])
        custom_mode, type_, autopilot, base_mode, system_status, mavlink_version = fields[:6]

        return {
            'custom_mode': custom_mode,
            'type': type_,
            'autopilot': autopilot,
            'base_mode': base_mode,
            'system_status': system_status,
            'mavlink_version': mavlink_version
        }

