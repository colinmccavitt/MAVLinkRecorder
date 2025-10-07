"""
MAVLink message filtering and rate control.
Handles dynamic message interval configuration and filtering.
"""
import asyncio
import logging
from typing import Dict, List, Set

logger = logging.getLogger(__name__)


class MAVLinkMessageFilter:
    """
    Handles MAVLink message filtering and rate control.

    Supports configuring message intervals to reduce traffic and focus
    on navigation-critical messages when GPS fix is solid.
    """

    def __init__(self):
        # Messages to keep with their target intervals (ms)
        self.keep_messages = {
            'GLOBAL_POSITION_INT': 20,   # main positional data (50Hz)
            'ATTITUDE': 30,              # attitude data (33Hz)
            'ATTITUDE_QUATERNION': 30,   # quaternion attitude (33Hz)
        }

        # Messages to blacklist (disable completely)
        self.blacklist_messages = [
            # General sensors & IMU
            'SCALED_IMU', 'SCALED_IMU2', 'SCALED_IMU3',
            'RAW_IMU', 'HIGHRES_IMU', 'SCALED_PRESSURE', 'VIBRATION',
            'POWER_STATUS', 'SIMSTATE', 'AHRS', 'AHRS2',

            # RC and actuator outputs
            'RC_CHANNELS', 'SERVO_OUTPUT_RAW',

            # System, status, fence, mission, etc.
            'SYS_STATUS', 'HEARTBEAT',  # you can't actually disable HEARTBEAT, but list for clarity
            'STATUSTEXT', 'MEMINFO', 'MISSION_CURRENT',
            'MISSION_ITEM_INT', 'FENCE_STATUS', 'FENCE_FETCH_POINT',
            'HOME_POSITION', 'SYSTEM_TIME', 'VFR_HUD', 'NAV_CONTROLLER_OUTPUT',

            # Distance / sensors / environment
            'DISTANCE_SENSOR', 'GPS_RAW_INT', 'GPS2_RAW',
            'GLOBAL_VISION_POSITION_ESTIMATE', 'VISION_POSITION_ESTIMATE',

            # Covariance / extended position
            'LOCAL_POSITION_NED_COV', 'GLOBAL_POSITION_INT_COV',

            # ArduPilot-specific or secondary
            'ESTIMATOR_STATUS', 'WIND_COV', 'AIRSPEED_AUTOCAL',

            # Any leftover chatter not needed for visualization
            'PARAM_VALUE', 'COMMAND_ACK', 'BATTERY_STATUS',
            'CURRENT_WAYPOINT', 'MISSION_ITEM_REACHED',
        ]

        # UNKNOWN messages by numeric ID
        self.unknown_ids = [16, 49, 55, 60, 93, 111, 121, 133, 140, 158, 193, 205, 224, 234, 252, 512, 5376, 6912, 8192]

        # Message ID to name mapping cache
        self._message_id_cache: Dict[int, str] = {}

    def configure_message_filtering(self, mav_connection, enable_navonly: bool = True) -> None:
        """
        Configure MAVLink message intervals to reduce traffic.

        Args:
            mav_connection: MAVLink connection object with mav attribute
            enable_navonly: Whether to enable navigation-only filtering
        """
        if not enable_navonly:
            logger.info("🔇 Navigation-only filtering disabled - keeping all messages")
            return

        logger.info("🔇 Configuring message intervals to reduce traffic...")

        disabled_count = 0
        enabled_count = 0

        # Disable blacklisted messages (interval = -1)
        for msg_name in self.blacklist_messages:
            if self._disable_message(mav_connection, msg_name):
                disabled_count += 1

        # Disable UNKNOWN message IDs by numeric ID
        for msg_id in self.unknown_ids:
            if self._set_message_interval(mav_connection, msg_id, -1):
                disabled_count += 1

        # Set intervals for kept messages
        for msg_name, interval_ms in self.keep_messages.items():
            if self._enable_message(mav_connection, msg_name, interval_ms):
                enabled_count += 1

        logger.info(f"✅ Message filtering configured: {enabled_count} enabled, {disabled_count} disabled")

    def _disable_message(self, mav_connection, msg_name: str) -> bool:
        """Disable a message by setting interval to -1."""
        try:
            msg_id = getattr(mav_connection.mavlink, f'MAVLINK_MSG_ID_{msg_name}', None)
            if msg_id is not None:
                return self._set_message_interval(mav_connection, msg_id, -1)
        except Exception as e:
            logger.debug(f"Could not disable {msg_name}: {e}")
        return False

    def _enable_message(self, mav_connection, msg_name: str, interval_ms: int) -> bool:
        """Enable a message with specific interval."""
        try:
            msg_id = getattr(mav_connection.mavlink, f'MAVLINK_MSG_ID_{msg_name}', None)
            if msg_id is not None:
                # Convert Hz to microseconds (interval_ms * 1000)
                interval_us = interval_ms * 1000
                return self._set_message_interval(mav_connection, msg_id, interval_us)
        except Exception as e:
            logger.debug(f"Could not set interval for {msg_name}: {e}")
        return False

    def _set_message_interval(self, mav_connection, msg_id: int, interval_us: int) -> bool:
        """
        Set message interval using MAV_CMD_SET_MESSAGE_INTERVAL.

        Args:
            mav_connection: MAVLink connection object
            msg_id: Message ID
            interval_us: Interval in microseconds (-1 to disable)

        Returns:
            True if command sent successfully
        """
        try:
            mav_connection.mav.command_long_send(
                mav_connection.target_system, mav_connection.target_component,
                mav_connection.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, interval_us, 0, 0, 0, 0, 0)
            return True
        except Exception as e:
            logger.debug(f"Could not set interval for message ID {msg_id}: {e}")
            return False

    async def configure_filtering_async(self, mav_connection, enable_navonly: bool = True) -> None:
        """
        Asynchronous wrapper for configure_message_filtering.

        Args:
            mav_connection: MAVLink connection object
            enable_navonly: Whether to enable navigation-only filtering
        """
        # Run in thread pool since MAVLink operations may block
        loop = asyncio.get_event_loop()
        await loop.run_in_executor(None, self.configure_message_filtering, mav_connection, enable_navonly)

