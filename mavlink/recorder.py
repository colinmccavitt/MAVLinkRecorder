"""
MAVLink recording and file output.
Handles saving messages to CSV and JSON formats with filtering.
"""
import csv
import json
import logging
import os
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

from .decoder import MAVLinkMessage

logger = logging.getLogger(__name__)


class MAVLinkRecorder:
    """
    Handles recording MAVLink messages to files.

    Supports:
    - Raw JSON dumps of all messages
    - Filtered CSV files by message type
    - Statistics tracking and reporting
    """

    def __init__(self, output_dir: str = "logs"):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(exist_ok=True)

        # Statistics tracking
        self.stats = {
            'start_time': 0,
            'total_messages': 0,
            'bytes_received': 0,
            'message_counts': {},
            'filtered_files': {}
        }

        # Message storage
        self.messages: List[MAVLinkMessage] = []

        # Timestamp when recording started
        self.recording_start_time = None

    def start_recording(self):
        """Initialize recording state."""
        self.recording_start_time = datetime.now()
        self.stats['start_time'] = self.recording_start_time.timestamp()
        logger.info(f"🎯 Started MAVLink recording at {self.recording_start_time}")

    def add_message(self, message: MAVLinkMessage):
        """Add a message to the recording."""
        self.messages.append(message)

    def update_stats(self, messages: List[MAVLinkMessage], bytes_received: int):
        """Update recording statistics."""
        self.stats['total_messages'] += len(messages)
        self.stats['bytes_received'] += bytes_received

        for message in messages:
            msg_name = message.msg_name
            if msg_name not in self.stats['message_counts']:
                self.stats['message_counts'][msg_name] = 0
            self.stats['message_counts'][msg_name] += 1

    def save_recordings(self, mode: str = "LOCAL") -> Dict[str, str]:
        """
        Save all recordings to files.

        Args:
            mode: Recording mode identifier (e.g., "LOCAL", "PROXY")

        Returns:
            Dictionary mapping file types to file paths
        """
        timestamp = self.recording_start_time.strftime("%Y%m%d_%H%M%S")
        saved_files = {}

        # Save raw MAVLink data
        raw_file = self._save_raw_data(timestamp, mode)
        if raw_file:
            saved_files['raw'] = raw_file

        # Save filtered recordings
        filtered_files = self._save_filtered_recordings(timestamp, mode)
        saved_files.update(filtered_files)

        return saved_files

    def _save_raw_data(self, timestamp: str, mode: str) -> Optional[str]:
        """Save raw MAVLink messages as JSON."""
        try:
            filename = f"mavlink_raw_data_{mode.lower()}_{timestamp}.json"
            filepath = self.output_dir / filename

            # Convert messages to serializable format
            raw_data = []
            for msg in self.messages:
                msg_dict = {
                    'timestamp': msg.timestamp,
                    'system_time': msg.system_time,
                    'msg_id': msg.msg_id,
                    'msg_name': msg.msg_name,
                    'seq': msg.seq,
                    'system_id': msg.system_id,
                    'component_id': msg.component_id,
                    'decoded_data': msg.decoded_data,
                    'raw_bytes_hex': msg.raw_bytes.hex()
                }
                raw_data.append(msg_dict)

            with open(filepath, 'w') as f:
                json.dump(raw_data, f, indent=2)

            logger.info(f"💾 Raw MAVLink data saved: {filepath}")
            return str(filepath)

        except Exception as e:
            logger.error(f"❌ Failed to save raw data: {e}")
            return None

    def _save_filtered_recordings(self, timestamp: str, mode: str) -> Dict[str, str]:
        """Save filtered recordings organized by message type."""
        filtered_dir = self.output_dir / "filtered"
        filtered_dir.mkdir(exist_ok=True)

        saved_files = {}
        messages_by_type = self._group_messages_by_type()

        for msg_type, messages in messages_by_type.items():
            if not messages:
                continue

            try:
                filename = f"{msg_type}_{mode.lower()}_{timestamp}.csv"
                filepath = filtered_dir / msg_type / filename
                filepath.parent.mkdir(exist_ok=True)

                self._save_message_csv(filepath, messages, msg_type)
                saved_files[msg_type] = str(filepath)

                logger.info(f"📁 {msg_type}: {len(messages)} messages → {filepath}")

            except Exception as e:
                logger.error(f"❌ Failed to save {msg_type}: {e}")

        logger.info(f"📂 Filtered recordings saved: {len(saved_files)} message types in {filtered_dir}")
        return saved_files

    def _group_messages_by_type(self) -> Dict[str, List[MAVLinkMessage]]:
        """Group messages by their type."""
        grouped = {}
        for msg in self.messages:
            msg_type = msg.msg_name
            if msg_type not in grouped:
                grouped[msg_type] = []
            grouped[msg_type].append(msg)
        return grouped

    def _save_message_csv(self, filepath: Path, messages: List[MAVLinkMessage], msg_type: str):
        """Save messages of a specific type to CSV."""
        with open(filepath, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)

            # Write header
            header = self._get_csv_header(msg_type)
            writer.writerow(header)

            # Write message data
            for msg in messages:
                time_since_start_ms = (msg.timestamp - self.stats['start_time']) * 1000  # ms
                row = [
                    msg.timestamp,
                    msg.system_time,
                    msg.msg_id,
                    msg.msg_name,
                    msg.seq,
                    msg.system_id,
                    msg.component_id,
                    time_since_start_ms
                ]

                # Add decoded data fields
                if msg.decoded_data:
                    row.extend(self._format_decoded_data(msg.decoded_data, msg_type))

                writer.writerow(row)

    def _get_csv_header(self, msg_type: str) -> List[str]:
        """Get CSV header for a message type."""
        base_header = [
            'timestamp',
            'system_time',
            'msg_id',
            'msg_name',
            'seq',
            'system_id',
            'component_id',
            'time_since_start_ms'
        ]

        # Add specific fields based on message type
        if msg_type == 'GLOBAL_POSITION_INT':
            base_header.extend([
                'lat_deg', 'lon_deg', 'alt_m', 'relative_alt_m',
                'vx_m_s', 'vy_m_s', 'vz_m_s', 'hdg_deg'
            ])
        elif msg_type == 'ATTITUDE':
            base_header.extend([
                'roll_rad', 'pitch_rad', 'yaw_rad',
                'rollspeed_rad_s', 'pitchspeed_rad_s', 'yawspeed_rad_s'
            ])
        elif msg_type == 'ATTITUDE_QUATERNION':
            base_header.extend([
                'q1', 'q2', 'q3', 'q4',
                'rollspeed_rad_s', 'pitchspeed_rad_s', 'yawspeed_rad_s'
            ])
        elif msg_type == 'GPS_RAW_INT':
            base_header.extend([
                'lat_deg', 'lon_deg', 'alt_m', 'eph', 'epv', 'vel_m_s', 'cog_deg',
                'fix_type', 'satellites_visible', 'alt_ellipsoid'
            ])
        elif msg_type == 'HEARTBEAT':
            base_header.extend([
                'custom_mode', 'type', 'autopilot', 'base_mode', 'system_status', 'mavlink_version'
            ])

        return base_header

    def _format_decoded_data(self, decoded_data: Dict, msg_type: str) -> List:
        """Format decoded data for CSV output."""
        if not decoded_data:
            return []

        try:
            if msg_type == 'GLOBAL_POSITION_INT':
                return [
                    decoded_data.get('lat_deg', ''),
                    decoded_data.get('lon_deg', ''),
                    decoded_data.get('alt_m', ''),
                    decoded_data.get('relative_alt_m', ''),
                    decoded_data.get('vx_m_s', ''),
                    decoded_data.get('vy_m_s', ''),
                    decoded_data.get('vz_m_s', ''),
                    decoded_data.get('hdg_deg', '')
                ]
            elif msg_type == 'ATTITUDE':
                return [
                    decoded_data.get('roll_rad', ''),
                    decoded_data.get('pitch_rad', ''),
                    decoded_data.get('yaw_rad', ''),
                    decoded_data.get('rollspeed_rad_s', ''),
                    decoded_data.get('pitchspeed_rad_s', ''),
                    decoded_data.get('yawspeed_rad_s', '')
                ]
            elif msg_type == 'ATTITUDE_QUATERNION':
                return [
                    decoded_data.get('q1', ''),
                    decoded_data.get('q2', ''),
                    decoded_data.get('q3', ''),
                    decoded_data.get('q4', ''),
                    decoded_data.get('rollspeed_rad_s', ''),
                    decoded_data.get('pitchspeed_rad_s', ''),
                    decoded_data.get('yawspeed_rad_s', '')
                ]
            elif msg_type == 'GPS_RAW_INT':
                return [
                    decoded_data.get('lat_deg', ''),
                    decoded_data.get('lon_deg', ''),
                    decoded_data.get('alt_m', ''),
                    decoded_data.get('eph', ''),
                    decoded_data.get('epv', ''),
                    decoded_data.get('vel_m_s', ''),
                    decoded_data.get('cog_deg', ''),
                    decoded_data.get('fix_type', ''),
                    decoded_data.get('satellites_visible', ''),
                    decoded_data.get('alt_ellipsoid', '')
                ]
            elif msg_type == 'HEARTBEAT':
                return [
                    decoded_data.get('custom_mode', ''),
                    decoded_data.get('type', ''),
                    decoded_data.get('autopilot', ''),
                    decoded_data.get('base_mode', ''),
                    decoded_data.get('system_status', ''),
                    decoded_data.get('mavlink_version', '')
                ]
        except (KeyError, TypeError):
            pass

        return []

    def get_recording_stats(self) -> Dict:
        """Get recording statistics."""
        duration = time.time() - self.stats['start_time'] if self.stats['start_time'] else 0

        return {
            'duration_seconds': duration,
            'total_messages': self.stats['total_messages'],
            'bytes_received': self.stats['bytes_received'],
            'overall_rate_hz': self.stats['total_messages'] / duration if duration > 0 else 0,
            'data_rate_kb_s': (self.stats['bytes_received'] / 1024) / duration if duration > 0 else 0,
            'message_types': len(self.stats['message_counts']),
            'message_counts': self.stats['message_counts']
        }

    def print_final_stats(self, mode: str = "LOCAL"):
        """Print final recording statistics."""
        stats = self.get_recording_stats()

        logger.info("=" * 60)
        logger.info("🎯 MAVLink Data Recording Complete!")
        logger.info("=" * 60)
        logger.info(f"⏱️  Duration: {stats['duration_seconds']:.1f} seconds")
        logger.info(f"📨 Total Messages: {stats['total_messages']}")
        logger.info(f"📊 Overall Rate: {stats['overall_rate_hz']:.1f} msg/s")
        logger.info(f"🌐 Data Rate: {stats['data_rate_kb_s']:.1f} KB/s")

        if stats['message_counts']:
            logger.info("📊 Message Rates by Type:")
            # Sort by frequency
            sorted_counts = sorted(stats['message_counts'].items(), key=lambda x: x[1], reverse=True)
            for msg_type, count in sorted_counts:
                rate_hz = count / stats['duration_seconds'] if stats['duration_seconds'] > 0 else 0
                logger.info(f"    {msg_type}: {rate_hz:.1f} Hz ({count} total)")

        logger.info("=" * 60)
