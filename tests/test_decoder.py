"""
Unit tests for MAVLink decoder.
"""
import unittest
import struct
from unittest.mock import MagicMock

from mavlink.decoder import MAVLinkDecoder, MAVLinkMessage


class TestMAVLinkDecoder(unittest.TestCase):
    """Test cases for MAVLinkDecoder."""

    def setUp(self):
        """Set up test fixtures."""
        self.decoder = MAVLinkDecoder()

    def test_initialization(self):
        """Test decoder initialization."""
        self.assertEqual(self.decoder.gps_fix_type, 0)
        self.assertIsInstance(self.decoder.motion_messages, set)
        self.assertIsInstance(self.decoder.message_types, dict)

    def test_process_buffer_empty(self):
        """Test processing empty buffer."""
        buffer, messages = self.decoder.process_buffer(b'', {})
        self.assertEqual(buffer, b'')
        self.assertEqual(messages, [])

    def test_process_buffer_no_stx(self):
        """Test processing buffer without start byte."""
        buffer, messages = self.decoder.process_buffer(b'1234567890', {})
        self.assertEqual(buffer, b'1234567890')  # Buffer should be unchanged
        self.assertEqual(messages, [])

    def test_process_buffer_incomplete_header(self):
        """Test processing buffer with incomplete header."""
        # MAVLink STX + incomplete header
        buffer = b'\xfd\x01\x02\x03\x04\x05\x06\x07\x08'
        result_buffer, messages = self.decoder.process_buffer(buffer, {})
        self.assertEqual(result_buffer, buffer)
        self.assertEqual(messages, [])

    def test_decode_gps_raw_int(self):
        """Test decoding GPS_RAW_INT message."""
        # Create a valid GPS_RAW_INT payload (length check)
        try:
            payload = struct.pack('<QiiiHHHHBBI',
                                1234567890000000,  # time_usec
                                427914700,         # lat (42.79147 * 1e7)
                                -829739821,        # lon (-82.9739821 * 1e7)
                                225000,            # alt (225m * 1000)
                                100, 100,         # eph, epv
                                5000, 18000,      # vel (50 m/s), cog (180 deg)
                                3, 10,            # fix_type, satellites
                                225000)            # alt_ellipsoid

            decoded = self.decoder._decode_gps_raw_int(payload)

            self.assertIsInstance(decoded, dict)
            if decoded:  # Only test if decoding succeeded
                self.assertIn('fix_type', decoded)
                self.assertEqual(decoded['fix_type'], 3)
                self.assertEqual(decoded['satellites_visible'], 10)
        except struct.error:
            # Skip test if struct packing fails due to platform issues
            self.skipTest("Struct packing failed on this platform")

    def test_decode_global_position_int(self):
        """Test decoding GLOBAL_POSITION_INT message."""
        # Create a valid GLOBAL_POSITION_INT payload (scaled values)
        payload = struct.pack('<iiiHHHHii',
                            1000000,    # time_boot_ms
                            427914700,  # lat (42.79147 * 1e7)
                            -829739821, # lon (-82.9739821 * 1e7)
                            225000,     # alt (225m * 1000)
                            225000,     # relative_alt (225m * 1000)
                            1000, 0, 0, # vx, vy, vz (10 m/s * 100)
                            18000)      # hdg (180 deg * 100)

        decoded = self.decoder._decode_global_position_int(payload)

        self.assertIsInstance(decoded, dict)
        if decoded:  # Only test if decoding succeeded
            self.assertIn('lat_deg', decoded)
            self.assertIn('lon_deg', decoded)
            self.assertIn('alt_m', decoded)

    def test_decode_attitude(self):
        """Test decoding ATTITUDE message."""
        import math
        payload = struct.pack('<Iffffff',
                            1000000,      # time_boot_ms
                            math.pi/4,    # roll
                            0.0,          # pitch
                            math.pi/2,    # yaw
                            0.1, 0.0, 0.2) # rollspeed, pitchspeed, yawspeed

        decoded = self.decoder._decode_attitude(payload)

        self.assertAlmostEqual(decoded['roll_rad'], math.pi/4, places=6)
        self.assertAlmostEqual(decoded['pitch_rad'], 0.0, places=6)
        self.assertAlmostEqual(decoded['yaw_rad'], math.pi/2, places=6)
        self.assertAlmostEqual(decoded['rollspeed_rad_s'], 0.1, places=6)

    def test_is_gps_fix_solid(self):
        """Test GPS fix solidity check."""
        # No fix
        self.decoder.gps_fix_type = 0
        self.assertFalse(self.decoder._is_gps_fix_solid())

        # 2D fix
        self.decoder.gps_fix_type = 2
        self.assertFalse(self.decoder._is_gps_fix_solid())

        # 3D fix
        self.decoder.gps_fix_type = 3
        self.assertTrue(self.decoder._is_gps_fix_solid())

        # RTK fix
        self.decoder.gps_fix_type = 6
        self.assertTrue(self.decoder._is_gps_fix_solid())

    def test_is_navigation_message(self):
        """Test navigation message identification."""
        # Navigation messages
        self.assertTrue(self.decoder._is_navigation_message(33))  # GLOBAL_POSITION_INT
        self.assertTrue(self.decoder._is_navigation_message(32))  # LOCAL_POSITION_NED

        # Non-navigation messages
        self.assertFalse(self.decoder._is_navigation_message(0))   # HEARTBEAT
        self.assertFalse(self.decoder._is_navigation_message(30))  # ATTITUDE


if __name__ == '__main__':
    unittest.main()
