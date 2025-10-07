"""
Unit tests for CLI configuration validation.
"""
import unittest
from unittest.mock import patch

from cli import AppConfig, validate_config


class TestCLIValidation(unittest.TestCase):
    """Test cases for CLI configuration validation."""

    def test_valid_config(self):
        """Test validation of a valid configuration."""
        config = AppConfig(
            proxy=False, local=True,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="127.0.0.1", port=3000, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        # Should not raise an exception
        with patch('logging.getLogger') as mock_logger:
            validate_config(config)
            mock_logger.return_value.info.assert_called_with("✅ Configuration validation passed")

    def test_proxy_requires_ip_port(self):
        """Test that proxy mode requires IP and port."""
        config = AppConfig(
            proxy=True, local=False,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="", port=0, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("--proxy requires --ip and --port", str(cm.exception))

    def test_invalid_latitude(self):
        """Test validation of invalid latitude."""
        config = AppConfig(
            proxy=False, local=True,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="127.0.0.1", port=3000, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=91.0, lon=-82.973982, alt=225.0, yaw=360.0,  # Invalid lat
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("Latitude 91.0 is out of valid range", str(cm.exception))

    def test_invalid_longitude(self):
        """Test validation of invalid longitude."""
        config = AppConfig(
            proxy=False, local=True,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="127.0.0.1", port=3000, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=181.0, alt=225.0, yaw=360.0,  # Invalid lon
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("Longitude 181.0 is out of valid range", str(cm.exception))

    def test_invalid_sysid(self):
        """Test validation of invalid system ID."""
        config = AppConfig(
            proxy=False, local=True,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="127.0.0.1", port=3000, sysid=0,  # Invalid sysid
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("System ID 0 must be between 1 and 255", str(cm.exception))

    def test_invalid_port(self):
        """Test validation of invalid port."""
        config = AppConfig(
            proxy=True, local=False,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="127.0.0.1", port=70000, sysid=1,  # Invalid port
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("Port 70000 is out of valid range", str(cm.exception))

    def test_multiple_vehicle_types(self):
        """Test validation prevents multiple vehicle types."""
        config = AppConfig(
            proxy=False, local=True,
            vehicle_plane=True, vehicle_copter=True, vehicle_rover=False, vehicle_sub=False,  # Multiple vehicles
            ip="127.0.0.1", port=3000, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("Cannot specify multiple vehicle types", str(cm.exception))

    def test_negative_duration(self):
        """Test validation of negative duration."""
        config = AppConfig(
            proxy=False, local=True,
            vehicle_plane=True, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,
            ip="127.0.0.1", port=3000, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=-5.0, verbose=False, foreground=True, no_foreground=False  # Negative duration
        )

        with self.assertRaises(ValueError) as cm:
            validate_config(config)
        self.assertIn("Duration -5.0 must be positive", str(cm.exception))

    def test_default_to_local(self):
        """Test that config defaults to local mode."""
        config = AppConfig(
            proxy=False, local=False,  # Neither specified
            vehicle_plane=False, vehicle_copter=False, vehicle_rover=False, vehicle_sub=False,  # No vehicle
            ip="127.0.0.1", port=3000, sysid=1,
            binary_path="SITLBinaries", param_path="SITLBinaries/Parameters",
            lat=42.79147, lon=-82.973982, alt=225.0, yaw=360.0,
            startloc=None, parm="plane.parm", mission=None,
            autostart=False, terminate=False, navonly=False,
            duration=None, verbose=False, foreground=True, no_foreground=False
        )

        with patch('logging.getLogger') as mock_logger:
            validate_config(config)
            # Should have set defaults
            self.assertTrue(config.local)
            self.assertTrue(config.vehicle_plane)
            mock_logger.return_value.info.assert_called_with("✅ Configuration validation passed")


if __name__ == '__main__':
    unittest.main()

