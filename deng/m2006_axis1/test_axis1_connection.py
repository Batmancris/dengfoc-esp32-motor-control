"""USB discovery regression tests without connecting to hardware."""

from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import usb.core
import m2006_axis1_control as control


def device(address, native=False, broken=False):
    def configuration():
        if broken:
            raise usb.core.USBError('control transfer failed')
        return [NS(bInterfaceClass=0 if native else 10,
                   bInterfaceSubClass=1 if native else 0)]
    return NS(idVendor=0x1209, idProduct=0x0D32, bus=0, address=address,
              get_active_configuration=configuration)


class ConnectionTests(unittest.TestCase):
    def connect_with(self, devices, result):
        calls = []

        def legacy_find(path='usb', timeout=None):
            calls.append((path, timeout))
            return result

        with patch.object(usb.core, 'find', return_value=devices), \
                patch.object(control.odrive, 'find_any', legacy_find):
            connected = control.connect_device(timeout_s=2)
        return connected, calls

    def test_broken_cdc_does_not_hide_native(self):
        expected = object()
        connected, calls = self.connect_with(
            [device(1, broken=True), device(2, native=True)], expected)
        self.assertIs(connected, expected)
        self.assertEqual(calls, [('usb:0:2', 2)])

    def test_cdc_is_not_selected(self):
        _, calls = self.connect_with([device(1), device(2, native=True)], object())
        self.assertEqual(calls, [('usb:0:2', 2)])

    def test_all_unreadable_is_a_clear_connection_failure(self):
        with self.assertRaisesRegex(RuntimeError, '0:1, 0:2'):
            self.connect_with([device(1, broken=True), device(2, broken=True)], None)

    def test_no_device_does_not_claim_interfaces_are_unreadable(self):
        with self.assertRaisesRegex(RuntimeError, 'Native USB'):
            self.connect_with([], None)

    def test_discovery_timeout_is_reported(self):
        with self.assertRaisesRegex(RuntimeError, '2'):
            self.connect_with([device(2, native=True)], None)


if __name__ == '__main__':
    unittest.main()
