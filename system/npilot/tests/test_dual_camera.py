import os
import socket
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from openpilot.system.npilot import camera40, camerad


class TestDualCamera(unittest.TestCase):
  def test_old_rom(self):
    with tempfile.TemporaryDirectory() as tmp, patch.object(camera40, 'ROM_MARKER', tmp+'/protocol'), \
         patch.object(camerad, 'connect_dual') as connect, patch.object(camerad, 'cloudlog'):
      camerad.main()
      connect.assert_not_called()
      with open(camera40.ROM_MARKER, 'w'):
        self.assertTrue(camera40.rom_supports_camera40())

  def test_service_down_retries_only_dual(self):
    with patch.object(camerad, 'rom_supports_camera40', return_value=True), patch.object(camerad, 'set_core_affinity'), \
         patch.object(camerad.messaging, 'PubMaster'), patch.object(camerad.time, 'sleep') as sleep, \
         patch.object(camerad, 'connect_dual', side_effect=[None, StopIteration]) as connect, self.assertRaises(StopIteration):
      camerad.main()
    self.assertEqual(connect.call_count, 2)
    sleep.assert_called_once_with(camerad.RETRY_S)

  def test_missing_socket(self):
    with patch.object(camerad, 'DUAL_SOCKET', f'\0npilot-missing-{os.getpid()}'.encode()):
      self.assertIsNone(camerad.connect_dual())

  def test_late_first_pair(self):
    # Replay the measured 36.1 ms offset after the 75 ms road deadline.
    main_event = (SimpleNamespace(data='road'), 1)
    wide_event = (SimpleNamespace(data='wide'), 1)
    for batches, available in [([[main_event, wide_event]], True), ([[main_event], [wide_event]], True),
                               ([[main_event], [main_event, wide_event]], True), ([[main_event], []], False)]:
      with self.subTest(batches=batches):
        road, wide = Mock(), Mock()
        for bridge in (road, wide):
          bridge.fds = [1] * 45
          bridge.layout = (1920, 1440, 4620288, 2048, 3145728)
          bridge.focal_length = 1428.
        sof = 1_000_000_000
        road.recv_frame.return_value = (3, 0, sof, sof, 0, 0, 0)
        wide.recv_frame.return_value = (5, 0, sof+36_100_371, sof+36_100_371, 0, 0, 0)
        selector, vipc = Mock(), Mock()
        selector.select.side_effect = batches
        road.retire.side_effect = StopIteration
        with patch.object(camerad, 'set_core_affinity'), patch.object(camerad, 'write_focal_length'), \
             patch.object(camerad.messaging, 'PubMaster'), patch.object(camerad, 'cloudlog'), \
             patch.object(camerad, 'rom_supports_camera40', return_value=True), patch.object(camerad.time, 'sleep') as sleep, \
             patch.object(camerad, 'connect_dual', side_effect=[(road, wide), StopIteration]) as connect, \
             patch.object(camerad.selectors, 'DefaultSelector', return_value=selector), \
             patch.object(camerad, 'create_server', return_value=vipc), \
             patch.object(camerad.time, 'clock_gettime_ns', return_value=sof+85_000_000), self.assertRaises(StopIteration):
          camerad.main()
        if available:
          connect.assert_called_once_with()
          sleep.assert_not_called()
          self.assertEqual([call.args[1] for call in vipc.send_buffer.call_args_list], [3, 5])
        else:
          self.assertEqual(connect.call_count, 2)
          sleep.assert_called_once_with(camerad.RETRY_S)
          vipc.send_buffer.assert_not_called()
        if len(batches) > 1:
          self.assertEqual(selector.select.call_args.kwargs['timeout'], 0.)
        road.close.assert_called_once()
        wide.close.assert_called_once()

  def test_rejected_session_closes_both_sockets(self):
    main, server = socket.socketpair()
    wide, peer = socket.socketpair()
    with main, server, wide, peer:
      socket.send_fds(server, [b'W'], [wide.fileno()])
      wide.close()
      server.shutdown(socket.SHUT_WR)
      real_socket = socket.socket
      def factory(*args, **kwargs):
        return real_socket(**kwargs) if 'fileno' in kwargs else main

      with patch.object(real_socket, 'connect'), patch.object(real_socket, 'getsockopt', return_value=bytes(12)), \
           patch.object(socket, 'socket', side_effect=factory):
        self.assertIsNone(camerad.connect_dual())
      self.assertEqual(server.recv(2), b'40')
      self.assertEqual(server.recv(1), b'')
      peer.settimeout(1)
      self.assertEqual(peer.recv(1), b'')
