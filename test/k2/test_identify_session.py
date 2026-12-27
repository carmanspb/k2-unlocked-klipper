# MCU identification retries across serial disconnects.
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest import mock


KLIPPY = Path(__file__).resolve().parents[2] / 'klippy'
spec = importlib.util.spec_from_file_location(
    'test_serialhdl', KLIPPY / 'serialhdl.py')
hd = importlib.util.module_from_spec(spec)
with mock.patch.dict(sys.modules, chelper=mock.Mock(), util=mock.Mock(),
                     serial=mock.Mock(), msgproto=mock.Mock()):
    spec.loader.exec_module(hd)


class IdentifyTests(unittest.TestCase):
    def setUp(self):
        self.reactor = mock.Mock()
        self.reactor.monotonic.return_value = 0.
        self.ffi = mock.Mock()
        self.lib = mock.Mock()
        hd.chelper.get_ffi.return_value = self.ffi, self.lib
        hd.msgproto.MessageParser.side_effect = mock.Mock
        self.reader = hd.SerialReader(self.reactor)
        self.reader.msgparser.create_command.return_value = b"identify"
        self.ffi.gc.side_effect = lambda ptr, free: ptr
        self.lib.serialqueue_alloc.return_value = object()
        self.send = self.lib.serialqueue_send
        self.ack = self.reactor.completion.return_value
        self.wait = self.reactor.register_callback.return_value.wait
        self.wait.return_value = None
        self.key = ('identify_response', None)

    def start(self):
        with mock.patch.object(hd, "threading"):
            return self.reader._start_session(mock.Mock())

    def callback(self):
        return self.reactor.register_callback.call_args[0][0](0.)

    def replace(self, *args):
        self.reader.disconnect()
        self.reader.serialqueue = object()
        self.reader.register_response(self.replace, *self.key)
        return {}

    def test_timeout_during_retry_pause(self):
        def send(queue, *args):
            if queue is None:
                raise TypeError('send on disconnected serialqueue')
        self.send.side_effect = send
        self.reactor.pause.side_effect = lambda t: self.reader.disconnect()
        self.wait.side_effect = lambda deadline: self.callback()
        self.assertFalse(self.start())
        self.assertEqual(self.send.call_count, 1)
        self.assertNotIn(self.key, self.reader.handlers)

    def test_replaced_during_pause(self):
        self.reactor.pause.side_effect = self.replace
        def wait(deadline):
            self.assertIsNone(self.callback())
            self.assertEqual(self.reader.handlers[self.key], self.replace)
        self.wait.side_effect = wait
        self.assertFalse(self.start())
        self.assertEqual(self.send.call_count, 1)

    def test_late_ack_cannot_remove_new_handler(self):
        def ack():
            self.reader.handlers[self.key]({'offset': 0, 'data': b''})
            return self.replace()
        self.ack.wait.side_effect = ack
        def wait(deadline):
            self.assertIsNone(self.callback())
            self.assertEqual(self.reader.handlers[self.key], self.replace)
        self.wait.side_effect = wait
        self.assertFalse(self.start())

    def test_callback_first_runs_after_timeout(self):
        self.assertFalse(self.start())
        self.replace()
        self.assertIsNone(self.callback())
        self.send.assert_not_called()
        self.assertEqual(self.reader.handlers[self.key], self.replace)

    def test_retry_then_multiple_chunks(self):
        chunks = iter([None, (0, b'abc'), (3, b'')])
        def ack():
            chunk = next(chunks)
            if chunk:
                offset, data = chunk
                self.reader.handlers[self.key](
                    {'offset': offset, 'data': data})
            return {}
        self.ack.wait.side_effect = ack
        self.wait.side_effect = lambda deadline: self.callback()
        self.assertTrue(self.start())
        self.reader.msgparser.process_identify.assert_called_once_with(b'abc')
        self.assertEqual(self.send.call_count, 3)
        self.reactor.pause.assert_called_once_with(.010)
        self.assertNotIn(self.key, self.reader.handlers)

    def test_normal_query_with_preface(self):
        self.reader.serialqueue = object()
        query = hd.SerialRetryCommand(self.reader, 'status', 7)
        def ack():
            if self.send.call_count == 4:
                self.reader.handlers['status', 7]({'result': 42})
            return {}
        self.ack.wait.side_effect = ack
        result = query.get_response([b'prepare', b'query'], 1, 2, 3, True)
        self.assertEqual(result, {'result': 42})
        self.assertEqual([call.args[2] for call in self.send.call_args_list],
                         [b'prepare', b'query'] * 2)
        self.assertNotIn(('status', 7), self.reader.handlers)

    def test_normal_query_without_retry(self):
        self.reader.serialqueue = object()
        query = hd.SerialRetryCommand(self.reader, 'status')
        with self.assertRaises(hd.error):
            query.get_response([b'query'], 1, retry=False)
        self.send.assert_called_once()
        self.reactor.pause.assert_not_called()
