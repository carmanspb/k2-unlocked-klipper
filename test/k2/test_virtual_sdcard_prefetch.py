# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras import virtual_sdcard


class PrefetchTest(unittest.TestCase):
    def test_prefetch_opens_independent_descriptor_for_current_file(self):
        sd = virtual_sdcard.VirtualSD.__new__(virtual_sdcard.VirtualSD)
        sd.prefetch_stop = None
        with tempfile.NamedTemporaryFile() as source:
            source.write(b'G1 X1\nG1 X2\n')
            source.flush()
            sd.current_file = SimpleNamespace(fileno=source.fileno)
            launched = []
            with mock.patch.object(virtual_sdcard._thread,
                                   'start_new_thread',
                                   side_effect=lambda fn, args:
                                   launched.append((fn, args))):
                sd._start_prefetch()
            self.assertEqual(len(launched), 1)
            prefetch_file, stop = launched[0][1]
            self.assertNotEqual(prefetch_file.fileno(), source.fileno())
            source.seek(6)
            self.assertEqual(os.pread(prefetch_file.fileno(), 6, 0), b'G1 X1\n')
            sd._stop_prefetch()
            self.assertTrue(stop.is_set())
            prefetch_file.close()


if __name__ == '__main__':
    unittest.main()
