"""Regression checks for the Ballance gameplay harness."""

import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo
from ballance.runtime import harness


class HarnessStartupTests(unittest.TestCase):
    def test_loading_manager_does_not_autostart_on_frame_zero(self):
        cli = os.environ.get('NMO_TEST_CLI')
        if not cli:
            self.skipTest('NMO_TEST_CLI not set')
        nmo = Nmo(cli)
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp) / 'test_base.cmo'
            harness.write(base, nmo)
            try:
                output = nmo.run('behavior', 'run', '-n', '1', str(base))
            except RuntimeError as exc:
                if 'requires Engine' in str(exc):
                    self.skipTest(str(exc))
                raise
            self.assertIn('[0]  activate Test Start', output)
            self.assertNotIn('[0]  activate Loading_Manager', output)


if __name__ == '__main__':
    unittest.main()
