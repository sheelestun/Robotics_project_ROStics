import hashlib
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from time import monotonic
import track_panel as panel


class Gate(unittest.TestCase):
    def test_auto_check_without_motion(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            files = [root / str(i) for i in range(10)]
            for file in files:
                file.write_bytes(b'test')
            manifest = root / 'manifest'
            manifest.write_text(''.join(hashlib.sha256(b'test').hexdigest()+'  '+f.name+'\n' for f in files))
            now = monotonic()
            samples = dict(status=(now,[4,False,[]]),scan=(now,[1]*50),frame=(now,True),front=(now,2))
            node = Mock()
            node.count_publishers.return_value = 0
            with patch.multiple(panel, HOME=root, MANIFEST=manifest, SCRIPT=files[0],
                                HALT=files[1], STOP=root/'stop', PAUSE=root/'pause'):
                gate = panel.Track(node,samples)
                self.assertTrue(gate.state()['ready'])
                panel.STOP.touch()
                self.assertFalse(gate.state()['ready'])
                panel.STOP.unlink()
                for bad in [(now,[]),(now-2,[1]*50)]:
                    samples['scan']=bad
                    self.assertFalse(gate.state()['ready'])
                samples['scan']=(now,[1]*50)
                files[0].write_bytes(b'changed')
                self.assertFalse(gate.state()['ready'])
