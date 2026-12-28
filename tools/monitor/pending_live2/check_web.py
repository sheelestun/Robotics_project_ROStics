from pathlib import Path
import tempfile,json,sys
from unittest.mock import patch,Mock
import full_web_launch as w
with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    w.STOP_FILE=root/'STOP'
    w.PAUSE_CAM=root/'pause'
    w.STATUS_PATH=root/'status.json'
    def path(x):
        return root/Path(x).name
    for case in ['stop','busy','rc','stop_during','missing','armed','stale','camera','skip','near','failsafe']:
        w.STOP_FILE.unlink(missing_ok=True)
        for f in root.glob('*result.json'): f.unlink()
        if case=='stop':w.STOP_FILE.touch()
        def fake(cmd,log):
            assert '--preflight-only' in cmd
            data=dict(params=dict(ARMING_SKIPCHK=int(case=='skip')),status=dict(armed=case=='armed',mode=4,failsafe=[1] if case=='failsafe' else []),scan_age_s=1 if case=='stale' else .1,front_clear_x=1.99 if case=='near' else 2,camera_frame_ok=case!='camera')
            if case=='stop_during':w.STOP_FILE.touch()
            if case!='missing':Path(cmd[-1]+'_result.json').write_text(json.dumps(data))
            return Mock(wait=lambda timeout:6 if case=='rc' else 0)
        with patch.object(w.os,'chdir'),patch.object(w,'Path',path),patch.object(w,'runner_pids',return_value=[1] if case=='busy' else []),patch.object(w,'subprocess_popen_session',side_effect=fake) as spawn, patch.object(w.signal,'signal'):
            assert w.main()==(2 if case in ['stop','busy'] else 3),case
            assert spawn.call_count==(0 if case in ['stop','busy'] else 1)
            if case.startswith('stop'): assert w.STOP_FILE.exists()
print('11 checks OK')
