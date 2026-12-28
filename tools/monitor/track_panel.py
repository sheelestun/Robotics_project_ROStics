"""Passive sensor display and a single operator-confirmed local race launcher."""
import csv
import hashlib
import os
import re
import secrets
import signal
import subprocess
import threading
from pathlib import Path
from time import monotonic, time, strftime

HOME=Path.home()
HERE=Path(__file__).resolve().parent
SCRIPT=HOME/'full_web_launch.py'
HALT=HOME/'stop_full_now.sh'
STOP=HOME/'STOP_TRACK_FULL'
PAUSE=HERE/'pause-camera'
MANIFEST=HERE/'verified.sha256'


def verified():
    # Match the controller and its dependencies to the offline regression suite.
    try:
        entries = [line.split() for line in MANIFEST.read_text().splitlines()]
        return len(entries) == 10 and all(
            hashlib.sha256((HOME / name).read_bytes()).hexdigest() == digest
            for digest, name in entries)
    except (OSError, ValueError):
        return False
LIVE=Path('/dev/shm/rosticks-live.jpg')


def external():
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args=path.read_bytes().split(b'\0')
            if any(x.split(b'/')[-1] in (b'track_full_real.py',b'run_track_full.sh',b'full_web_launch.py') for x in args[:6]):
                return True
        except OSError:
            continue
    return False


def latest():
    if LIVE.exists() and time()-LIVE.stat().st_mtime < .6:
        return LIVE
    options=[HOME/'track_latest_preflight.jpg',HOME/'track_latest_green_box.jpg']
    options.extend((HOME/'track_latest_frames').glob('f_*.jpg'))
    if any(p.is_file() for p in options):
        return max((p for p in options if p.is_file()),key=lambda p:p.stat().st_mtime,default=None)
    groups=sorted(HOME.glob('track_full*_frames'),key=lambda p:p.stat().st_mtime)
    if groups:
        return max(groups[-1].glob('f_*.jpg'),key=lambda p:p.stat().st_mtime,default=None)


def history():
    data=[]
    for path in sorted([*HOME.glob('track_full*_telemetry.csv'),*HOME.glob('track_web_run_*_telemetry.csv')],key=lambda p:p.stat().st_mtime,reverse=True)[:6]:
        name=path.name[:-len('_telemetry.csv')]
        if not re.fullmatch(r'track_(?:full|web_run_)[\w-]+',name):
            continue
        with path.open() as f:
            rows=list(csv.DictReader(f))
        frames=[p.name for p in sorted((HOME/(name+'_frames')).glob('f_*.jpg')) if re.fullmatch(r'f_[0-9.]+\.jpg',p.name)]
        events=[]
        for row in rows:
            key=(row['state'],row['reason'])
            if not events or key!=events[-1][1:]:
                events.append((row['t'],*key))
        if frames:
            data.append(dict(name=name,frames=frames,events=events[:100],rows=rows[::5]))
    return data


class Track:
    def __init__(self,node,samples):
        self.node=node
        self.samples=samples
        self.lock=threading.RLock()
        self.token=secrets.token_hex(24)
        self.child=None
        self.phase='idle'
        self.reason=''
        self.busy=False
        self.camera_free=threading.Event()
        self.camera_free.set()
        self.deadline=0
        self.session=None
        self.log=None

    def block(self):
        def read(k,ttl):
            t,v=self.samples.get(k,(-100,None))
            return v if monotonic()-t<ttl else None
        if monotonic()<getattr(self,'cooldown',0):return 'Ожидание остановки'
        if self.busy or self.child:return 'Скрипт на роботе запущен'
        if PAUSE.exists():return 'Камера передана команде'
        if not SCRIPT.is_file() or not HALT.is_file():return 'Скрипт не найден'
        if STOP.exists():return 'Активен стоп-файл команды'
        if not verified():return 'Изменилась версия контроллера. Нужны повторные тесты'
        if read('status',1.3)!=[4,False,[]]:return 'Нужны Hold и Disarmed без ошибок'
        if self.node.count_publishers('/ap/cmd_vel'):return 'Другой контроллер занимает привод'
        if not read('frame',.5):return 'Ожидание камеры'
        if len(read('scan',.5) or [])<20:return 'Недостаточно свежих точек лидара'
        front=read('front',.5)
        if front is None or front<2.0:return 'Для старта нужен свободный путь от 2 м'
        return ''

    def state(self):
        with self.lock:
            why=self.block()
            return dict(phase=self.phase,ready=not why and self.phase=='idle',
                        reason=why or self.reason,token=self.token,external=self.busy)

    def request(self,action,key):
        with self.lock:
            if action=='pulse':
                if key!=self.session or not key or monotonic()>self.deadline:return False
                self.deadline=monotonic()+1.5
                return True
            if action=='stop':
                self.token=secrets.token_hex(24)
                if self.child or self.busy:STOP.touch()
                if self.child:self.stop()
                elif self.phase=='starting':self.phase='idle'
                return True
            if action!='start' or key!=self.token or self.phase!='idle' or self.block() or external():
                return False
            self.session=key
            self.token=secrets.token_hex(24)
            self.phase='starting'
            self.reason=''
            self.deadline=monotonic()+1.5
            threading.Thread(target=self.launch,daemon=True).start()
            return True

    def launch(self):
        self.camera_free.wait(2)
        with self.lock:
            if self.phase!='starting':return
            try:
                if (not verified() or not self.camera_free.is_set() or external() or STOP.exists() or PAUSE.exists()
                        or monotonic()>=self.deadline or self.node.count_publishers('/ap/cmd_vel')):
                    raise RuntimeError('Ресурс занят или нет подтверждения')
                t,status=self.samples.get('status',(-100,None))
                ft,front=self.samples.get('front',(-100,None))
                st,scan=self.samples.get('scan',(-100,[]))
                if monotonic()-st>.5 or len(scan)<20:
                    raise RuntimeError('Потерян скан лидара')
                if status!=[4,False,[]] or monotonic()-t>1.3 or monotonic()-ft>.5 or front is None or front<2.0:
                    raise RuntimeError('Допуск изменился')
                prefix=HOME/strftime('track_full_web_%Y%m%d_%H%M%S')
                self.log=prefix.with_suffix('.log')
                with self.log.open('xb') as log:
                    self.child=subprocess.Popen(['/usr/bin/python3',str(SCRIPT)],
                        cwd=HOME,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                self.phase='running'
            except (OSError,RuntimeError) as err:
                self.phase='idle'
                self.reason=str(err)

    def stop(self):
        if self.phase=='stopping':return
        self.phase='stopping'
        STOP.touch()
        self.session=None
        self.reason='Запрошен останов. Проверьте Hold и Disarmed'
        if self.child.poll() is None:
            self.child.send_signal(signal.SIGINT)
        subprocess.Popen(['/bin/bash',str(HALT)],cwd=HOME,start_new_session=True,
                         stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        self.cooldown=monotonic()+12

    def tick(self):
        with self.lock:
            if self.child is None:return
            if self.child.poll() is not None:
                self.child=self.session=None
                self.phase='idle'
                self.reason='Скрипт завершён. Проверьте Hold и Disarmed'
            elif monotonic()>self.deadline:
                self.stop()
