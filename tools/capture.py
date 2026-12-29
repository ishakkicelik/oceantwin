"""Pictures and videos of a replay, made with a headless Chrome.

    python tools/capture.py replay.html picture.png --time 40 --set "{view:'follow', sun:25}"
    python tools/capture.py replay.html video.mp4 --time 40 --seconds 12 --speed 2

Every frame of a video is drawn at its exact time, so it is smooth on slow computers too.
Needs Chrome or Edge, the Python package websocket-client and, for videos, ffmpeg.
"""
import argparse
import base64
import json
import shutil
import subprocess
import tempfile
import time
import urllib.request
from pathlib import Path

import websocket

BROWSERS = ('chrome', 'google-chrome', 'chromium', 'msedge', 'C:/Program Files/Google/Chrome/Application/chrome.exe',
            'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe')


class Browser:
    def __init__(self, page, size):
        exe = next(p for p in map(shutil.which, BROWSERS) if p)
        self.folder = tempfile.mkdtemp(prefix='oceantwin_capture_')
        self.process = subprocess.Popen(
            [exe, '--headless=new', '--remote-debugging-port=0', '--remote-allow-origins=*', '--no-first-run', '--hide-scrollbars',
             '--force_high_performance_gpu', '--ignore-gpu-blocklist', '--force-device-scale-factor=1', '--mute-audio',
             f'--user-data-dir={self.folder}', f'--window-size={size[0]},{size[1]}', 'about:blank'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        port = Path(self.folder, 'DevToolsActivePort')
        for _ in range(100):
            try:
                number = port.read_text().split()[0]
                break
            except (OSError, IndexError):  # not there yet, or Chrome is still writing it
                time.sleep(0.1)
        else:
            self.process.kill()
            raise RuntimeError('the browser did not start')
        url = f'http://127.0.0.1:{number}/json'
        target = next(t for t in json.load(urllib.request.urlopen(url)) if t['type'] == 'page')
        self.socket = websocket.create_connection(target['webSocketDebuggerUrl'], timeout=120,
                                                  skip_utf8_validation=True)  # the check in Python takes a second per picture
        self.number, self.log = 0, []
        for name in ('Runtime.enable', 'Page.enable', 'Log.enable'):
            self.call(name)
        self.call('Emulation.setDeviceMetricsOverride', width=size[0], height=size[1], deviceScaleFactor=1, mobile=False)
        self.call('Page.navigate', url=page)

    def call(self, method, **params):
        self.number += 1
        self.socket.send(json.dumps({'id': self.number, 'method': method, 'params': params}))
        while True:
            m = json.loads(self.socket.recv())
            if m.get('id') == self.number:
                if 'error' in m:
                    raise RuntimeError(m['error'])
                return m['result']
            if m.get('method') in ('Runtime.exceptionThrown', 'Log.entryAdded', 'Runtime.consoleAPICalled'):
                e = m['params'].get('exceptionDetails')
                self.log.append('exceptionThrown ' + e['exception'].get('description', e['text'])[:900] if e else json.dumps(m['params'])[:900])

    def run(self, code):
        r = self.call('Runtime.evaluate', expression=code, awaitPromise=True, returnByValue=True)
        if 'exceptionDetails' in r:
            raise RuntimeError(json.dumps(r['exceptionDetails'])[:1500])
        return r['result'].get('value')

    def ready(self, seconds=90):
        end = time.time() + seconds
        while time.time() < end:
            if any('exceptionThrown' in x or 'exceptionDetails' in x for x in self.log):
                break
            if self.run("!!(window.oceantwin && oceantwin.stats && oceantwin.stats().now !== undefined && (oceantwin.ready === undefined || oceantwin.ready))"):
                return
            time.sleep(0.2)
        raise RuntimeError('the viewer did not start:\n' + '\n'.join(self.log[-5:]))

    def picture(self, **options):
        return base64.b64decode(self.call('Page.captureScreenshot', **(options or {'format': 'png'}))['data'])

    def close(self):
        try:
            self.call('Browser.close')
        except Exception:
            self.process.terminate()
        try:
            self.process.wait(20)
        except subprocess.TimeoutExpired:  # a busy computer
            self.process.kill()
        shutil.rmtree(self.folder, ignore_errors=True)


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('replay'), p.add_argument('output')
    p.add_argument('--time', type=float, default=0.0)
    p.add_argument('--set', default='{}', help='settings for oceantwin.set(), as JavaScript')
    p.add_argument('--size', default='1600x900')
    p.add_argument('--seconds', type=float, help='length of a video')
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--speed', type=float, default=1.0, help='simulated seconds per second of video')
    p.add_argument('--bare', action='store_true', help='hide the instruments')
    a = p.parse_args()
    page = a.replay if '://' in a.replay else Path(a.replay).resolve().as_uri()
    b = Browser(page, [int(x) for x in a.size.split('x')])
    try:
        b.ready()
        if a.bare:
            b.run("document.body.classList.add('bare')")
        b.run(f"oceantwin.set({{playing: false, time: {a.time}}}); oceantwin.set({a.set})")
        b.run('oceantwin.finish && oceantwin.finish()')
        if not a.seconds:
            time.sleep(0.5)
            b.run('new Promise(f => requestAnimationFrame(() => requestAnimationFrame(f)))')
            Path(a.output).write_bytes(b.picture())
        else:
            video = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'image2pipe', '-framerate', str(a.fps), '-i', '-',
                                      '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '19', '-movflags', '+faststart', a.output],
                                     stdin=subprocess.PIPE)
            for k in range(round(a.seconds * a.fps)):
                b.run(f"oceantwin.set({{time: {a.time + k * a.speed / a.fps}}}); new Promise(f => requestAnimationFrame(() => requestAnimationFrame(f)))")
                video.stdin.write(b.picture(format='jpeg', quality=95))
            video.stdin.close()
            video.wait()
        print(a.output, json.dumps(b.run('oceantwin.stats()')), *b.log[-4:], sep='\n')
    finally:
        b.close()


if __name__ == '__main__':
    main()
