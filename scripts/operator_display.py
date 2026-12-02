"""Render the operator's terminal views from one supervisor snapshot."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import select
import sys
import termios
import time
import tty

from create_windows_launcher import TITLES


LABELS = {
    'receiving': 'Alım sağlıklı', 'awaiting_release': 'Taze bırakma bekleniyor',
    'fault_latched': 'Bağlantı arızası kilitli · R ile açık yeniden kurma',
    'feedback_stale': 'Simülasyon geri bildirimi bekleniyor',
    'input_stale': 'Geçerli joystick girişi yok',
    'finishing_waypoint': 'Önceki sınırlı hareketin bitmesi bekleniyor',
    'armed': 'Deadman etkin', 'awaiting_press': 'Ortada yeni deadman basışı bekleniyor',
    'awaiting_neutral_release': 'Deadman bırakılmış ve joystick ortada olmalı',
    'offline': 'Çevrimdışı / veri bekleniyor', 'waiting': 'Başlatılıyor',
}


def read_snapshot(directory):
    try:
        return json.loads((directory / 'operator.json').read_text())
    except FileNotFoundError:
        return {}


def tail_log(path, count=6):
    try:
        with path.open('rb') as stream:
            stream.seek(0, os.SEEK_END)
            stream.seek(max(0, stream.tell() - 8192))
            lines = stream.read().decode(errors='replace').splitlines()
    except FileNotFoundError:
        return []
    clean = [re.sub(r'\x1b\[[0-9;]*[ -/]*[@-~]', '', line) for line in lines
             if line.strip() and not line.lstrip().startswith(('#< CLIXML', '<Objs'))]
    # Keep process output from injecting terminal commands.
    return [''.join(c for c in line if c.isprintable()) for line in clean[-count:]]


def screen_lines(directory, view, data, details=False):
    link = LABELS.get(data.get('link'), LABELS['waiting'])
    safety = LABELS.get(data.get('safety'), LABELS['waiting'])
    mode = data.get('mode', '—')
    selection = data.get('selection', '—')
    xy = data.get('joystick')
    joy = (f'Joystick   X {xy[0]:+.2f}   Y {xy[1]:+.2f}   Deadman: {"basılı" if xy[2] else "bırakılmış"}'
           if xy else 'Joystick   X —   Y —   Deadman: veri yok')
    lines = [TITLES[view], '', f'Bağlantı   {link}', joy]
    if view != 'serial':
        lines += [f'Mod        {mode}   X / Y: {selection}', f'Güvenlik   {safety}', '']
        positions = data.get('positions', {})
        for index in (1, 3, 5):
            names = [f'joint_{number}' for number in (index, index + 1)]
            values = [f'{positions[name]:+7.2f}°' if name in positions else '       —' for name in names]
            lines.append(f'  {names[0]} {values[0]}      {names[1]} {values[1]}')
        lines += ['']
    if view == 'operator':
        lines += [f'RViz2      {data.get("rviz", "açılıyor")} · 15 FPS hedefi',
                  '[1] joint_1 / joint_2   [2] joint_3 / joint_4   [3] joint_5 / joint_6',
                  '[G] Düğmeler   [R] Yeniden kur   [D] Tanılama   [Q] Kapat',
                  data.get('response', '')]
        if details:
            domain = data.get('domain', '42')
            lines += ['', f'ROS_DOMAIN_ID={domain} bash scripts/armctl.sh status',
                      'bash scripts/armctl.sh doctor',
                      f'Günlükler: {directory}', *tail_log(directory / 'rviz.log', 3)]
    elif view == 'simulation':
        controllers = data.get('controllers', {})
        lines += ['Kontrolcüler']
        lines += [f'  {name}: {state}' for name, state in controllers.items()] or ['  bekleniyor']
        lines += ['', *tail_log(directory / 'launch.log')]
    else:
        lines += ['', *tail_log(directory / 'relay.log')]
    if data.get('phase') == 'ended':
        lines += ['', 'Oturum kapandı.']
    return lines


class Screen:
    def __init__(self):
        self.previous = None

    def show(self, lines):
        size = os.get_terminal_size()
        content = '\x1b[K\n'.join(line[:max(1, size.columns - 1)]
                                  for line in lines[:max(1, size.lines - 1)])
        if content != self.previous:
            sys.stdout.write('\x1b[H' + content + '\x1b[J')
            sys.stdout.flush()
            self.previous = content


class ModeWindow:
    def __init__(self, select_mode):
        import tkinter as tk

        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            raise RuntimeError(str(error)) from error
        self.root.title('Robot kolu | Eklem çiftleri')
        self.closed = False
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.bind('<Escape>', lambda _: self.close())
        self.status = tk.Label(self.root, width=48, justify='left', padx=12, pady=8)
        self.status.pack(fill='x')
        for number in ('1', '2', '3'):
            first = 2 * int(number) - 1
            tk.Button(self.root, text=f'Mod {number} · X: joint_{first}   Y: joint_{first + 1}',
                      command=lambda mode=number: select_mode(mode)).pack(fill='x', padx=12, pady=3)
            self.root.bind(number, lambda _, mode=number: select_mode(mode))

    def show(self, data):
        safety = LABELS.get(data['safety'], LABELS['waiting'])
        self.status.configure(text=f'Mod {data["mode"]} · {data["selection"]}\n{safety}')
        self.root.update()

    def close(self):
        self.closed = True
        self.root.destroy()


@contextmanager
def keyboard():
    fd = sys.stdin.fileno()
    original = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        yield lambda: os.read(fd, 1).decode(errors='ignore') if select.select([fd], [], [], 0)[0] else ''
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original)
        print()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('view', choices=('serial', 'simulation'))
    parser.add_argument('directory', type=Path)
    parser.add_argument('supervisor', type=int)
    args = parser.parse_args()
    fd = os.pidfd_open(args.supervisor)
    screen = Screen()
    try:
        while not select.select([fd], [], [], 0)[0]:
            data = read_snapshot(args.directory)
            screen.show(screen_lines(args.directory, args.view, data))
            if data.get('phase') == 'ended':
                break
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)
        print()


if __name__ == '__main__':
    main()
