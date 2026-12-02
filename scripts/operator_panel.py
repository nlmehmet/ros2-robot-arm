"""Turkish control panel for the supervisor's single ROS operator node."""

import json
from time import monotonic

from operator_display import LABELS
from operator_monitor import JOINTS


MOTION = {
    'idle': 'Hazır', 'home': 'Sıfır konumuna dönüyor', 'positive': '+5° adımı',
    'negative': '−5° adımı', 'stopping': 'Durdurma bekleniyor',
    'succeeded': 'Hareket tamamlandı · deadman düğmesini bırakın',
    'canceled': 'Hareket durduruldu · deadman düğmesini bırakın',
    'rejected': 'Hedef reddedildi', 'failed': 'Hareket tamamlanamadı',
}


class PhysicalGuide:
    """Advance only after physical Joy, a matching waypoint and measured movement."""

    def __init__(self, monitor):
        self.monitor = monitor
        self.index = 0
        self.phase = 'select'
        self.deadline = monotonic() + 240
        self.log = monitor.directory / 'panel-acceptance.jsonl'

    def advance(self, data):
        if monotonic() > self.deadline:
            self.phase = 'finished'
            return 'Test zaman aşımına uğradı. Deadman düğmesini bırakın.'
        joint = JOINTS[self.index]
        if data['link'] != 'receiving':
            if self.phase == 'measure':
                self.phase = 'center'
            return 'Bağlantı kilitli. Joysticki ortalayın, deadman’i bırakın ve Yeniden kur’a basın.'
        joystick = data['joystick']
        centered = (joystick and not joystick[2] and abs(joystick[0]) <= 0.10
                    and abs(joystick[1]) <= 0.10)
        if self.phase == 'select':
            if self.monitor.request is None:
                self.monitor.select(joint=self.index + 1)
                self.phase = 'center'
        elif self.phase == 'center':
            if (data['selection'] == joint and centered and data['safety'] == 'awaiting_press'
                    and joint in data['positions']):
                self.before = data['positions'][joint]
                self.command_count = data['command_count']
                self.phase = 'measure'
        elif self.phase == 'measure':
            if data['selection'] != joint:
                self.phase = 'select'
            elif self.measure(data, joint):
                self.phase = 'release'
        elif self.phase == 'release' and centered:
            self.index += 1
            if self.index == len(JOINTS):
                self.phase = 'finished'
                return 'Fiziksel test geçti: 6/6 tek eklem. Joystick ortada, deadman bırakılmış.'
            self.phase = 'select'
        if self.phase == 'measure':
            return f'{joint} · Ortada deadman’e basın, sonra X eksenini sağa itin. Bırak komutunu bekleyin.'
        if self.phase == 'release':
            return f'{joint} ölçüldü. Şimdi deadman düğmesini bırakın ve joysticki ortalayın.'
        return f'{JOINTS[self.index]} hazırlanıyor. Deadman’i bırakıp joysticki ortalayın.'

    def measure(self, data, joint):
        axes = data['joystick']
        target = data['waypoint']
        actual = data['positions']
        if (not axes or not axes[2] or abs(axes[0]) <= 0.25
                or data['command_count'] <= self.command_count or set(target) != {joint}
                or joint not in actual or joint not in data['reference']):
            return False
        sign = 1 if axes[0] > 0 else -1
        if ((actual[joint] - self.before) * sign < 4
                or (target[joint] - self.before) * sign < 4):
            return False
        record = {
            'joint': joint, 'before_deg': self.before, 'waypoint_deg': target[joint],
            'reference_deg': data['reference'][joint], 'actual_deg': actual[joint],
            'axes': axes[:2], 'deadman': axes[2],
        }
        with self.log.open('a') as report:
            print(json.dumps(record), file=report)
        return True


class OperatorPanel:
    def __init__(self, monitor):
        import tkinter as tk
        from tkinter import ttk

        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            raise RuntimeError(str(error)) from error
        self.monitor = monitor
        self.guide = None
        self.root.title('Robot kolu | Operatör paneli')
        self.root.attributes('-topmost', True)
        self.root.resizable(False, False)
        self.root.protocol('WM_DELETE_WINDOW', self.hide)
        self.frame = ttk.Frame(self.root, padding=14)
        self.frame.grid(sticky='nsew')
        self.telemetry = ttk.Label(self.frame, justify='left', width=76)
        self.telemetry.grid(row=0, column=0, columnspan=6, sticky='w', pady=(0, 8))

        headers = ('Eklem', 'Ölçülen °', 'Kontrolcü hedefi °', 'Hedef − ölçülen °')
        for column, text in enumerate(headers):
            ttk.Label(self.frame, text=text).grid(row=1, column=column, sticky='w', padx=5)
        self.rows = {}
        self.selectors = []
        for number, name in enumerate(JOINTS, 1):
            button = ttk.Button(self.frame, text=name, command=lambda joint=number: self.select(joint=joint))
            button.grid(row=number + 1, column=0, sticky='ew', padx=5, pady=2)
            self.selectors.append(button)
            labels = []
            for column in range(1, 4):
                entry = ttk.Label(self.frame, width=16, anchor='e')
                entry.grid(row=number + 1, column=column, padx=5)
                labels.append(entry)
            self.rows[name] = labels

        for number in (1, 2, 3):
            first = 2 * number - 1
            button = ttk.Button(self.frame, text=f'Çift {number} · {first}/{first + 1}',
                                command=lambda pair=number: self.select(pair=pair))
            button.grid(row=8, column=number - 1, sticky='ew', padx=5, pady=(8, 4))
            self.selectors.append(button)
            self.root.bind(str(number), lambda _, pair=number: self.select(pair=pair))
        ttk.Button(self.frame, text='Yeniden kur', command=lambda: monitor.key('r')).grid(
            row=8, column=3, sticky='ew', padx=5, pady=(8, 4))
        self.motion_buttons = []
        for column, (text, kind) in enumerate((('−5°', 'negative'), ('+5°', 'positive'),
                                               ('Sıfıra dön', 'home'), ('Durdur', 'stop'))):
            button = ttk.Button(self.frame, text=text, command=lambda motion=kind: self.motion(motion))
            button.grid(row=9, column=column, sticky='ew', padx=5, pady=4)
            if kind != 'stop':
                self.motion_buttons.append(button)
        self.message = ttk.Label(self.frame, justify='left', wraplength=660, width=76)
        self.message.grid(row=10, column=0, columnspan=6, sticky='w', pady=(6, 4))
        self.test_button = ttk.Button(self.frame, text='Fiziksel testi başlat', command=self.start_guide)
        self.test_button.grid(row=11, column=0, columnspan=2, sticky='w', pady=4)
        self.guidance = ttk.Label(self.frame, justify='left', wraplength=660, width=76)
        self.guidance.grid(row=12, column=0, columnspan=6, sticky='w', pady=4)

    def start_guide(self):
        if self.monitor.serial_input and self.guide is None:
            self.guide = PhysicalGuide(self.monitor)

    def select(self, **selection):
        if self.guide is None:
            self.monitor.select(**selection)

    def motion(self, kind):
        if kind == 'stop':
            if self.guide is not None:
                self.guide = None
                self.guidance.configure(text='Fiziksel test durduruldu.')
            self.monitor.motion(kind)
        elif self.guide is None:
            self.monitor.motion(kind)

    def reveal(self):
        self.root.deiconify()
        self.root.lift()

    def hide(self):
        self.motion('stop')
        self.root.withdraw()

    def show(self, data):
        axes = data['joystick']
        joy = (f'X {axes[0]:+.2f}   Y {axes[1]:+.2f}   Deadman {"basılı" if axes[2] else "bırakılmış"}'
               if axes else 'X —   Y —   Deadman: geçerli veri yok')
        selection = data['selection']
        if data['individual_joint'] != '0':
            selection = f'{selection} (X ekseni)'
        self.telemetry.configure(text=f'Seçim: {selection}\n{joy}\n'
                                      f'Bağlantı: {LABELS.get(data["link"], data["link"])}\n'
                                      f'Güvenlik: {LABELS.get(data["safety"], data["safety"])}')
        for name, labels in self.rows.items():
            actual = data['positions'].get(name)
            target = data['reference'].get(name)
            error = target - actual if actual is not None and target is not None else None
            for label, value in zip(labels, (actual, target, error)):
                label.configure(text=f'{value:+.2f}' if value is not None else '—')
        response = data['response'] or 'Elle hareket için joystick ortada ve deadman basılı olmalı.'
        self.message.configure(text=f'{MOTION[data["motion"]]}\n{response}')
        if self.guide is not None:
            self.guidance.configure(text=self.guide.advance(data))
            if self.guide.phase == 'finished':
                self.guide = None
        busy = self.guide is not None or data['motion'] in ('home', 'positive', 'negative', 'stopping')
        for widget in self.selectors:
            widget.state(['disabled' if busy else '!disabled'])
        ready = (not busy and data['safety'] == 'armed' and axes
                 and abs(axes[0]) <= 0.10 and abs(axes[1]) <= 0.10)
        for widget in self.motion_buttons[:2]:
            widget.state(['!disabled' if ready and data['individual_joint'] != '0' else 'disabled'])
        self.motion_buttons[-1].state(['!disabled' if ready else 'disabled'])
        self.test_button.state(['disabled' if busy or not self.monitor.serial_input else '!disabled'])
        self.root.update()

    def close(self):
        self.root.destroy()
