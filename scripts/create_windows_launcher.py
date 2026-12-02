"""Create a per-user Windows desktop shortcut for the WSL operator session."""

import argparse
import base64
import os
from pathlib import Path
import re
import subprocess
import sys


def ps_literal(value):
    return "'" + value.replace("'", "''") + "'"


TITLES = {
    'serial': '1 - STM32 COM3 | Joystick',
    'simulation': '2 - ROS 2 | Gazebo ve Kontrolcüler',
    'operator': '3 - RViz2 | Operatör',
}
ROOT = Path(__file__).resolve().parent.parent


def wsl_arguments(command):
    distro = os.environ.get('WSL_DISTRO_NAME')
    if not distro:
        raise RuntimeError('Run inside the target WSL distribution.')
    return ['--distribution', distro, '--cd', str(ROOT), '--exec', *command]


def terminal_arguments(view, command):
    return ['-w', 'new', 'new-tab', '--title', TITLES[view],
            '--suppressApplicationTitle', 'wsl.exe', *wsl_arguments(command)]


def run_powershell(command):
    encoded = base64.b64encode(command.encode('utf-16le')).decode('ascii')
    return subprocess.run(
        ['powershell.exe', '-NoProfile', '-NonInteractive', '-EncodedCommand', encoded],
        check=True, timeout=15,
    )


def open_monitor_windows(directory, supervisor):
    commands = []
    for view in ('serial', 'simulation'):
        arguments = terminal_arguments(view, [
            sys.executable, 'scripts/operator_display.py', view, str(directory), str(supervisor),
        ])
        commands.append('Start-Process -FilePath $terminal -ArgumentList '
                        + ps_literal(subprocess.list2cmdline(arguments)))
    run_powershell("""
$ErrorActionPreference = 'Stop'
$terminal = Join-Path $env:LOCALAPPDATA 'Microsoft/WindowsApps/wt.exe'
if (-not (Test-Path -LiteralPath $terminal)) { throw 'Windows Terminal (wt.exe) is unavailable' }
""" + '\n'.join(commands))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--windows-com', default='COM3')
    view = parser.add_mutually_exclusive_group()
    view.add_argument('--three-terminals', action='store_true')
    view.add_argument('--source-files', action='store_true')
    args = parser.parse_args()
    if not re.fullmatch(r'COM[1-9][0-9]{0,2}', args.windows_com):
        parser.error('expected a Windows serial port such as COM3')
    command = ['bash', 'scripts/armctl.sh', 'console' if args.three_terminals else 'start',
               '--windows-com', args.windows_com]
    previous_arguments = ''
    description = 'Start headless Gazebo, RViz and the STM32 joystick. Press Ctrl+C to stop.'
    if args.source_files:
        folder = subprocess.check_output(['wslpath', '-w', str(ROOT)], text=True).strip()
        argument_string = '"' + folder + '"'
        name = 'ROS 2 Robot Arm - Kaynak Dosyalar.lnk'
        target = "Join-Path $env:WINDIR 'explorer.exe'"
        description = 'Open the local WSL project directory in File Explorer.'
    elif args.three_terminals:
        previous_arguments = subprocess.list2cmdline(terminal_arguments('operator', command))
        argument_string = subprocess.list2cmdline(terminal_arguments('operator', [*command, '--modes']))
        name = 'ROS 2 Robot Arm - 3 Terminals.lnk'
        target = "Join-Path $env:LOCALAPPDATA 'Microsoft/WindowsApps/wt.exe'"
    else:
        argument_string = subprocess.list2cmdline(wsl_arguments(command))
        name = 'ROS 2 Robot Arm.lnk'
        target = "Join-Path $env:WINDIR 'System32/wsl.exe'"
    command = f"""
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$desktop = [Environment]::GetFolderPath('DesktopDirectory')
if (-not $desktop) {{ throw 'Windows desktop folder unavailable' }}
$path = Join-Path $desktop {ps_literal(name)}
$shell = New-Object -ComObject WScript.Shell
$shortcut = $shell.CreateShortcut($path)
$target = {target}
if (-not (Test-Path -LiteralPath $target)) {{ throw "Launcher target unavailable: $target" }}
$arguments = {ps_literal(argument_string)}
$previousArguments = {ps_literal(previous_arguments)}
if (Test-Path -LiteralPath $path) {{
    if ($shortcut.TargetPath -ne $target -or
        ($shortcut.Arguments -cne $arguments -and
         (-not $previousArguments -or $shortcut.Arguments -cne $previousArguments))) {{
        throw "A different shortcut already exists at $path"
    }}
    if ($shortcut.Arguments -cne $arguments) {{
        $shortcut.Arguments = $arguments
        $shortcut.Save()
    }}
}} else {{
    $shortcut.TargetPath = $target
    $shortcut.Arguments = $arguments
    $shortcut.Description = {ps_literal(description)}
    $shortcut.Save()
}}
[Console]::WriteLine($path)
"""
    return run_powershell(command).returncode


if __name__ == '__main__':
    raise SystemExit(main())
