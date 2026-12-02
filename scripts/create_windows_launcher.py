"""Create a per-user Windows desktop shortcut for the WSL operator session."""

import argparse
import base64
import os
from pathlib import Path
import re
import subprocess


def ps_literal(value):
    return "'" + value.replace("'", "''") + "'"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--windows-com', default='COM3')
    args = parser.parse_args()
    if not re.fullmatch(r'COM[1-9][0-9]{0,2}', args.windows_com):
        parser.error('expected a Windows serial port such as COM3')
    distro = os.environ.get('WSL_DISTRO_NAME')
    if not distro:
        parser.error('run this script inside the target WSL distribution')

    root = str(Path(__file__).resolve().parent.parent)
    argument_string = subprocess.list2cmdline([
        '--distribution', distro, '--cd', root, '--exec',
        'bash', 'scripts/armctl.sh', 'start', '--windows-com', args.windows_com,
    ])
    command = f"""
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$desktop = [Environment]::GetFolderPath('DesktopDirectory')
if (-not $desktop) {{ throw 'Windows desktop folder unavailable' }}
$path = Join-Path $desktop 'ROS 2 Robot Arm.lnk'
$shell = New-Object -ComObject WScript.Shell
$shortcut = $shell.CreateShortcut($path)
$target = Join-Path $env:WINDIR 'System32/wsl.exe'
$arguments = {ps_literal(argument_string)}
if (Test-Path -LiteralPath $path) {{
    if ($shortcut.TargetPath -ne $target -or $shortcut.Arguments -cne $arguments) {{
        throw "A different shortcut already exists at $path"
    }}
}} else {{
    $shortcut.TargetPath = $target
    $shortcut.Arguments = $arguments
    $shortcut.Description = 'Start headless Gazebo, RViz and the STM32 joystick. Press Ctrl+C to stop.'
    $shortcut.Save()
}}
[Console]::WriteLine($path)
"""
    encoded = base64.b64encode(command.encode('utf-16le')).decode('ascii')
    return subprocess.run(
        ['powershell.exe', '-NoProfile', '-NonInteractive', '-EncodedCommand', encoded],
        check=False, timeout=15,
    ).returncode


if __name__ == '__main__':
    raise SystemExit(main())
