"""Exercise Linux entry points without an SDK, a probe or a connected board."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(sys.platform == 'linux', 'Linux Bash entry points')
class ScriptTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory(prefix='trail scripts ')
        self.addCleanup(directory.cleanup)
        self.work = Path(directory.name)
        self.log = self.work / 'calls'
        self.env = {'PATH': f'{self.work}:/usr/bin:/bin', 'LOG': str(self.log)}
        for name in ('cmake', 'ctest', 'openocd', 'custom probe'):
            stub = self.work / name
            stub.write_text('''#!/bin/bash
printf '%s\\n' "${0##*/}" "${TRAIL_ARM_BIN:-}" "$@" >> "$LOG"
if [[ ${0##*/} == "${FAIL:-}" ]]; then exit 19; fi
''')
            stub.chmod(0o755)

    def invoke(self, script, *options, success=True):
        self.log.unlink(missing_ok=True)
        result = subprocess.run([ROOT / script, *options], cwd=self.work, env=self.env,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode == 0, success, result.stderr)
        return self.log.read_text().splitlines() if self.log.exists() else []

    def test_host_and_failures(self):
        args = ('build.sh', '--host-tests', '--out', 'host build')
        calls = self.invoke(*args)
        self.assertIn('-DTRAIL_SML_INCLUDE:PATH=', calls)
        self.assertIn('-DTRAIL_FREERTOS:PATH=', calls)
        self.assertEqual(calls[-9:], ['--build', 'host build', '--target', 'all',
                                     'ctest', '', '--test-dir', 'host build', '--output-on-failure'])
        self.env['FAIL'] = 'cmake'
        self.assertNotIn('--build', self.invoke(*args, success=False))
        self.env['FAIL'] = 'ctest'
        self.invoke(*args, success=False)

    def test_arm_overrides_and_environment(self):
        self.assertFalse(self.invoke('build.sh', success=False))
        self.env.update(TRAIL_SDK='missing', TRAIL_ARM_BIN='missing', TRAIL_SML_INCLUDE='.',
                        TRAIL_FREERTOS='.')
        calls = self.invoke('build.sh', '--sdk', '.', '--toolchain', '.', '--target', 'display')
        self.assertEqual(calls[1], str(self.work))
        for name in ('SDK', 'SML_INCLUDE', 'FREERTOS'):
            self.assertIn(f'-DTRAIL_{name}:PATH={self.work}', calls)
        self.assertIn(f'-DCMAKE_TOOLCHAIN_FILE:FILEPATH={ROOT}/cmake/arm.cmake', calls)
        self.assertEqual(calls[-2:], ['--target', 'display'])
        self.assertNotIn('ctest', calls)

    def test_incompatible_caches(self):
        cache = self.work / 'CMakeCache.txt'
        cache.write_text('CMAKE_TOOLCHAIN_FILE:FILEPATH=/project/cmake/arm.cmake\r\n')
        self.assertFalse(self.invoke('build.sh', '--out', '.', '--host-tests', success=False))
        cache.write_text('CMAKE_BUILD_TYPE:STRING=Release\n')
        self.assertFalse(self.invoke('build.sh', '--out', '.', '--sdk', '.', success=False))

    def test_programming_guards_and_arguments(self):
        image = self.work / 'test image.elf'
        image.touch()
        args = ('flash.sh', '--image', image, '--measured-volts')
        self.assertFalse(self.invoke(*args, '3.3', success=False))
        for voltage in ('', 'NaN', '2.999', '3.6001', '3.3V'):
            self.assertFalse(self.invoke(*args, voltage, '--wheels-raised', success=False))
        for voltage in ('3.0', '3.3', '3.600'):
            calls = self.invoke(*args, voltage, '--wheels-raised', '--openocd', 'custom probe')
            self.assertEqual(calls, ['custom probe', '', '-f', 'interface/stlink.cfg', '-f',
                                     'target/stm32f1x.cfg', '-c', f'program {{{image}}} verify reset exit'])
        self.env['FAIL'] = 'openocd'
        self.invoke(*args, '3.3', '--wheels-raised', success=False)
        for name in ('bad}.elf', 'bad\n.elf', 'bad.bin'):
            (self.work / name).touch()
            self.assertFalse(self.invoke('flash.sh', '--image', name, '--measured-volts', '3.3',
                                         '--wheels-raised', success=False))
