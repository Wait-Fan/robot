import errno
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

from ananno_phase2.run_control import JobMonitor, PackingTimedOut


class StatusWriteContentionTests(unittest.TestCase):
    def test_transient_replace_denial_recovers_with_valid_final_status(self):
        replace = Path.replace
        failures = [2]
        def locked(source, target):
            if Path(target).name == 'run_status.json' and failures[0]:
                failures[0] -= 1
                raise PermissionError(errno.EACCES, 'temporarily locked')
            return replace(source, target)
        with TemporaryDirectory() as td, patch.object(Path, 'replace', locked):
            with JobMonitor(td) as monitor:
                monitor.log('packing continues')
                self.assertFalse(monitor.cancelled())
            self.assertEqual(json.loads((Path(td)/'run_status.json').read_text(encoding='utf-8'))['status'], 'completed')
            self.assertEqual(list(Path(td).glob('*.tmp')), [])

    def test_persistent_replace_lock_does_not_stop_heartbeat_or_completion(self):
        replace = Path.replace
        heartbeat = threading.Event()
        def locked(source, target):
            if Path(target).name == 'run_status.json':
                raise PermissionError(errno.EACCES, 'locked status')
            return replace(source, target)
        with TemporaryDirectory() as td:
            root = Path(td)
            monitor = JobMonitor(root, heartbeat_seconds=.01, log=lambda line: heartbeat.set() if '任务进度' in line else None)
            monitor.log('before lock')
            with patch.object(Path, 'replace', locked):
                try:
                    monitor.log('after lock')
                    self.assertTrue(heartbeat.wait(3))
                    self.assertFalse(monitor.cancelled())
                    monitor.outcome = 'partial'
                finally:
                    monitor.__exit__(None, None, None)
            fallback = list(root.glob('run_status_pending_*.json'))
            self.assertEqual(len(fallback), 1)
            state = json.loads(fallback[0].read_text(encoding='utf-8'))
            self.assertEqual(state['status'], 'partial')
            self.assertIn('状态文件', (root/'run.log').read_text(encoding='utf-8'))

    def test_status_lock_does_not_disable_computation_deadline(self):
        replace = Path.replace
        def locked(source, target):
            if Path(target).name == 'run_status.json': raise PermissionError(errno.EACCES, 'locked')
            return replace(source, target)
        with TemporaryDirectory() as td:
            monitor = JobMonitor(td, max_seconds=1)
            with patch.object(Path, 'replace', locked):
                monitor.log('start')
                monitor.started -= 2
                with self.assertRaises(PackingTimedOut): monitor.cancelled()
                monitor.__exit__(PackingTimedOut, PackingTimedOut('deadline'), None)

    def test_disk_full_is_not_silently_ignored(self):
        with TemporaryDirectory() as td:
            monitor = JobMonitor(td)
            try:
                with patch.object(Path, 'replace', side_effect=OSError(errno.ENOSPC, 'disk full')):
                    with self.assertRaises(OSError): monitor.log('start')
            finally:
                if monitor._file: monitor._file.close()

    @unittest.skipUnless(os.name == 'nt', 'Windows sharing semantics')
    def test_real_windows_reader_lock_does_not_abort_and_recovers(self):
        import ctypes
        from ctypes import wintypes
        kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        kernel.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
            wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
        kernel.CreateFileW.restype = wintypes.HANDLE
        kernel.CloseHandle.argtypes = [wintypes.HANDLE]
        with TemporaryDirectory() as td:
            messages=[]
            with JobMonitor(td, log=messages.append) as monitor:
                monitor.log('start')
                handle=kernel.CreateFileW(str(Path(td)/'run_status.json'),0x80000000,3,None,3,128,None)
                self.assertNotEqual(handle,wintypes.HANDLE(-1).value)
                try:
                    monitor._write_status('running',force=True)
                    self.assertFalse(monitor.cancelled())
                finally: kernel.CloseHandle(handle)
                monitor._write_status('running',force=True)
            self.assertTrue(any('状态文件' in line for line in messages))
            self.assertEqual(json.loads((Path(td)/'run_status.json').read_text(encoding='utf-8'))['status'],'completed')
            self.assertEqual(list(Path(td).glob('*.tmp')),[])


if __name__ == '__main__': unittest.main()
