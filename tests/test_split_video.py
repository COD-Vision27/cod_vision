"""Exercise the offline AVI/text clipper with lossless synthetic media."""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest

PROGRAM = Path(__file__).resolve().parents[1] / 'build' / 'split_video'
WIDTH, HEIGHT = 32, 24
FRAMES = [bytes(color) * (WIDTH * HEIGHT) for color in
          [(20, 40, 60), (90, 50, 70), (40, 90, 110), (130, 70, 10)]]
RECORDS = [f'{i} 1 0 0 0\n' for i in range(len(FRAMES))]


class SplitVideoTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.video = self.directory / 'source.avi'
        self.records = self.directory / 'source.txt'
        subprocess.run([
            'ffmpeg', '-v', 'error', '-f', 'rawvideo', '-pixel_format', 'bgr24',
            '-video_size', f'{WIDTH}x{HEIGHT}', '-framerate', '5', '-i', 'pipe:0',
            '-c:v', 'ffv1', '-threads', '1', '-pix_fmt', 'bgr0', str(self.video),
        ], input=b''.join(FRAMES), check=True, timeout=10)
        self.records.write_text(''.join(RECORDS))

    def clip(self, *args, output='cut'):
        return subprocess.run(
            [str(PROGRAM), 'source', '--no-preview', f'--output-path={output}', *args],
            cwd=self.directory, env={**os.environ, 'DISPLAY': '', 'WAYLAND_DISPLAY': ''},
            text=True, capture_output=True, timeout=10)

    def assert_clip(self, start, end):
        result = self.clip(f'--start-index={start}', f'--end-index={end}')
        self.assertEqual(result.returncode, 0, result.stderr)
        raw = subprocess.check_output([
            'ffmpeg', '-v', 'error', '-i', str(self.directory / 'cut.avi'),
            '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-threads', '1', 'pipe:1',
        ], timeout=10)
        self.assertEqual(raw, b''.join(FRAMES[start:end + 1]))
        self.assertEqual((self.directory / 'cut.txt').read_text(), ''.join(RECORDS[start:end + 1]))

    def test_inclusive_ranges_and_replacing_a_previous_clip(self):
        self.assert_clip(0, 0)
        self.assert_clip(1, 2)

    def test_truncated_text_restores_previous_outputs(self):
        self.records.write_text(RECORDS[0])
        old = {'cut.txt': b'previous records', 'cut.avi': b'previous video'}
        for name, content in old.items():
            (self.directory / name).write_bytes(content)
        result = self.clip()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('frame 1', result.stderr)
        for name, content in old.items():
            self.assertEqual((self.directory / name).read_bytes(), content)
        self.assertFalse((self.directory / 'cut.split-video-backup').exists())

    def test_invalid_inputs_leave_no_partial_clip(self):
        for args in [('--end-index=9',), ('--start-index=3', '--end-index=1'), ('--end-index=0foo',)]:
            result = self.clip(*args)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(list(self.directory.glob('cut.*')))
        self.records.unlink()
        self.assertNotEqual(self.clip().returncode, 0)
        self.assertFalse(list(self.directory.glob('cut.*')))

    def test_open_ended_range_and_failed_output(self):
        result = self.clip('--start-index=2')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.directory / 'cut.txt').read_text(), ''.join(RECORDS[2:]))
        (self.directory / 'bad.txt').mkdir()
        self.assertNotEqual(self.clip(output='bad').returncode, 0)
        self.assertTrue((self.directory / 'bad.txt').is_dir())
        self.assertFalse((self.directory / 'bad.avi').exists())
        self.assertFalse((self.directory / 'bad.split-video-backup').exists())

    def test_refuses_to_overwrite_input_pair(self):
        original = self.video.read_bytes()
        result = self.clip(output='source')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.video.read_bytes(), original)
        self.assertEqual(self.records.read_text(), ''.join(RECORDS))

    def test_sigint_before_end_frame_rolls_back_previous_outputs(self):
        shutil.copy2(self.video, self.directory / 'fifo_src.avi')
        fifo_txt = self.directory / 'fifo_src.txt'
        os.mkfifo(fifo_txt)
        old = {'cut.txt': b'previous records', 'cut.avi': b'previous video'}
        for name, content in old.items():
            (self.directory / name).write_bytes(content)

        fifo_fd = os.open(str(fifo_txt), os.O_RDWR)
        proc = None
        try:
            os.write(fifo_fd, RECORDS[0].encode('utf-8'))
            proc = subprocess.Popen(
                [str(PROGRAM), 'fifo_src', '--no-preview', '--end-index=3', '--output-path=cut'],
                cwd=self.directory,
                env={**os.environ, 'DISPLAY': '', 'WAYLAND_DISPLAY': ''},
                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            )
            wchan_path = Path(f'/proc/{proc.pid}/wchan')
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    break
                if (self.directory / 'cut.split-video-backup').is_dir():
                    try:
                        if wchan_path.read_text().strip() == 'pipe_read':
                            break
                    except OSError:
                        if (self.directory / 'cut.txt').exists():
                            time.sleep(0.1)
                            break
                time.sleep(0.01)

            self.assertIsNone(proc.poll(), 'split_video exited before reaching interrupt point')
            proc.send_signal(signal.SIGINT)
            # Write one more record so SA_RESTART blocking read returns and the loop observes exiter.exit().
            os.write(fifo_fd, RECORDS[1].encode('utf-8'))
            _, stderr = proc.communicate(timeout=10)
        finally:
            os.close(fifo_fd)
            if proc is not None and proc.poll() is None:
                proc.kill()
                proc.wait(timeout=5)

        self.assertNotEqual(proc.returncode, 0)
        self.assertIn('Interrupted', stderr)
        for name, content in old.items():
            self.assertEqual((self.directory / name).read_bytes(), content)
        self.assertFalse((self.directory / 'cut.split-video-backup').exists())


if __name__ == '__main__':
    if len(sys.argv) > 1 and not sys.argv[1].startswith('-'):
        PROGRAM = Path(sys.argv.pop(1)).resolve()
    unittest.main()
