"""P0 data-integrity regressions; uses local synthetic files only."""
import asyncio
import json
import socket
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import uvicorn
import websockets

from server import Feed, app_for


def write_packet(folder, index):
    depth = np.full((48, 64), 2., dtype=float)
    scan = np.column_stack([
        np.linspace(-1., 1., 420), np.zeros(420), np.full(420, -2.)])
    path = folder / f'frame_{index:03d}.npz'
    np.savez(path, t=float(index), td=index-.01, p=[0., 0., 2.],
        velocity=[0., 0., 0.], scan=scan, depth=depth,
        rotation=[0., 0., 0., 1.], rgb=np.full((*depth.shape, 3), 200, np.uint8),
        wall=3., matches=25, revisit=0)


def write_records(folder):
    (folder/'instrument.csv').write_text(
        't,x,y,z,signal\n1,0,0,0,0.04\n2,0,0,0,0.08\n')
    (folder/'events.json').write_text(json.dumps([
        [1.5, 'anomaly', {'wind':[.1, 1.], 'value':.08}, []],
        [1.6, 'localized', {'point':[1., 2., 3.]}, []]]))


class ReliabilityTests(unittest.TestCase):
    def test_metadata_changes_without_new_frames(self):
        with TemporaryDirectory() as root:
            folder = Path(root)
            write_packet(folder, 1)
            (folder/'exit.txt').write_text('0')
            feed = Feed(folder)
            self.assertTrue(feed.update())
            write_records(folder)
            feed.update()
            self.assertEqual(feed.details['signal'], [[1., .04], [2., .08]])
            self.assertEqual(len(feed.details['scans']), 1)
            self.assertEqual(feed.details['gases'][0]['points'], [[1., 2., 3.]])

    def test_delayed_copy_reaches_final_archive(self):
        with TemporaryDirectory() as root:
            folder = Path(root)
            write_packet(folder, 1)
            (folder/'exit.txt').write_text('0')
            feed = Feed(folder)
            feed.finish_grace = 1.0
            def delayed_copy():
                write_packet(folder, 2)
                write_records(folder)
            timer = threading.Timer(.8, delayed_copy)
            timer.start()
            started = time.monotonic()
            try:
                feed.run()
            finally:
                if timer.is_alive():
                    timer.cancel()
                timer.join()
            elapsed = time.monotonic()-started
            self.assertFalse(timer.is_alive())
            self.assertGreaterEqual(elapsed, .8)
            self.assertTrue(feed.done)
            self.assertIsNone(feed.error)
            self.assertEqual(len(feed.chunks), 2)
            self.assertEqual(feed.mapping.history[-1]['t'], 2.)
            self.assertEqual(feed.details['signal'], [[1., .04], [2., .08]])
            self.assertEqual(len(feed.details['scans']), 1)
            self.assertEqual(len(feed.details['gases']), 1)
            target = folder/'portable'
            feed.write_output(target)
            saved = json.loads((target/'observations.json').read_text())
            self.assertEqual(saved['signal'], feed.details['signal'])
            self.assertEqual(saved['gases'], feed.details['gases'])

    def test_websocket_resumes_after_received_frame(self):
        with TemporaryDirectory() as root:
            feed = Feed(Path(root))
            feed.chunks = [b'first', b'second']
            feed.details = {'run':'demo'}
            feed.done = True
            feed.run = lambda: None
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0))
                port = sock.getsockname()[1]
            async def check():
                server = uvicorn.Server(uvicorn.Config(app_for(feed),
                    host='127.0.0.1', port=port, log_level='error'))
                task = asyncio.create_task(server.serve())
                try:
                    for _ in range(100):
                        if server.started:
                            break
                        await asyncio.sleep(.02)
                    self.assertTrue(server.started)
                    async with websockets.connect(
                            f'ws://127.0.0.1:{port}/frames?after=1') as ws:
                        self.assertEqual(json.loads(await ws.recv()), {'run':'demo'})
                        self.assertEqual(await ws.recv(), b'second')
                        self.assertTrue(json.loads(await ws.recv())['done'])
                finally:
                    server.should_exit = True
                    await task
            asyncio.run(check())

    def test_websocket_metadata_revision_not_reference(self):
        with TemporaryDirectory() as root:
            feed = Feed(Path(root))
            feed.details = {'side':'loop'}
            feed.revision = 1
            feed.run = lambda: None
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0))
                port = sock.getsockname()[1]
            async def check():
                server = uvicorn.Server(uvicorn.Config(app_for(feed),
                    host='127.0.0.1', port=port, log_level='error'))
                task = asyncio.create_task(server.serve())
                try:
                    for _ in range(100):
                        if server.started:
                            break
                        await asyncio.sleep(.02)
                    self.assertTrue(server.started)
                    async with websockets.connect(
                            f'ws://127.0.0.1:{port}/frames?after=0') as ws:
                        self.assertEqual(json.loads(await ws.recv())['side'], 'loop')
                        feed.details['side'] = 'blind'
                        feed.revision += 1
                        message = await asyncio.wait_for(ws.recv(), 2)
                        self.assertEqual(json.loads(message)['side'], 'blind')
                finally:
                    feed.done = True
                    server.should_exit = True
                    await asyncio.wait_for(task, 3)
            asyncio.run(check())

    def test_cleanup_publishes_exit_last(self):
        root = Path(__file__).resolve().parent
        for name in ('fly.sh', 'patrol.sh', 'loop.sh', 'adaptive.sh', 'exploration.sh'):
            text = (root/name).read_text()
            cleanup = text.split('cleanup(){', 1)[1].split('\n}', 1)[0]
            self.assertIn('status=$?', cleanup, name)
            self.assertIn('cp *.csv *.json *.npz *.world *.launch *.png "$out"', cleanup, name)
            self.assertLess(cleanup.index('cp *.csv'), cleanup.index('exit.txt.tmp'), name)
            self.assertIn('mv "$out/exit.txt.tmp" "$out/exit.txt"', cleanup, name)


if __name__ == '__main__':
    unittest.main()
