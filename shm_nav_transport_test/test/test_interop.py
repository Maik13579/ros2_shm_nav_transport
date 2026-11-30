# Copyright 2026 Maik Knof
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http:#www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Exchange complete grid messages across independent C++ and Python processes."""
from collections import deque
import os
from pathlib import Path
import queue
import subprocess
import threading
import time
import uuid

from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from shm_nav_transport_py import ShmPublisher, ShmSubscriber


class Peer:
    """Own a C++ peer, its output collector, and bounded control exchanges."""

    def __init__(self, kind, role, topic):
        executable = Path(os.environ['SHM_NAV_TEST_PEER'])
        assert executable.is_file(), f'C++ peer is missing: {executable}'
        command = [str(executable), kind, role, topic]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, bufsize=1)
        self.lines = queue.Queue()
        self.log = deque(maxlen=30)
        self.collector = threading.Thread(target=self._collect, daemon=True)
        self.collector.start()
        try:
            self.wait_for('READY')
        except BaseException:
            self.close()
            raise

    def _collect(self):
        for line in self.process.stdout:
            self.lines.put(line.rstrip())
        self.lines.put(None)

    def wait_for(self, prefix):
        deadline = time.monotonic() + 12
        while True:
            try:
                line = self.lines.get(timeout=max(0.001, deadline - time.monotonic()))
            except queue.Empty as error:
                raise AssertionError(
                    f'Peer timeout waiting for {prefix}: {list(self.log)}') from error
            if line is None:
                raise AssertionError(f'Peer exited waiting for {prefix}: {list(self.log)}')
            self.log.append(line)
            if line.startswith(prefix) or line.startswith('ERROR '):
                return line
            if time.monotonic() >= deadline:
                raise AssertionError(f'Peer timeout: {list(self.log)}')

    def request(self, command, response='OK '):
        self.process.stdin.write(command + '\n')
        self.process.stdin.flush()
        return self.wait_for(response)

    def close(self):
        if self.process.poll() is None:
            try:
                self.process.stdin.write('QUIT\n')
                self.process.stdin.flush()
            except BrokenPipeError:
                pass
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        self.collector.join(timeout=2)
        self.process.stdin.close()
        self.process.stdout.close()
        assert self.process.returncode == 0, list(self.log)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def grid(msg_type, width, generation):
    result = msg_type()
    result.header.frame_id = 'map'
    result.header.stamp.sec = generation
    result.header.stamp.nanosec = 1234
    info = result.info if msg_type is OccupancyGrid else result.metadata
    info.resolution = 0.25
    info.origin.position.x = -2.0
    info.origin.position.y = 3.0
    info.origin.orientation.w = 1.0
    info.map_load_time.sec = 7
    info.map_load_time.nanosec = 8
    if msg_type is OccupancyGrid:
        info.width, info.height = width, 1
        result.data = [[-1, 0, 50, 100][(i + generation) % 4] for i in range(width)]
    else:
        info.size_x, info.size_y = width, 1
        info.update_time.sec, info.update_time.nanosec = 9, 10
        info.layer = 'semantic'
        result.data = [(i + generation) % 256 for i in range(width)]
    return result


@pytest.fixture
def ros():
    context = Context()
    rclpy.init(context=context)
    node = Node('shm_nav_python_' + uuid.uuid4().hex[:8], context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node, executor, '/shm_nav_test/t_' + uuid.uuid4().hex
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def spin_until(executor, condition):
    deadline = time.monotonic() + 8
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)
    assert condition(), 'ROS delivery timed out'


@pytest.mark.parametrize('kind,msg_type', [('map', OccupancyGrid), ('costmap', Costmap)])
def test_cpp_to_python_retained_metadata_and_payload(ros, kind, msg_type):
    node, executor, topic = ros
    with Peer(kind, 'publisher', topic) as peer:
        assert peer.request('WRITE 256 0').startswith('OK ')
        received = []
        with ShmSubscriber(node, topic, msg_type, received.append):
            spin_until(executor, lambda: bool(received))
        assert received == [grid(msg_type, 256, 0)]


@pytest.mark.parametrize('kind,msg_type', [('map', OccupancyGrid), ('costmap', Costmap)])
def test_python_to_cpp_retained_metadata_and_payload(ros, kind, msg_type):
    node, executor, topic = ros
    with ShmPublisher(node, topic, msg_type) as publisher:
        publisher.publish(grid(msg_type, 256, 0))
        with Peer(kind, 'subscriber', topic) as peer:
            assert peer.wait_for('DATA ') == 'DATA 0 256'


@pytest.mark.parametrize('kind,msg_type', [('map', OccupancyGrid), ('costmap', Costmap)])
def test_cpp_ring_wraparound_resize_and_owned_messages(ros, kind, msg_type):
    node, executor, topic = ros
    with Peer(kind, 'publisher', topic) as peer:
        received = []
        with ShmSubscriber(node, topic, msg_type, received.append):
            names = []
            for generation, width in enumerate([4, 4, 4, 4, 512, 512, 512, 512]):
                names.append(peer.request(f'WRITE {width} {generation}').split()[1])
                spin_until(executor, lambda: len(received) == generation + 1)
                assert received[-1] == grid(msg_type, width, generation)
            assert names[0] == names[3]
            assert names[3] != names[4]
        assert received[0] == grid(msg_type, 4, 0)


@pytest.mark.parametrize('kind,msg_type', [('map', OccupancyGrid), ('costmap', Costmap)])
def test_python_ring_wraparound_resize(ros, kind, msg_type):
    node, executor, topic = ros
    with ShmPublisher(node, topic, msg_type, slot_count=3, allow_resize=True) as publisher:
        with Peer(kind, 'subscriber', topic) as peer:
            for generation, width in enumerate([4, 4, 4, 4, 512, 512]):
                publisher.publish(grid(msg_type, width, generation))
                assert peer.wait_for('DATA ') == f'DATA {generation} {width}'
