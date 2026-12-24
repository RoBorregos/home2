"""Serial link recovery of odrive_dashboard, against a pty standing in for the ST-Link."""
import os
import pty
import select
import termios
import threading
import time
import tty

import pytest
import rclpy

from omnidriver.odrive_dashboard import ODriveDashboardNode

LINE = '20=0.0,21={x},22=0.0,28=0.0,29=0.0,30=0.0,96={sm}\r\n'


class Board:
    """The STM32 end of the cable. The port path is a symlink, as udev makes it."""

    def __init__(self, path):
        self.path = path
        self.master = None

    def plug(self):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave = os.ttyname(slave)
        os.close(slave)
        os.symlink(self.slave, self.path)

    def unplug(self):
        if self.master is not None:
            os.unlink(self.path)
            os.close(self.master)
            self.master = None

    def send(self, x=0.0, sm=2, count=1):
        for _ in range(count):
            self.raw(LINE.format(x=x, sm=sm))

    def raw(self, text):
        os.write(self.master, text.encode())

    def is_open(self):
        poll = select.poll()
        poll.register(self.master, select.POLLIN)
        return not dict(poll.poll(0)).get(self.master, 0) & select.POLLHUP

    def received(self):
        time.sleep(0.1)
        data = b''
        while select.select([self.master], [], [], 0)[0]:
            data += os.read(self.master, 4096)
        return data.decode().split('\r\n')[:-1]

    def stall(self):
        fd = os.open(self.slave, os.O_RDWR | os.O_NOCTTY)
        termios.tcflow(fd, termios.TCOOFF)
        os.close(fd)


def wait_for(condition, timeout=8.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def board(tmp_path, monkeypatch):
    path = str(tmp_path / 'ttySTM')
    before = set(threading.enumerate())
    monkeypatch.setattr('omnidriver.odrive_dashboard._find_stm_port', lambda _: path)
    rclpy.init()
    b = Board(path)
    yield b
    b.unplug()
    rclpy.shutdown()
    # A receiver left over from this test would fight the next one for the port
    for t in set(threading.enumerate()) - before:
        t.join(timeout=5.0)


@pytest.fixture
def make_node(monkeypatch):
    def make():
        node = ODriveDashboardNode()
        node.poses = []
        monkeypatch.setattr(node.pub_odom, 'publish',
                            lambda m: node.poses.append(m.pose.pose.position.x),
                            raising=False)
        return node
    return make


def connect(board, node):
    assert wait_for(lambda: node.ser is not None and board.is_open())
    time.sleep(0.2)
    board.raw('garbage\r\n')  # the first line after opening is always dropped


def odom_x(node):
    return node._odom_raw[0] if node._odom_raw else None


def replug(board, node):
    board.unplug()
    assert wait_for(lambda: node.ser is None)
    board.plug()
    connect(board, node)


def test_starts_without_the_board(board, make_node):
    node = make_node()
    assert node.ser is None
    board.plug()
    connect(board, node)
    board.send(x=1.0)
    assert wait_for(lambda: odom_x(node) == 1.0)


def test_no_motion_while_the_pose_is_held(board, make_node):
    board.plug()
    node = make_node()
    connect(board, node)
    board.send(x=2.0)
    assert wait_for(lambda: odom_x(node) == 2.0)

    replug(board, node)
    board.received()
    # Nav2 keeps commanding; the board is back but the pose is still pinned
    node.tx_vx = 0.5
    node._send_control_cmd()
    board.send(x=0.0, sm=0)
    assert wait_for(lambda: odom_x(node) == 0.0)
    node._send_control_cmd()
    assert board.received() == ['1 0.0000 0.0000 0.0000'] * 2

    # Still stopped just before the 5 s are over, also for the web joystick
    board.send(x=0.0, count=250)
    assert wait_for(lambda: 0 < node._odom_hold <= 50)
    node._handle_web_command({'type': 'ctrl', 'vx': 0.5})
    assert board.received() == ['1 0.0000 0.0000 0.0000']

    board.send(x=0.0, count=60)
    assert wait_for(lambda: node._odom_hold == 0)
    node._send_control_cmd()
    assert board.received() == ['1 0.5000 0.0000 0.0000']
    # ...and the published pose never left the one it had before the replug
    assert all(abs(x - 2.0) < 1e-6 for x in node.poses)


def test_stale_velocity_is_dropped_on_link_loss(board, make_node):
    board.plug()
    node = make_node()
    connect(board, node)
    node.tx_vx = node.tx_wz = 0.5
    board.unplug()
    assert wait_for(lambda: node.ser is None)
    assert wait_for(lambda: (node.tx_vx, node.tx_vy, node.tx_wz) == (0.0, 0.0, 0.0))


def test_silent_port_is_reopened(board, make_node, monkeypatch):
    monkeypatch.setattr(ODriveDashboardNode, '_RX_SILENCE_S', 1.0)
    board.plug()
    node = make_node()
    connect(board, node)
    first = node.ser
    assert wait_for(lambda: node.ser not in (None, first))


def test_stalled_write_reopens_the_port(board, make_node):
    board.plug()
    node = make_node()
    connect(board, node)
    first = node.ser
    board.stall()
    node._send_control_cmd()
    board.send()
    assert wait_for(lambda: node.ser not in (None, first))


def test_tail_of_a_cut_line_is_dropped(board, make_node):
    board.plug()
    node = make_node()
    connect(board, node)
    # Close to the origin a bogus zero pose is too small a jump to be re-anchored
    board.send(x=0.3)
    assert wait_for(lambda: odom_x(node) == 0.3)
    board.raw('0=0.0,20=0.0,21=0.3,22=0.0,')
    time.sleep(0.4)
    board.raw('39=40,52=34,65=33,78=36,96=2\r\n')
    board.send(x=0.31)
    assert wait_for(lambda: odom_x(node) == 0.31)
    assert all(x > 0.29 for x in node.poses)
