"""姿勢・高さ推定とローカルオドメトリ合成を同一プロセスで実行する。"""

from contextlib import ExitStack
from threading import Event, Thread

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from .attitude_height_observer_node import AttitudeHeightObserverNode
from .local_odometry_composer_node import LocalOdometryComposerNode


def _spin(node, stop):
    """各ノードのコールバックは直列に処理し、相手の終了も定期的に確認する。"""
    executor = SingleThreadedExecutor()
    try:
        executor.add_node(node)
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.05)
    except ExternalShutdownException:
        if rclpy.ok():
            raise
    finally:
        stop.set()
        executor.shutdown()


def run_pair(observer, composer):
    """片方の処理が失敗した場合は両方を終了し、呼び出し元に例外を伝える。"""
    stop = Event()
    errors = []

    def observe():
        try:
            _spin(observer, stop)
        except Exception as exc:
            errors.append(exc)
        finally:
            stop.set()

    worker = Thread(target=observe, name='attitude_height')
    worker.start()
    try:
        _spin(composer, stop)
    finally:
        # 推定側が合成側に最新値を渡し終えてから両ノードを破棄する。
        stop.set()
        worker.join()
    if errors:
        raise errors[0]


def main(args=None):
    rclpy.init(args=args)
    try:
        with ExitStack() as stack:
            composer = LocalOdometryComposerNode(subscribe_vertical=False)
            stack.callback(composer.destroy_node)
            observer = AttitudeHeightObserverNode(on_vertical=composer.vertical_callback)
            stack.callback(observer.destroy_node)
            if observer.output_topic != composer.vertical_topic:
                raise ValueError('姿勢・高さの出力先と合成側の入力元を一致させてください')
            run_pair(observer, composer)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
