"""서비스 호출 공통 함수"""
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

CB = ReentrantCallbackGroup()


def call(node, clients, srv_type, name, timeout=120.0, **fields):
    if name not in clients:
        clients[name] = node.create_client(srv_type, name, callback_group=CB)
    client = clients[name]
    if not client.wait_for_service(timeout_sec=3.0):
        raise RuntimeError(f'서비스 없음: {name}')
    req = srv_type.Request()
    for k, v in fields.items():
        setattr(req, k, v)
    done = threading.Event()
    fut = client.call_async(req)
    fut.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout):
        raise RuntimeError(f'{name} 응답 시간 초과')
    return fut.result()


def spin(node_cls):
    rclpy.init()
    node = node_cls()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
