#!/usr/bin/env python3
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

NODES = [
    'controller_server',
    'planner_server',
    'smoother_server',
    'behavior_server',
    'bt_navigator',
    'waypoint_follower',
    'velocity_smoother',
]


class Bringup(Node):
    def __init__(self):
        super().__init__('manual_nav_bringup')
        self.change_clients = {}
        self.state_clients = {}
        for name in NODES:
            self.change_clients[name] = self.create_client(ChangeState, f'/{name}/change_state')
            self.state_clients[name] = self.create_client(GetState, f'/{name}/get_state')

    def call(self, client, request, timeout=40.0):
        if not client.wait_for_service(timeout_sec=10.0):
            return None, 'service unavailable'
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            return None, 'response timeout'
        return future.result(), None

    def get_state(self, name):
        response, error = self.call(self.state_clients[name], GetState.Request(), 12.0)
        if error:
            return None, error
        return response.current_state, None

    def set_state(self, name, transition_id, label):
        req = ChangeState.Request()
        req.transition.id = transition_id
        response, error = self.call(self.change_clients[name], req, 45.0)
        if error:
            print(f'{name} {label}: ERROR {error}', flush=True)
            return False
        print(f'{name} {label}: success={response.success}', flush=True)
        return bool(response.success)


def main():
    rclpy.init()
    node = Bringup()
    ok = True
    try:
        for name in NODES:
            state, error = node.get_state(name)
            if error:
                print(f'{name} get_state: ERROR {error}', flush=True)
                ok = False
                continue
            print(f'{name} initial={state.label}[{state.id}]', flush=True)
            if state.id == State.PRIMARY_STATE_ACTIVE:
                continue
            if state.id == State.PRIMARY_STATE_UNCONFIGURED:
                if not node.set_state(name, Transition.TRANSITION_CONFIGURE, 'configure'):
                    ok = False
                    continue
            state, _ = node.get_state(name)
            if state is not None and state.id == State.PRIMARY_STATE_INACTIVE:
                if not node.set_state(name, Transition.TRANSITION_ACTIVATE, 'activate'):
                    ok = False
        print('FINAL_STATES', flush=True)
        for name in NODES:
            state, error = node.get_state(name)
            if error:
                print(f'{name}: ERROR {error}', flush=True)
                ok = False
            else:
                print(f'{name}: {state.label}[{state.id}]', flush=True)
                if state.id != State.PRIMARY_STATE_ACTIVE:
                    ok = False
        print(f'BRINGUP_OK={ok}', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
