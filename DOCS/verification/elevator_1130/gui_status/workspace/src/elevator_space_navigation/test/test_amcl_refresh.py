from concurrent.futures import Future
from types import SimpleNamespace as NS

from elevator_space_navigation.amcl_refresh import AmclRefresh
from elevator_space_navigation.input_health import InputHealth


def harness(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr('elevator_space_navigation.amcl_refresh.time.monotonic', lambda: clock[0])
    requests, removed = [], []
    def request(_):
        future = Future()
        requests.append(future)
        return future
    node = NS(last_pose_at=None, pending=None, request_at=None,
              client=NS(service_is_ready=lambda: True, call_async=request,
                        remove_pending_request=removed.append))
    return node, clock, requests, removed


def test_quiet_pose_requests_update_without_fabricating_pose(monkeypatch):
    node, clock, requests, _ = harness(monkeypatch)
    AmclRefresh.tick(node)
    assert len(requests) == 1 and node.last_pose_at is None
    requests[0].set_result(NS())
    clock[0] += .25
    AmclRefresh.tick(node)
    assert len(requests) == 2 and node.last_pose_at is None
    # A successful request alone cannot satisfy the pose health condition.
    tracker = InputHealth(2., 2.)
    assert not tracker.snapshot(clock[0], clock[0])['valid']


def test_fresh_pose_suppresses_requests_until_stream_is_quiet(monkeypatch):
    node, clock, requests, _ = harness(monkeypatch)
    AmclRefresh.on_pose(node, NS())
    AmclRefresh.tick(node)
    assert not requests
    clock[0] += .6
    AmclRefresh.tick(node)
    assert len(requests) == 1


def test_pending_request_is_bounded_and_retried(monkeypatch):
    node, clock, requests, removed = harness(monkeypatch)
    AmclRefresh.tick(node)
    clock[0] += 1.
    AmclRefresh.tick(node)
    assert len(requests) == 1
    clock[0] += 1.1
    AmclRefresh.tick(node)
    assert removed == [requests[0]] and requests[0].cancelled()
    clock[0] += .25
    AmclRefresh.tick(node)
    assert len(requests) == 2


def test_missing_service_does_not_create_requests(monkeypatch):
    node, _, requests, _ = harness(monkeypatch)
    node.client.service_is_ready = lambda: False
    AmclRefresh.tick(node)
    assert not requests and node.last_pose_at is None
