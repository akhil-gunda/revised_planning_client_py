"""A lost reply must not leave the UI waiting. Fake node and service clients."""
from unittest import mock

import pytest

pytest.importorskip('tesseract_planning_kinematics_msgs')

from revised_planning_client_py.planning_ui.ros import kinematics_client  # noqa: E402


def client_with_silent_service():
    node = mock.MagicMock()
    service = node.create_client.return_value
    service.service_is_ready.return_value = True
    service.call_async.side_effect = lambda request: mock.MagicMock()
    return kinematics_client.KinematicsClient(node), service


def test_a_late_reply_is_asked_for_again_then_reported(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(kinematics_client.time, 'monotonic', lambda: now[0])
    client, service = client_with_silent_service()
    replies = []
    client.visuals([], lambda result, error: replies.append((result, error)))
    for attempt in range(1, kinematics_client.ATTEMPTS + 1):
        assert service.call_async.call_count == attempt
        client._expire()
        assert not replies  # not late yet
        now[0] += kinematics_client.TIMEOUT + 0.1
        client._expire()
    assert service.call_async.call_count == kinematics_client.ATTEMPTS
    assert len(replies) == 1
    assert replies[0][0] is None and 'no reply' in replies[0][1]
    assert service.remove_pending_request.call_count == kinematics_client.ATTEMPTS


def test_a_burst_stays_below_the_service_queue():
    client, service = client_with_silent_service()
    futures = []
    service.call_async.side_effect = lambda request: futures.append(mock.MagicMock()) or futures[-1]
    replies = []
    for _ in range(20):
        client.visuals([], lambda result, error: replies.append(error))
    assert len(futures) == kinematics_client.MAX_IN_FLIGHT
    answered = 0
    while answered < len(futures):
        future = futures[answered]
        future.result.return_value = mock.MagicMock(success=True, visuals=[])
        future.add_done_callback.call_args[0][0](future)
        answered += 1
        assert len(futures) - answered <= kinematics_client.MAX_IN_FLIGHT
    assert answered == 20
    assert replies == [None] * 20
