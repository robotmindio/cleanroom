"""The manual jog owns one task until the gateway confirms its stop."""

from lekiwi_rmf.arm_jog_client import ArmJogClient


def test_jog_resubmission_waits_for_the_native_stop(monkeypatch):
    client = type('Client', (), {'active': None, 'status': ArmJogClient.status})()
    calls = []

    def call(operation, payload):
        calls.append((operation, payload))
        return {"task_id": payload["task_id"], "capability": "arm_jog",
                "state": "succeeded", "stop": "confirmed"}

    monkeypatch.setattr(client, '_call', call, raising=False)
    first = ArmJogClient.submit(client, "arm_elbow_flex", -0.3, 0.4)
    second = ArmJogClient.submit(client, "arm_elbow_flex", -0.4, 0.5)
    assert [operation for operation, _ in calls] == ["submit", "status", "submit"]
    assert calls[1][1]["task_id"] == first["task_id"] != second["task_id"]
    request = calls[0][1]
    assert request["owner"] == "operator/arm-jog"
    assert request["parameters"] == {"joint": "arm_elbow_flex", "position_rad": -0.3, "duration_sec": 0.4}
