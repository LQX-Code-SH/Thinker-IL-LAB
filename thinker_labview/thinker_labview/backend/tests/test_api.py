from fastapi.testclient import TestClient

from thinker_labview.backend.app import app

DATASET = "tienkung_dex_real_pick_apple_brainco_13d"


def test_health_and_info() -> None:
    with TestClient(app) as client:
        health = client.get("/api/v1/health")
        assert health.status_code == 200
        assert health.json()["transport"] == "rme"
        assert client.get("/api/v1/info").json()["api_prefix"] == "/api/v1"


def test_dataset_api_uses_real_info() -> None:
    with TestClient(app) as client:
        datasets = client.get("/api/v1/datasets").json()
        assert any(item["name"] == DATASET for item in datasets)
        info = client.get(f"/api/v1/datasets/{DATASET}").json()
        assert info["codebase_version"] == "v3.0"
        assert info["fps"] == 30
        assert info["action_dim"] == 13
        assert info["cameras"] == ["head"]
        assert info["total_episodes"] == 32


def test_rme_control_gate_api() -> None:
    with TestClient(app) as client:
        decision = client.post(
            "/api/v1/rme/control",
            json={
                "robot_id": "tienkung_dex",
                "owner": "gui",
                "message": {"version": 1, "requestId": "r-1", "type": "estop"},
            },
        )
        assert decision.status_code == 200
        assert decision.json()["allowed"] is True


def test_hub_status_without_token() -> None:
    with TestClient(app) as client:
        response = client.get("/api/v1/hub/status")
        assert response.status_code == 200
        assert response.json()["logged_in"] in (True, False)
        assert "hf_" not in response.text
