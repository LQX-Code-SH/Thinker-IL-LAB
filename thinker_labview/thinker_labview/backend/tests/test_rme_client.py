import httpx
import pytest

from thinker_labview.backend.robot.rme_client import RmeClient


class FakeResponse:
    status_code = 200

    def raise_for_status(self) -> None:
        return None

    def json(self) -> object:
        return [{"id": "tienkung_dex", "state": "idle", "model": "tienkung_dex"}]


@pytest.mark.asyncio
async def test_devices_parsed(monkeypatch: pytest.MonkeyPatch) -> None:
    async def fake_get(self: httpx.AsyncClient, url: str) -> FakeResponse:
        assert url.endswith("/api/devices")
        return FakeResponse()

    monkeypatch.setattr(httpx.AsyncClient, "get", fake_get)
    devices = await RmeClient().devices()
    assert devices[0]["id"] == "tienkung_dex"


@pytest.mark.asyncio
async def test_devices_failure_returns_empty(monkeypatch: pytest.MonkeyPatch) -> None:
    async def fake_get(self: httpx.AsyncClient, url: str) -> FakeResponse:
        raise httpx.ConnectError("station down")

    monkeypatch.setattr(httpx.AsyncClient, "get", fake_get)
    assert await RmeClient().devices() == []
