import asyncio
import pytest

from thinker_labview.backend.schemas import JobCreateRequest
from thinker_labview.backend.services.job_registry import JobRegistry

LINES = [
    "step 1000 loss 0.482 learning_rate 0.0001\n",
    "step 5000 loss 0.317 learning_rate 0.00008\n",
]


class FakeStdout:
    def __init__(self, lines: list[str]) -> None:
        self._lines = lines

    def __aiter__(self) -> "FakeStdout":
        return self

    async def __anext__(self) -> str:
        if not self._lines:
            raise StopAsyncIteration
        return self._lines.pop(0)


class FakeProcess:
    def __init__(self) -> None:
        self.returncode: int | None = None
        self.stdout = FakeStdout(list(LINES))

    async def wait(self) -> int:
        self.returncode = 0
        return 0

    def terminate(self) -> None:
        self.returncode = -15


@pytest.mark.asyncio
async def test_job_lifecycle_and_metrics(monkeypatch: pytest.MonkeyPatch) -> None:
    async def fake_exec(*args: object, **kwargs: object) -> FakeProcess:
        assert "lerobot_train" in " ".join(str(arg) for arg in args)
        return FakeProcess()

    monkeypatch.setattr(asyncio, "create_subprocess_exec", fake_exec)
    registry = JobRegistry()
    job = await registry.start(JobCreateRequest(dataset="demo", steps=100))
    await asyncio.sleep(0.05)

    assert registry.get(job.job_id).state == "succeeded"
    logs = registry.logs(job.job_id)
    assert len(logs) == 2
    metrics = registry.metrics(job.job_id)
    assert metrics[0].step == 1000
    assert metrics[1].loss == 0.317
    assert registry.get(job.job_id).progress > 0
