import importlib.util
import unittest
from pathlib import Path


MODULE_PATH = Path(__file__).parents[1] / "examples" / "g1_march_in_place.py"
SPEC = importlib.util.spec_from_file_location("g1_march_in_place", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class FakeClient:
    def __init__(self, fail_operation=None):
        self.calls = []
        self.fail_operation = fail_operation

    def _result(self, operation, *args):
        self.calls.append((operation, *args))
        return 99 if operation == self.fail_operation else 0

    def GetFsmId(self):
        self.calls.append(("GetFsmId",))
        return (99, None) if self.fail_operation == "GetFsmId" else (0, 500)

    def SetFsmId(self, value):
        return self._result("SetFsmId", value)

    def SetBalanceMode(self, value):
        return self._result("SetBalanceMode", value)

    def SetVelocity(self, vx, vy, omega, duration):
        return self._result("SetVelocity", vx, vy, omega, duration)


class MarchInPlaceTest(unittest.TestCase):
    def test_normal_sequence_and_cleanup(self):
        client = FakeClient()
        waits = []

        MODULE.march_in_place(client, 4.0, wait=waits.append)

        self.assertEqual(waits, [4.0])
        self.assertEqual(
            client.calls,
            [
                ("GetFsmId",),
                ("SetBalanceMode", 1),
                ("SetVelocity", 0.0, 0.0, 0.0, 4.0),
                ("SetVelocity", 0.0, 0.0, 0.0, 1.0),
                ("SetBalanceMode", 0),
            ],
        )

    def test_cleanup_runs_when_wait_is_interrupted(self):
        client = FakeClient()

        def interrupt(_duration):
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            MODULE.march_in_place(client, 4.0, wait=interrupt)

        self.assertEqual(
            client.calls[-2:],
            [("SetVelocity", 0.0, 0.0, 0.0, 1.0), ("SetBalanceMode", 0)],
        )

    def test_prepare_requests_fsm_500(self):
        client = FakeClient()
        waits = []

        MODULE.march_in_place(client, 2.0, prepare=True, wait=waits.append)

        self.assertIn(("SetFsmId", 500), client.calls)
        self.assertEqual(waits, [3.0, 2.0])

    def test_rejected_velocity_still_cleans_up(self):
        client = FakeClient(fail_operation="SetVelocity")

        with self.assertRaises(MODULE.CommandError):
            MODULE.march_in_place(client, 2.0, wait=lambda _duration: None)

        self.assertEqual(client.calls[-1], ("SetBalanceMode", 0))


if __name__ == "__main__":
    unittest.main()
