import os
import queue
import threading
import time

from websocket import WebSocketConnectionClosedException

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.hardware.hw import Paths
from openpilot.system.athena import athenad
from openpilot.system.athena.tests.helpers import MockApi


class RejectingWebsocket:
  """Server accepted the upgrade, then dropped the socket (what athena.comma.ai does for this device)."""
  def __init__(self):
    self.sock = None

  def recv_data(self, control_frame=False):
    raise WebSocketConnectionClosedException("Connection to remote host was lost.")

  def send_frame(self, frame):
    raise WebSocketConnectionClosedException("socket is already closed.")

  def close(self):
    pass


class TestAthenadReconnectBackoff(OpenpilotTestCase):
  def setup_method(self):
    athenad.Api = MockApi  # ty: ignore[invalid-assignment]  # test double
    Params().put("DongleId", "0000000000000000", block=True)

  def test_short_sessions_back_off(self, mocker):
    connects = []
    mocker.patch.object(athenad, "create_connection", side_effect=lambda *a, **k: connects.append(time.monotonic()) or RejectingWebsocket())
    delays = []
    real_backoff = athenad.backoff
    mocker.patch.object(athenad, "backoff", side_effect=lambda retries: delays.append(retries) or min(real_backoff(retries), 0.05) * 0)
    exit_event = threading.Event()
    t = threading.Thread(target=athenad.main, args=(exit_event,), daemon=True)
    t.start()
    time.sleep(6)
    exit_event.set()
    t.join(5)
    # every session ended at once, so the retry count must keep growing instead of staying at 0
    assert len(delays) >= 2
    assert delays == list(range(1, len(delays) + 1)), delays

  def test_healthy_session_resets_backoff(self, mocker):
    mocker.patch.object(athenad, "HEALTHY_CONNECTION_S", 0.0)
    mocker.patch.object(athenad, "create_connection", side_effect=lambda *a, **k: RejectingWebsocket())
    delays = []
    mocker.patch.object(athenad, "backoff", side_effect=lambda retries: delays.append(retries) or 0)
    exit_event = threading.Event()
    t = threading.Thread(target=athenad.main, args=(exit_event,), daemon=True)
    t.start()
    time.sleep(3)
    exit_event.set()
    t.join(5)
    assert delays and set(delays) == {0}, delays

  def test_log_scan_reads_provider_config_once(self, mocker):
    os.makedirs(Paths.swaglog_root(), exist_ok=True)
    for i in range(50):
      with open(os.path.join(Paths.swaglog_root(), f"swaglog.{i:010d}"), "w") as f:
        f.write("x")
    spy = mocker.patch.object(athenad, "cloudlog_root", wraps=athenad.cloudlog_root)
    athenad.get_logs_to_send_sorted()
    assert spy.call_count == 1

  def test_upload_handler_without_items_creates_no_subscriber(self, mocker):
    sm = mocker.patch.object(athenad.messaging, "SubMaster")
    end_event = threading.Event()
    t = threading.Thread(target=athenad.upload_handler, args=(end_event,))
    t.start()
    time.sleep(1.5)
    end_event.set()
    t.join()
    sm.assert_not_called()


def test_api_parses_signing_key_once(mocker):
  from cryptography.hazmat.primitives import serialization
  from cryptography.hazmat.primitives.asymmetric import rsa
  import jwt
  from openpilot.common import api as api_module
  key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
  pem = key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.TraditionalOpenSSL, serialization.NoEncryption()).decode()
  pub = key.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo).decode()
  mocker.patch.object(api_module, "get_key_pair", return_value=("RS256", pem, pub))
  load = mocker.spy(serialization, "load_pem_private_key")
  a = api_module.Api("0000000000000000")
  tokens = [a.get_token() for _ in range(3)]
  assert load.call_count == 1
  for tok in tokens:
    assert jwt.decode(tok, pub, algorithms=["RS256"])["identity"] == "0000000000000000"


class FakeDeviceState:
  """A SubMaster(['deviceState']) as msgq makes it: empty until hardwared's next message, which update(1000) waits for."""
  def __init__(self, metered):
    self.metered = metered
    self.recv_time = {'deviceState': 0.}
    self.updates = []

  def update(self, timeout=100):
    self.updates.append(timeout)
    if timeout > 0:
      self.recv_time['deviceState'] = time.monotonic()

  def __getitem__(self, service):
    from types import SimpleNamespace
    return SimpleNamespace(networkMetered=bool(self.recv_time['deviceState']) and self.metered, networkType=SimpleNamespace(raw=3))


class TestAthenadUploadNetwork(OpenpilotTestCase):
  def setup_method(self):
    athenad.Api = MockApi  # ty: ignore[invalid-assignment]  # test double
    Params().put("DongleId", "0000000000000000", block=True)
    athenad.upload_queue = queue.PriorityQueue()
    athenad.cur_upload_items.clear()
    athenad.cancelled_uploads.clear()

  def run_item(self, mocker, *, allow_cellular, metered):
    sm = FakeDeviceState(metered)
    mocker.patch.object(athenad.messaging, "SubMaster", return_value=sm)
    retry = mocker.patch.object(athenad, "retry_upload")
    upload = mocker.patch.object(athenad, "_do_upload", side_effect=lambda *a, **k: (_ for _ in ()).throw(athenad.AbortTransferException()))
    athenad.upload_queue.put_nowait(athenad.UploadItem(path="/nonexistent/qlog.zst", url="http://localhost/qlog.zst", headers={},
                                                       created_at=int(time.time() * 1000), id="item",  # noqa: TID251
                                                       allow_cellular=allow_cellular))
    end_event = threading.Event()
    t = threading.Thread(target=athenad.upload_handler, args=(end_event,))
    t.start()
    deadline = time.monotonic() + 5
    while not (retry.called or upload.called) and time.monotonic() < deadline:
      time.sleep(0.01)
    end_event.set()
    t.join()
    return sm, retry, upload

  def test_first_item_that_forbids_cellular_waits_for_the_network(self, mocker):
    # the SubMaster is created on the first item; until hardwared's next deviceState it reads networkMetered False, so
    # without the wait an item that forbids cellular would start uploading on LTE
    sm, retry, upload = self.run_item(mocker, allow_cellular=False, metered=True)
    assert sm.updates[:2] == [0, 1000]
    retry.assert_called_once()
    assert retry.call_args.args[2:] == (False,)  # held for later without counting a failure, as before
    upload.assert_not_called()

  def test_first_item_on_wifi_uploads(self, mocker):
    sm, retry, upload = self.run_item(mocker, allow_cellular=False, metered=False)
    assert sm.updates[:2] == [0, 1000]
    upload.assert_called_once()

  def test_an_item_allowed_on_cellular_does_not_wait(self, mocker):
    sm, retry, upload = self.run_item(mocker, allow_cellular=True, metered=True)
    assert 1000 not in sm.updates
    upload.assert_called_once()


class CloseFrameWebsocket:
  def __init__(self, data):
    self.data = data

  def recv_data(self, control_frame=False):
    from websocket import ABNF
    return ABNF.OPCODE_CLOSE, self.data


def test_server_close_frame_is_logged_with_its_reason(mocker):
  event = mocker.patch.object(athenad.cloudlog, "event")
  end_event = threading.Event()
  athenad.ws_recv(CloseFrameWebsocket((4003).to_bytes(2, "big") + b"device not registered"), end_event)
  assert end_event.is_set()
  event.assert_called_once_with("athenad.ws_recv.server_close", code=4003, reason="device not registered", error=True)
