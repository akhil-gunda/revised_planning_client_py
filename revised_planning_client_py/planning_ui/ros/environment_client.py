"""The planning server's own environment services (tesseract_msgs): information and changes.

``<monitor_namespace>/get_tesseract_information`` answers from the live environment;
``<monitor_namespace>/modify_tesseract`` applies environment commands to it, for every client.
Every call takes ``done(response, error)``, run on the ROS executor thread. A call without a reply
in time ends with an error. Nothing is sent twice: a change that was not answered may still have
been applied.
"""

from dataclasses import dataclass
import threading
import time
from typing import Callable, Optional, Sequence, Tuple

from tesseract_msgs.srv import GetEnvironmentChanges, GetEnvironmentInformation, ModifyEnvironment

Done = Callable[[object, Optional[str]], None]
TIMEOUT = 10.0      # s to wait for a reply
CHECK_PERIOD = 0.5  # s between looks for late replies


@dataclass(frozen=True)
class SceneStamp:
    """Which planning scene: it differs after a scene change and after a server restart."""

    environment_id: str
    revision: int
    server: Tuple[str, ...]   # publisher ids of the server's environment topic: new after a restart


class EnvironmentClient:
    def __init__(self, node, monitor_namespace: str = 'revised_planning_server', run=None):
        self._run = run or (lambda function: function())
        self.namespace = monitor_namespace.strip('/')
        self._node = node
        self._info = node.create_client(GetEnvironmentInformation, f'/{self.namespace}/get_tesseract_information')
        self._modify = node.create_client(ModifyEnvironment, f'/{self.namespace}/modify_tesseract')
        self._changes = node.create_client(GetEnvironmentChanges, f'/{self.namespace}/get_tesseract_changes')
        self._waiting = {}  # future -> (deadline, client, done)
        self._lock = threading.Lock()
        node.create_timer(CHECK_PERIOD, self._expire)

    def ready(self) -> bool:
        return self._info.service_is_ready()

    def info(self, flags: int, done: Done) -> None:
        """``flags``: GetEnvironmentInformation.Request constants, or-ed; 0 gives id and revision."""
        self._call(self._info, GetEnvironmentInformation.Request(flags=flags), done)

    def changes(self, revision: int, done: Done) -> None:
        """The commands applied after the first ``revision`` ones (the first is the URDF's)."""
        self._call(self._changes, GetEnvironmentChanges.Request(revision=revision), done)

    def stamp(self, done: Done) -> None:
        """``done(SceneStamp, error)``. Without the environment topic a restart of the server
        cannot be seen, so there is no stamp then."""
        topic = f'/{self.namespace}/tesseract_published_environment'

        def replied(response, error):
            if error:
                done(None, error)
                return
            publishers = tuple(sorted(bytes(p.endpoint_gid).hex()
                                      for p in self._node.get_publishers_info_by_topic(topic)))
            if not publishers:
                done(None, f'nothing publishes {topic}: the planning server must run with publish_environment')
                return
            done(SceneStamp(response.id, response.revision, publishers), None)
        self.info(0, replied)

    def modify(self, environment_id: str, revision: int, commands: Sequence, done: Done) -> None:
        """Apply ``commands`` to the environment at ``revision``: refused when it has changed since.
        The environment stops at the first command it rejects; the ones before it stay applied."""
        request = ModifyEnvironment.Request(id=environment_id, revision=revision, append=False,
                                            commands=list(commands))
        self._call(self._modify, request, done)

    def _call(self, client, request, done: Done) -> None:
        if not client.service_is_ready():
            done(None, f'the planning server service {client.srv_name} is not available')
            return

        def finished(future):
            with self._lock:
                if self._waiting.pop(future, None) is None:
                    return  # given up
            try:
                response = future.result()
            except Exception as error:  # noqa: BLE001
                done(None, str(error))
                return
            if not response.success:
                done(None, f'{client.srv_name} reported failure')
                return
            done(response, None)

        def send():
            future = client.call_async(request)
            with self._lock:
                self._waiting[future] = (time.monotonic() + TIMEOUT, client, done)
            future.add_done_callback(finished)

        self._run(send)

    def _expire(self) -> None:
        now = time.monotonic()
        with self._lock:
            late = [(future, entry) for future, entry in self._waiting.items() if now >= entry[0]]
            for future, _ in late:
                del self._waiting[future]
        for future, (_, client, done) in late:
            client.remove_pending_request(future)
            done(None, f'no reply from {client.srv_name}')
