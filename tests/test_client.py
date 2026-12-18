from urllib.parse import parse_qs, urlsplit

import pytest
import websocket

from backend.robot.client import NavigationClient as WebClient
from client.client import NavigationClient as CLIClient


@pytest.mark.parametrize("client_type,identity", [
    (WebClient, "bxi-navigation-web"),
    (CLIClient, "bxi-navigation-client"),
])
def test_websocket_identity(monkeypatch, client_type, identity):
    class Socket:
        def settimeout(self, seconds):
            pass

        def close(self):
            pass

    def connect(url, **kwargs):
        assert parse_qs(urlsplit(url).query)["client_id"] == [identity]
        return Socket()

    monkeypatch.setattr(websocket, "create_connection", connect)
    client = client_type.__new__(client_type)
    client.host = "localhost"
    client._auth = lambda: {}
    assert list(client.events(seconds=0)) == []
