"""Do not mistake incomplete Overpass responses for usable geometry."""

import io
from urllib.error import URLError

import pytest

from safe_skies import osm


def test_fallback_on_network_failure(monkeypatch):
    called = []

    def fake_open(request, timeout):
        called.append(request.full_url)
        if len(called) == 1:
            raise URLError(OSError(101, "Network is unreachable"))
        return io.BytesIO(b'{"elements": []}')

    monkeypatch.setattr(osm, "urlopen", fake_open)
    raw, payload, endpoint = osm.download_buildings("query", attempts=1)
    assert called == list(osm.ENDPOINTS)
    assert endpoint == osm.ENDPOINTS[1]
    assert payload == {"elements": []}


def test_error_remark_is_not_accepted(monkeypatch):
    monkeypatch.setattr(osm, "urlopen", lambda *a, **k: io.BytesIO(
        b'{"elements": [], "remark": "runtime error: Query timed out"}'))
    with pytest.raises(RuntimeError, match="All Overpass attempts failed"):
        osm.download_buildings("query", attempts=1)
