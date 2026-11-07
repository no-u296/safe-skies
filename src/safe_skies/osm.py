"""Small cached-data downloads from public Overpass instances."""

import json
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

ENDPOINTS = (
    "https://overpass-api.de/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
)


def download_buildings(query, endpoints=ENDPOINTS, attempts=2, timeout=90):
    errors = []
    for endpoint in endpoints:
        for attempt in range(attempts):
            print(f"OSM: {endpoint} (attempt {attempt + 1}/{attempts})", flush=True)
            request = Request(endpoint, data=urlencode({"data": query}).encode(),
                              headers={"User-Agent": "SafeSkiesCourseProject/0.1"})
            try:
                with urlopen(request, timeout=timeout) as response:
                    raw = response.read()
                payload = json.loads(raw)
                if (not isinstance(payload, dict) or not isinstance(payload.get("elements"), list)
                        or payload.get("remark")):
                    raise ValueError("Incomplete/error response from Overpass")
                return raw, payload, endpoint
            except (URLError, OSError, ValueError) as error:
                errors.append(f"{endpoint}: {error}")
                print(f"  Failed: {error}", flush=True)
                if isinstance(error, HTTPError) and error.code in (406, 429):
                    time.sleep(30)
                elif attempt + 1 < attempts:
                    time.sleep(2)
    raise RuntimeError(
        "All Overpass attempts failed. Check internet access and routing; an unreachable "
        "network can also indicate a broken IPv6 path. The saved query can be retried "
        "after connectivity is restored.\n" + "\n".join(errors)
    )
