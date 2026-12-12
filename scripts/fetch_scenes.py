"""Fetch pinned OSRF geometry only. No plugins, model scripts or textures."""

from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

REV = "8163eb4b5e7e21985c6591d1c0bfb56468c0093f"
ASSETS = {
    "cafe": "1865fc59535859cd475aa6a295863a67c53df5e6884f8e03cb72cd8d8a574973",
    "bookshelf": "e234f1eabc11c28ab882f7f9e65d675a6e916a222e9ebc860fa02275f1bfa751",
    "cardboard_box": "e3e198104789021ae98cae8acb5570042cb50159153651be5511eb7ba6f36c50",
}
CACHE = Path(__file__).resolve().parents[1] / ".deps/scenes"


def asset(name, fetch=False):
    path = CACHE / (name + ".sdf")
    if not path.exists() and fetch:
        CACHE.mkdir(exist_ok=True, parents=True)
        with urlopen(
            f"https://raw.githubusercontent.com/osrf/gazebo_models/{REV}/{name}/model.sdf",
            timeout=30,
        ) as response:
            data = response.read()
        if sha256(data).hexdigest() != ASSETS[name]:
            raise ValueError(name)
        path.write_bytes(data)
    data = path.read_bytes()
    if sha256(data).hexdigest() != ASSETS[name]:
        raise ValueError(name)
    return data


if __name__ == "__main__":
    for name in ASSETS:
        print(name, len(asset(name, True)))
