"""Run the local height editor, 3D playback and optimization backend."""

import argparse
from pathlib import Path

from safe_skies.viewer import serve

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--output", type=Path, default=Path("outputs/viewer/dla5-urban-n3"))
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    serve(args.config, args.output, args.port)
