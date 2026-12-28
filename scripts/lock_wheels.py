"""Create an exact hash-checked lock from the resolved local binary wheel set."""
from email.parser import BytesParser
import hashlib
from pathlib import Path
import re
import zipfile


def lock_wheels(directory: Path, output: Path) -> int:
    resolved = {}
    for wheel in sorted(directory.glob("*.whl")):
        with zipfile.ZipFile(wheel) as archive:
            metadata_path = next(n for n in archive.namelist() if n.endswith(".dist-info/METADATA"))
            info = BytesParser().parsebytes(archive.read(metadata_path))
        name = re.sub(r"[-_.]+", "-", info["Name"]).lower()
        version = info["Version"]
        digest = hashlib.file_digest(wheel.open("rb"), "sha256").hexdigest()
        if name in resolved and resolved[name][0] != version:
            raise ValueError(f"Multiple versions cached for {name}; use a clean wheelhouse")
        resolved.setdefault(name, (version, []))[1].append(digest)
    if not resolved:
        raise ValueError("No binary wheels available")
    lines = ["# Windows x86-64 / CPython 3.13 resolved binary lock.",
             "# Install with --no-index --find-links=wheelhouse --require-hashes."]
    for name, (version, hashes) in sorted(resolved.items()):
        lines.append(f"{name}=={version} " + " ".join(f"--hash=sha256:{h}" for h in hashes))
    output.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(resolved)


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    print(f"Locked {lock_wheels(root / 'wheelhouse', root / 'requirements.lock')} distributions")
