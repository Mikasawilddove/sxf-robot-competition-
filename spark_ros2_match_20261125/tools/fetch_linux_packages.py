"""Fetch the exact Linux packages from a micromamba dry-run transaction."""
import concurrent.futures
import json
from pathlib import Path
import subprocess
import sys
from urllib.parse import unquote, urlsplit


def main():
    transaction = Path(sys.argv[1])
    entries = json.loads(transaction.read_text(encoding="utf-8-sig"))["actions"]["LINK"]
    destination = Path(sys.argv[2])
    destination.mkdir(parents=True,exist_ok=True)

    def download(entry):
        url = entry["url"]
        parsed = urlsplit(url)
        filename = Path(unquote(parsed.path)).name
        if parsed.scheme != "https" or not filename.endswith((".conda",".tar.bz2")):
            raise ValueError(f"unexpected package URL {url}")
        target = destination/filename
        size = entry.get("size")
        if target.is_file() and size and target.stat().st_size == size:
            return None
        mirror = {"prefix.dev":"conda.anaconda.org","conda.anaconda.org":"prefix.dev"}
        alternate = parsed._replace(netloc=mirror[parsed.netloc]).geturl() if parsed.netloc in mirror else url
        for location in dict.fromkeys((url,alternate)):
            result = subprocess.run(
                ["curl.exe","-fsSL","--connect-timeout","8","--max-time","160",
                 "--continue-at","-","--output",str(target),location],
                capture_output=True,text=True)
            if result.returncode == 0 and (not size or target.stat().st_size == size):
                return None
        return f"{filename}: {result.stderr.strip() or 'incomplete transfer'}"

    missing = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=10) as pool:
        futures = [pool.submit(download,entry) for entry in entries]
        for n,future in enumerate(concurrent.futures.as_completed(futures),1):
            error = future.result()
            if error:
                missing.append(error)
            if n%20 == 0 or n == len(entries):
                print(f"{n-len(missing)}/{len(entries)} packages ready",flush=True)
    if missing:
        print("\n".join(missing[:5]),file=sys.stderr)
        raise SystemExit(f"{len(missing)} packages still missing")


if __name__ == "__main__":
    main()
