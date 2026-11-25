#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
bundle="$root/.bootstrap"
export MAMBA_ROOT_PREFIX="$bundle/mamba"
python3 - "$bundle" <<'PY'
import json
from pathlib import Path
import sys
from urllib.parse import unquote, urlsplit
bundle = Path(sys.argv[1])
entries = json.loads((bundle/'linux_solve.json').read_text(encoding='utf-8-sig'))['actions']['LINK']
with (bundle/'local_packages.txt').open('w') as stream:
    stream.write('@EXPLICIT\n')
    for entry in entries:
        name = Path(unquote(urlsplit(entry['url']).path)).name
        path = bundle/'packages'/name
        if not path.is_file() or (entry.get('size') and path.stat().st_size != entry['size']):
            raise SystemExit(f'missing or incomplete package: {name}')
        stream.write(path.as_uri()+'\n')
PY
"$bundle/bin/micromamba" --no-rc create -y --offline -p "$root/.ros2" --file "$bundle/local_packages.txt"
bash "$root/tools/build_ros2.sh"
