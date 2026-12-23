#!/usr/bin/env python3
"""Fetch commit-pinned GitHub archives without downloading repository history."""
import argparse
from pathlib import Path
import re
import shutil
import tarfile
import tempfile
import time
from urllib.error import URLError
from urllib.request import urlopen

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    repositories = yaml.safe_load(args.manifest.read_text())['repositories']
    for name, spec in repositories.items():
        match = re.fullmatch(r'https://github.com/([\w.-]+)/([\w.-]+)\.git', spec['url'])
        if not match or not re.fullmatch(r'[0-9a-f]{40}', spec['version']):
            raise ValueError(f'{name}: expected GitHub URL and full commit hash')
        if Path(name).name != name or name in ('.', '..'):
            raise ValueError(f'Invalid repository directory: {name}')
        destination = args.destination / name
        if destination.exists():
            raise FileExistsError(destination)
        owner, repository = match.groups()
        url = f'https://codeload.github.com/{owner}/{repository}/tar.gz/{spec["version"]}'
        print(f'Fetching {name} at {spec["version"]}', flush=True)
        with tempfile.TemporaryDirectory() as temporary:
            archive_path = Path(temporary) / 'source.tar.gz'
            for attempt in range(3):
                try:
                    with urlopen(url, timeout=60) as response, archive_path.open('wb') as output:
                        shutil.copyfileobj(response, output)
                    break
                except (URLError, TimeoutError):
                    if attempt == 2:
                        raise
                    time.sleep(2)
            extracted = Path(temporary) / 'extracted'
            with tarfile.open(archive_path) as archive:
                archive.extractall(extracted, filter='data')
            roots = list(extracted.iterdir())
            if len(roots) != 1 or not roots[0].is_dir():
                raise ValueError(f'Unexpected archive layout for {name}')
            args.destination.mkdir(parents=True, exist_ok=True)
            shutil.move(str(roots[0]), destination)


if __name__ == '__main__':
    main()
