#!/usr/bin/env python3
"""Download the pinned pretrained checkpoints a task-conditioned trainer starts from.

Reads config/base_models.yaml; run it in the LeRobot environment from
scripts/install-lerobot-export.sh (huggingface_hub comes with LeRobot). A revision is
never a branch: the file's 40-character commit is what is fetched. Every downloaded
file's SHA-256 is recorded beside the checkpoints, and scripts/train-skill.py refuses
a directory that no longer matches it. Nothing here touches the robot.
"""

import argparse
import json
import shutil
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from huggingface_hub import snapshot_download  # noqa: E402
from lekiwi_rmf.training import (  # noqa: E402
    BASE_MODELS, files_digest, frozen_files, load_base_models, write_json)


def point_tokenizer(policy, backbone):
    """Make the saved preprocessor read the tokenizer from the fetched backbone, not the Hub.

    LeRobot's tokenizer_processor records the VLM name it was trained with. Training runs offline,
    so the name has to be the local directory; the record written afterwards pins the patched file.
    """
    path = Path(policy) / 'policy_preprocessor.json'
    if not path.is_file():
        return
    document = json.loads(path.read_text())
    for step in document.get('steps', []):
        if step.get('registry_name') == 'tokenizer_processor':
            step.setdefault('config', {})['tokenizer_name'] = str(backbone)
    write_json(path, document)


def fetch(name, spec, root):
    target = root / name
    for part in ('policy', 'backbone'):
        directory = target / part
        # A re-fetch replaces the directory; a merge could keep bytes the record does not describe.
        shutil.rmtree(directory, ignore_errors=True)
        snapshot_download(repo_id=spec[part]['repo_id'], revision=spec[part]['revision'],
                          local_dir=directory, allow_patterns=spec[part].get('files'))
        # Hub download metadata is not part of the checkpoint.
        shutil.rmtree(directory / '.cache', ignore_errors=True)
    point_tokenizer(target / 'policy', target / 'backbone')
    record = {part: {**spec[part], 'files': frozen_files(target / part)} for part in ('policy', 'backbone')}
    write_json(target / 'record.json', record)
    return {part: {'files': len(record[part]['files']), 'sha256': files_digest(record[part]['files'])}
            for part in ('policy', 'backbone')}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('models', nargs='*', help='base models to fetch (default: all in config/base_models.yaml)')
    parser.add_argument('--root', type=Path, default=BASE_MODELS, help='destination (default ~/.ros/lekiwi/base-models)')
    args = parser.parse_args()
    declared = load_base_models()
    unknown = set(args.models) - set(declared)
    if unknown:
        parser.error(f'unknown base models {sorted(unknown)}; declared: {sorted(declared)}')
    for name in args.models or sorted(declared):
        print(f'{name}: {fetch(name, declared[name], args.root.expanduser())}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
