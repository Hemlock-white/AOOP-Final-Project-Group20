#!/usr/bin/env python3
"""Upload a folder to a private Hugging Face model repo and verify the files are listed.

Env: HF_REPO (e.g. user/shellbot-rl), HF_TOKEN (never printed). Exit code 0 only if every
local file appears in the repo listing afterwards.
usage: hf_upload.py <local_dir> <path_in_repo>
"""
import os
import sys


def main():
    local, remote = sys.argv[1], sys.argv[2].strip('/')
    repo = os.environ.get('HF_REPO')
    token = os.environ.get('HF_TOKEN')
    if not repo or not token:
        print('hf_upload: HF_REPO and HF_TOKEN must be set', file=sys.stderr)
        return 2
    from huggingface_hub import HfApi
    api = HfApi(token=token)
    try:
        api.create_repo(repo, repo_type='model', private=True, exist_ok=True)
        api.upload_folder(folder_path=local, repo_id=repo, repo_type='model', path_in_repo=remote,
                          commit_message='upload %s' % remote)
        listed = set(api.list_repo_files(repo, repo_type='model'))
    except Exception as e:  # message only, never the token
        print('hf_upload: failed: %s' % type(e).__name__, file=sys.stderr)
        print(str(e).replace(token, '***')[:500], file=sys.stderr)
        return 1
    missing = []
    n = 0
    for root, _, files in os.walk(local):
        for f in files:
            rel = os.path.relpath(os.path.join(root, f), local).replace(os.sep, '/')
            n += 1
            if '%s/%s' % (remote, rel) not in listed:
                missing.append(rel)
    if missing:
        print('hf_upload: %d of %d files missing after upload: %s' % (len(missing), n, missing[:10]), file=sys.stderr)
        return 1
    print('hf_upload: %d files verified in %s/%s' % (n, repo, remote))
    return 0


if __name__ == '__main__':
    sys.exit(main())
