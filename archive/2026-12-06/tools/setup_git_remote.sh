#!/bin/bash
# Helper to set up Git remote and push initial commits
# Usage: ./tools/setup_git_remote.sh <your-github-or-gitlab-repo-url>

if [ -z "$1" ]; then
    echo "Usage: $0 <git-remote-url>"
    echo "Example: $0 git@github.com:HimayShah/igvc-rover-ws.git"
    exit 1
fi

REMOTE_URL=$1

cd /home/himayspc/igvc-rover-master

if git remote | grep -q "origin"; then
    echo "Updating existing remote 'origin' to $REMOTE_URL..."
    git remote set-url origin "$REMOTE_URL"
else
    echo "Adding remote 'origin' -> $REMOTE_URL..."
    git remote add origin "$REMOTE_URL"
fi

echo "Pushing master branch to origin..."
git push -u origin master
echo "✅ Git push completed successfully."
