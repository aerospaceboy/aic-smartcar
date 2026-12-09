"""Store disposable training checkouts under the primary project worktree."""
from pathlib import Path


def training_worktree_directory(listing: str, group: str = "runtimes") -> Path:
    """Use the primary entry in Git's NUL-delimited worktree list, even from a linked checkout."""
    field = listing.partition("\0")[0]
    if not field.startswith("worktree "):
        raise ValueError("Missing primary worktree in git worktree list")
    directory = Path(field.removeprefix("worktree ")) / ".worktrees" / group
    directory.mkdir(parents=True, exist_ok=True)
    return directory
