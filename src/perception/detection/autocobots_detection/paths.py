"""Repository paths shared by the detection nodes and tools (no ROS imports)."""

import os


def default_model_path() -> str:
    """models/exported/person_detector.onnx of the repository (env AUTOCOBOTS_REPO_ROOT first)."""
    root = os.environ.get('AUTOCOBOTS_REPO_ROOT', '').strip()
    if not (root and os.path.isdir(root)):
        cur = os.path.dirname(os.path.realpath(__file__))   # works with --symlink-install
        root = os.getcwd()
        for _ in range(8):
            if os.path.isdir(os.path.join(cur, 'models')) and os.path.isdir(os.path.join(cur, 'src')):
                root = cur
                break
            cur = os.path.dirname(cur)
    return os.path.join(root, 'models', 'exported', 'person_detector.onnx')
