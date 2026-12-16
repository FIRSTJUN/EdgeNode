import pytest

from edgenode_recognition.single_instance import SingleInstanceLock


def test_second_inference_process_is_rejected_and_exit_releases_lock(tmp_path):
    path = str(tmp_path / 'sign_cone.lock')
    first = SingleInstanceLock(path)
    try:
        with pytest.raises(RuntimeError):
            SingleInstanceLock(path)
    finally:
        first.close()
    replacement = SingleInstanceLock(path)
    replacement.close()
