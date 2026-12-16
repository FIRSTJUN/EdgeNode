from pathlib import Path


def test_diagnostics_reuses_model_timing_without_camera_payload_subscription():
    source = (Path(__file__).resolve().parents[1] / 'edgenode_diagnostics'
              / 'node.py').read_text()
    assert 'CompressedImage' not in source
    assert "'/camera/image/compressed'" not in source
    assert "payload.get('source_stamp_ns')" in source
