import io
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
from prepare_assets import product_labels


def test_step_labels_read_without_loading_whole_file():
    class StreamOnly:
        def open(self, *args, **kwargs):
            return io.StringIO("#1=PRODUCT('frame','',());\n#2=PRODUCT('rail','',());\n")

    assert product_labels(StreamOnly()) == {'frame', 'rail'}


def test_cleanup_retains_manifest_and_experiment_references(tmp_path):
    from audit_generated_imports import unused_imports

    base = tmp_path / 'assets/generated/isaac_6_0_x650'
    for name in ('robot', 'robot_1', 'robot_2'):
        (base / name).mkdir(parents=True)
    (base.parent / 'manifest.json').write_text('{"usd_path":"assets/generated/isaac_6_0_x650/robot/model.usd"}')
    reports = tmp_path / 'reports'
    reports.mkdir()
    (reports / 'trial.json').write_text('{"model":"../assets/generated/isaac_6_0_x650/robot_1/model.usd"}')
    assert unused_imports(tmp_path) == [base / 'robot_2']
