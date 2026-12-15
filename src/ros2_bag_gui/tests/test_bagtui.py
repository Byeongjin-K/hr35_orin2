import asyncio
import importlib.machinery
import importlib.util
import os
import textwrap

import pytest

pytest.importorskip('textual')

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'scripts', 'bagtui')

FAKE_BAGCLI = textwrap.dedent('''\
    #!/bin/bash
    ST=$BAGTUI_CONFIG_DIR/cli_recording.json
    case "$1" in
     profiles) echo "  20261127: 토픽 153개"; echo "  20261215: 토픽 154개";;
     record)
       sess=$5/recording_2026-12-15_19-00-00_$7; mkdir -p "$sess"
       echo "라이다 boom/cabin: laz/laz   카메라: svo2"
       python3 -c 'import json, sys, datetime; json.dump({"pid": int(sys.argv[2]), "session": sys.argv[3], \\
         "started": datetime.datetime.now().isoformat(), "profile": sys.argv[4]}, open(sys.argv[1], "w"))' \\
         "$ST" $$ "$sess" "$3"
       echo "녹화 중: $sess"; stop=0; trap 'stop=1' INT; i=0
       while [ $stop = 0 ]; do
         i=$((i+10))
         printf '[00:%02d:%02d] bag %d.0 MB | LAZ 0.0 B | SVO2 %d.0 MB | 1.0 GB/h | 남은 디스크 600.0 GB\\n' \\
           $((i/60)) $((i%60)) $i $i
         sleep 0.1
       done
       rm -f "$ST"; echo "저장됨: $sess"; echo "길이 00:01:00 | bag 9.0 MB | LAZ 0.0 B | SVO2 9.0 MB"
       echo "[경고] 메시지가 하나도 없는 토픽: /lidar_boom/imu";;
     stop)
       pid=$(python3 -c "import json;print(json.load(open('$ST'))['pid'])"); kill -INT "$pid"
       while [ -e /proc/$pid ] && ! grep -q ') Z' /proc/$pid/stat; do sleep 0.05; done; echo "멈춤.";;
    esac
    ''')


@pytest.fixture
def bagtui(tmp_path, monkeypatch):
    fake = tmp_path / 'bagcli'
    fake.write_text(FAKE_BAGCLI, encoding='utf-8')
    fake.chmod(0o755)
    (tmp_path / 'cfg').mkdir()
    (tmp_path / 'cfg' / 'config.json').write_text('{"output_path": "%s"}' % (tmp_path / 'out'), encoding='utf-8')
    monkeypatch.setenv('BAGTUI_BAGCLI', str(fake))
    monkeypatch.setenv('BAGTUI_LOG_DIR', str(tmp_path / 'logs'))
    monkeypatch.setenv('BAGTUI_CONFIG_DIR', str(tmp_path / 'cfg'))
    loader = importlib.machinery.SourceFileLoader('bagtui', SCRIPT)
    spec = importlib.util.spec_from_loader('bagtui', loader)
    assert spec is not None
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def test_start_warns_on_stalled_laz_then_stop_lists_run(bagtui, tmp_path):
    from textual.widgets import DataTable, Input, Select, Static

    async def scenario():
        app = bagtui.BagTui()
        async with app.run_test(size=(150, 45)) as pilot:
            await app.workers.wait_for_complete()
            await pilot.pause()
            assert app.query_one('#profile', Select).value == '20261215'
            assert app.query_one('#output', Input).value == str(tmp_path / 'out')
            app.query_one('#name', Input).value = 'TR9_expert'
            await pilot.press('f5')

            async def laz_stalled():
                while not app.watch.stalled():
                    await pilot.pause(0.1)
            await asyncio.wait_for(laz_stalled(), 20)
            await pilot.pause(1.1)
            assert 'LAZ' in str(app.query_one('#status', Static).render())
            assert bagtui.read_state() is not None
            await pilot.press('f8')
            await pilot.pause()
            await pilot.click('#yes')
            await pilot.pause()
            await app.workers.wait_for_complete()
            assert bagtui.read_state() is None
            row = app.query_one('#runs', DataTable).get_row_at(0)
            assert row[0] == 'TR9_expert' and row[4] == '1'
            app.query_one('#name', Input).value = 'TR9_expert'
            await pilot.press('f5')
            assert app.recorder is None
    asyncio.run(scenario())
