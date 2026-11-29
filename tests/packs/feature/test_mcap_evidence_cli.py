"""Direct MCAP CLI and DIAG use the same source without derived artifacts."""
import json
import os
from pathlib import Path
import pytest
from tools.mcap import cli

def _capture(root: Path, name: str, mtime_ns: int) -> Path:
    path = root / 'runtime' / 'captures' / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b'local capture')
    os.utime(path, ns=(mtime_ns, mtime_ns))
    return path



def test_latest_selection_ignores_active_symlink_and_directory(tmp_path):
    older=_capture(tmp_path,'older.mcap',1)
    newest=_capture(tmp_path,'z.mcap',2)
    _capture(tmp_path,'a.mcap',2)
    _capture(tmp_path,'.live.mcap.123.partial',3)
    (older.parent/'directory.mcap').mkdir()
    (older.parent/'symlink.mcap').symlink_to(older)
    assert cli.latest_capture(tmp_path)==newest


@pytest.mark.parametrize('operation', ('inspect','verify','query','records'))
def test_help_does_not_select_input(operation,monkeypatch,capsys):
    monkeypatch.setattr(cli,'latest_capture',lambda *a:pytest.fail('help selected input'))
    with pytest.raises(SystemExit) as result: cli.main([operation,'--help'])
    assert result.value.code==0


def test_missing_capture(tmp_path,capsys):
    assert cli.main([],project_root=tmp_path)==1
    assert 'no finalized MCAP' in json.loads(capsys.readouterr().err)['error']


def test_query_filters_are_forwarded(tmp_path,monkeypatch,capsys):
    called={}
    def query(source,**options):
        called.update(source=source,**options)
        yield {'message_id':'one'}
    monkeypatch.setattr(cli,'query',query)
    assert cli.main(['query','saved.mcap','--limit','3','--tick-id','9'])==0
    assert called['source']=='saved.mcap' and called['tick_id']==9 and called['limit']==3
    assert json.loads(capsys.readouterr().out)=={'message_id':'one'}


def test_mcap_and_diag_default_pipeline_is_read_only(tmp_path,capsys):
    from tools.diag import cli as diag_cli
    from v3.mcap_writer import StdlibMcapWriter
    (tmp_path/'v3').mkdir()
    (tmp_path/'tools'/'mcap').mkdir(parents=True)
    captures=tmp_path/'runtime'/'captures';captures.mkdir(parents=True)
    source=captures/'synthetic.mcap'
    with source.open('wb') as stream:
        writer=StdlibMcapWriter(stream);writer.start();channel=writer.register_channel('/r2b4/tick')
        for tick in (1,2):
            payload={'tick_id':tick,'expected':{'layers':{'L11':{'requested_v_mps':0.}}}}
            writer.add_message(channel,log_time_ns=tick*100_000_000,data=json.dumps(payload).encode(),sequence=tick)
        writer.finish()
    original=source.read_bytes()
    assert cli.main([],project_root=tmp_path)==0
    inspected=json.loads(capsys.readouterr().out)
    assert inspected['scan_status']=='COMPLETE' and inspected['messages']==2
    assert diag_cli.main(['--json','--no-save'],project_root=tmp_path)==2
    diagnosed=json.loads(capsys.readouterr().out)
    assert diagnosed['source']=='MCAP_EVIDENCE_ONLY'
    assert Path(diagnosed['evidence']['path'])==source
    assert diagnosed['evidence']['verification_source_checked'] is True
    assert source.read_bytes()==original
    assert set(captures.iterdir())=={source}
