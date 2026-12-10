from tools import desktop_training as desktop


def test_delayed_client_exit_posts_only_one_close(monkeypatch, tmp_path):
    client = object.__new__(desktop.DesktopTrainingClient)
    client.client = {"ProcessId":42, "CreationDate":"test"}
    client.close_window = None
    client.attempt = tmp_path
    saved, posted = [], []
    client.save = lambda p, d: saved.append((p,d))
    samples = iter([[client.client]] * 4 + [[]])
    monkeypatch.setattr(desktop,"_processes",lambda selector: next(samples))
    monkeypatch.setattr(desktop,"_close_primary_window",lambda pid: posted.append(pid) or 135)
    monkeypatch.setattr(desktop.time,"sleep",lambda duration: None)
    assert client.close(request=True) == "gentle_desktop_close"
    assert posted == [42]
    assert saved[0][1]["hwnd"] == 135 and saved[0][1]["post_count"] == 1
