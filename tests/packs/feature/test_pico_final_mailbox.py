"""Final handoff remains bounded under a paused consumer, without stale work."""
import multiprocessing as mp

from v3.adapters.pico_drive_process import _PicoFinalMailbox


def _hold_slot(mailbox, index, ready, release):
    with mailbox._slots[index]._lock:
        ready.set()
        release.wait(5)


def test_paused_reader_cannot_reject_latest_final_publication():
    context = mp.get_context("spawn")
    mailbox = _PicoFinalMailbox(context)
    ready, release = context.Event(), context.Event()
    reader = context.Process(target=_hold_slot, args=(mailbox, 1, ready, release))
    reader.start()
    try:
        assert ready.wait(3)
        for sequence in range(1, 21):
            # Original generation/absolute expiry are unmodified transport data.
            assert mailbox.publish((7, sequence, 123_456_789))
        revision, value = mailbox.latest(0)
        assert revision == 20 and value == (7, 20, 123_456_789)
        assert mailbox.latest(revision) == (revision, None)
    finally:
        release.set()
        reader.join(3)
        if reader.is_alive():
            reader.kill()
            reader.join(2)
    assert reader.exitcode == 0


def test_overwritten_slot_cannot_be_returned_under_previous_publication_token(monkeypatch):
    mailbox = _PicoFinalMailbox(mp.get_context("spawn"))
    assert mailbox.publish((1, "old-permit"))
    slot = mailbox._slots[1]
    original = slot.latest
    def supersede(after):
        value = original(after)
        assert mailbox.publish((2, "new-permit"))
        return value
    monkeypatch.setattr(slot, "latest", supersede)
    assert mailbox.latest(0) == (0, None)
    assert mailbox.latest(0) == (2, (2, "new-permit"))
